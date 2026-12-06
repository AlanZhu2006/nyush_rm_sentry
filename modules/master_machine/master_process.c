/**
 * @file master_process.c
 * @author neozng
 * @brief  module for recv&send vision data
 * @version beta
 * @date 2022-11-03
 * @todo 增加对串口调试助手协议的支持,包括vofa和serial debug
 * @copyright Copyright (c) 2022
 *
 */
#include "master_process.h"
#include "seasky_protocol.h"
#include "daemon.h"
#include "bsp_log.h"
#include "robot_def.h"
#include "crc16.h"
#include "ins_task.h"
#include <string.h>
#include <math.h>

static Vision_Recv_s recv_data;
static Vision_Send_s send_data;
static DaemonInstance *vision_daemon_instance;

// ==================== SP协议辅助函数 ====================

/**
 * @brief 填充云台到视觉的数据包姿态字段（统一坐标语义）
 * @note q 和 yaw/pitch 使用同一套 send_data 欧拉角定义，避免字段语义不一致
 */
static void FillGimbalToVisionAttitude(GimbalToVision_s *packet)
{
    if (!packet)
        return;

    float q_send[4];
    float *gyro = INS_GetGyro();
    float yaw_ctrl_rad_s = gyro[2] * (float)GIMBAL_YAW_CTRL_FROM_IMU_SIGN;
    float pitch_ctrl_rad_s = gyro[0] * (float)GYRO2GIMBAL_DIR_PITCH;

    // send_data 的 yaw/pitch/roll 始终保存 ctrl 坐标（+yaw=向右, +pitch=向上, 单位: deg）。
    // 这里统一由同一套欧拉角生成四元数，确保 q 与 yaw/pitch 完全同源。
    EularAngleToQuaternion(send_data.yaw, send_data.pitch, send_data.roll, q_send);
    memcpy(packet->q, q_send, sizeof(float) * 4);
    memcpy(send_data.q, q_send, sizeof(float) * 4);

    // 协议发送坐标由 ctrl 坐标在边界处转换。
    /* Internal yaw remains multi-turn; the wire carries its principal phase. */
    packet->yaw = remainderf(send_data.yaw * VISION_DEG_TO_RAD, 6.283185307f);
    packet->yaw_vel = yaw_ctrl_rad_s;
    packet->pitch = send_data.pitch * VISION_DEG_TO_RAD;
    packet->pitch_vel = pitch_ctrl_rad_s;
    send_data.yaw_rad = packet->yaw;
    send_data.yaw_vel_rad_s = packet->yaw_vel;
    send_data.pitch_rad = packet->pitch;
    send_data.pitch_vel_rad_s = packet->pitch_vel;
}

/**
 * @brief 验证四元数有效性
 * @param q 四元数数组 [w,x,y,z]
 * @return 1=有效, 0=无效
 */
static uint8_t ValidateQuaternion(float q[4])
{
    float norm_sq = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    return (fabsf(norm_sq - 1.0f) < 0.01f); // 模在1.0的1%误差范围内
}

/**
 * @brief 验证视觉数据有效性
 * @param data VisionToGimbal数据包指针
 * @return 1=有效, 0=无效
 */
static uint8_t ValidateVisionPayload(const VisionToGimbal_s *data)
{
    return data && data->mode <= 2 &&
           isfinite(data->yaw) && fabsf(data->yaw) <= 3.15f &&
           isfinite(data->pitch) && fabsf(data->pitch) <= 3.15f &&
           isfinite(data->yaw_vel) && fabsf(data->yaw_vel) <= 100.0f &&
           isfinite(data->pitch_vel) && fabsf(data->pitch_vel) <= 100.0f &&
           isfinite(data->yaw_acc) && fabsf(data->yaw_acc) <= 1000.0f &&
           isfinite(data->pitch_acc) && fabsf(data->pitch_acc) <= 1000.0f;
}

static uint8_t ValidateVisionDataFast(const VisionToGimbal_s *data)
{
    return ValidateVisionPayload(data) &&
           data->head[0] == VISION_SP_HEADER_1 && data->head[1] == VISION_SP_HEADER_2 &&
           crc_16((uint8_t *)data, sizeof(*data) - 2u) == data->crc16;
}

/**
 * @brief 将协议包内容映射到接收结构体
 */
static void ApplyVisionPacket(const VisionToGimbal_s *packet)
{
    if (!packet)
        return;

    recv_data.sp_mode = packet->mode;
    recv_data.yaw_rad = packet->yaw;
    recv_data.yaw_vel_rad_s = packet->yaw_vel;
    recv_data.yaw_acc_rad_s2 = packet->yaw_acc;
    recv_data.pitch_rad = packet->pitch;
    recv_data.pitch_vel_rad_s = packet->pitch_vel;
    recv_data.pitch_acc_rad_s2 = packet->pitch_acc;

    switch (packet->mode)
    {
    case 0: // 不控制 - 手动模式
        recv_data.release_mode = NO_RELEASE;
        recv_data.target_state = NO_TARGET;
        break;
    case 1: // 仅控制云台
        recv_data.release_mode = AUTO_DIRECT;
        recv_data.target_state = READY_TO_RELEASE;
        break;
    case 2: // 控制云台+放行
        recv_data.release_mode = AUTO_RELEASE;
        recv_data.target_state = READY_TO_RELEASE;
        break;
    default:
        recv_data.release_mode = NO_RELEASE;
        recv_data.target_state = NO_TARGET;
        break;
    }

    recv_data.yaw = packet->yaw * VISION_RAD_TO_DEG;
    recv_data.pitch = packet->pitch * VISION_RAD_TO_DEG;
    recv_data.target_type = NO_TARGET_NUM; // 视觉端未提供此数据
    recv_data.new_data = 1;
}

/* UART idle events and USB read boundaries carry arbitrary stream fragments. */
static void DecodeVisionBytes(const uint8_t *data, size_t length)
{
    static uint8_t stream[VISION_RECV_SIZE];
    static size_t used;
    while (length--)
    {
        stream[used++] = *data++;
        while (used >= 2u)
        {
            if (stream[0] != VISION_SP_HEADER_1 || stream[1] != VISION_SP_HEADER_2)
            {
                memmove(stream, stream + 1u, --used);
                continue;
            }
            if (used < VISION_RECV_SIZE)
                break;
            VisionToGimbal_s packet;
            memcpy(&packet, stream, sizeof(packet));
            if (ValidateVisionDataFast(&packet))
            {
                ApplyVisionPacket(&packet);
                DaemonReload(vision_daemon_instance);
                used = 0u;
            }
            else
            {
                /* Invalid traffic revokes authority immediately. */
                VisionToGimbal_s release = {0};
                ApplyVisionPacket(&release);
                memmove(stream, stream + 1u, --used);
            }
        }
    }
}

static uint8_t PieceSpeedToCode(Piece_Speed_e speed)
{
    switch (speed)
    {
    case BIG_PIECE_10:
        return 1;
    case SMALL_PIECE_15:
        return 2;
    case BIG_PIECE_16:
        return 3;
    case SMALL_PIECE_18:
        return 4;
    case SMALL_PIECE_30:
        return 5;
    case PIECE_SPEED_NONE:
    default:
        return 0;
    }
}

static void VisionDecodeFlags(uint16_t flags, Vision_Recv_s *out)
{
    if (!out)
        return;
    out->release_mode = (Release_Mode_e)((flags & VISION_FLAG_RELEASE_MODE_MASK) >> VISION_FLAG_RELEASE_MODE_SHIFT);
    out->target_state = (Target_State_e)((flags & VISION_FLAG_TARGET_STATE_MASK) >> VISION_FLAG_TARGET_STATE_SHIFT);
    out->target_type = (Target_Type_e)((flags & VISION_FLAG_TARGET_TYPE_MASK) >> VISION_FLAG_TARGET_TYPE_SHIFT);
}

static uint16_t VisionEncodeFlags(const Vision_Send_s *in)
{
    uint16_t flags = 0;
    if (!in)
        return flags;
    flags |= (((uint16_t)in->enemy_color << VISION_FLAG_ENEMY_COLOR_SHIFT) & VISION_FLAG_ENEMY_COLOR_MASK);
    flags |= (((uint16_t)in->work_mode << VISION_FLAG_WORK_MODE_SHIFT) & VISION_FLAG_WORK_MODE_MASK);
    flags |= (((uint16_t)PieceSpeedToCode(in->piece_speed) << VISION_FLAG_PIECE_SPEED_SHIFT) & VISION_FLAG_PIECE_SPEED_MASK);
    return flags;
}

void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Piece_Speed_e piece_speed)
{
    send_data.enemy_color = enemy_color;
    send_data.work_mode = work_mode;
    send_data.piece_speed = piece_speed;
}

void VisionSetAltitude(float yaw, float pitch, float roll)
{
    if (!(yaw == yaw))
        yaw = 0.0f;
    if (!(pitch == pitch))
        pitch = 0.0f;
    if (!(roll == roll))
        roll = 0.0f;
    send_data.yaw = yaw;
    send_data.pitch = pitch;
    send_data.roll = roll;
}

void VisionGetRecvSnapshot(Vision_Recv_s *out)
{
    if (!out)
        return;
    out->release_mode = recv_data.release_mode;
    out->target_state = recv_data.target_state;
    out->target_type = recv_data.target_type;
    out->pitch = recv_data.pitch;
    out->yaw = recv_data.yaw;
    out->new_data = recv_data.new_data;
    out->sp_mode = recv_data.sp_mode;
    out->yaw_rad = recv_data.yaw_rad;
    out->yaw_vel_rad_s = recv_data.yaw_vel_rad_s;
    out->yaw_acc_rad_s2 = recv_data.yaw_acc_rad_s2;
    out->pitch_rad = recv_data.pitch_rad;
    out->pitch_vel_rad_s = recv_data.pitch_vel_rad_s;
    out->pitch_acc_rad_s2 = recv_data.pitch_acc_rad_s2;
}

void VisionGetSendSnapshot(Vision_Send_s *out)
{
    if (!out)
        return;
    out->enemy_color = send_data.enemy_color;
    out->work_mode = send_data.work_mode;
    out->piece_speed = send_data.piece_speed;
    out->yaw = send_data.yaw;
    out->pitch = send_data.pitch;
    out->roll = send_data.roll;
    out->sp_mode = send_data.sp_mode;
    memcpy(out->q, send_data.q, sizeof(send_data.q));
    out->yaw_rad = send_data.yaw_rad;
    out->yaw_vel_rad_s = send_data.yaw_vel_rad_s;
    out->pitch_rad = send_data.pitch_rad;
    out->pitch_vel_rad_s = send_data.pitch_vel_rad_s;
    out->piece_speed_mps = send_data.piece_speed_mps;
    out->piece_count = send_data.piece_count;
}

/**
 * @brief 离线回调函数,将在daemon.c中被daemon task调用
 * @attention 由于HAL库的设计问题,串口开启DMA接收之后同时发送有概率出现__HAL_LOCK()导致的死锁,使得无法
 *            进入接收中断.通过daemon判断数据更新,重新调用服务启动函数以解决此问题.
 *
 * @param id vision_usart_instance的地址,此处没用.
 */
static void VisionOfflineCallback(void *id)
{
#ifdef VISION_USE_UART
    USARTServiceInit(vision_usart_instance);
#endif // !VISION_USE_UART

    recv_data.release_mode = NO_RELEASE;
    recv_data.target_state = NO_TARGET;
    recv_data.new_data = 1;

    LOGWARNING("[vision] vision offline, restart communication.");
}

#ifdef VISION_USE_UART

#include "bsp_usart.h"

static USARTInstance *vision_usart_instance;

/**
 * @brief 接收解包回调函数,将在bsp_usart.c中被usart rx callback调用
 * @note  使用SP协议: 帧头'S','P' + mode(1B) + yaw/vel/acc(12B) + pitch/vel/acc(12B) + CRC16(2B) = 29字节
 */
static void DecodeVision()
{
    DecodeVisionBytes(vision_usart_instance->recv_buff, vision_usart_instance->recv_len);
}

Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = DecodeVision;
    conf.recv_buff_size = VISION_RECV_SIZE;
    conf.usart_handle = _handle;
    vision_usart_instance = USARTRegister(&conf);

    // 为master process注册daemon,用于判断视觉通信是否离线
    Daemon_Init_Config_s daemon_conf = {
        .callback = VisionOfflineCallback, // 离线时调用的回调函数,会重启串口接收
        .owner_id = vision_usart_instance,
        .reload_count = 10,
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &recv_data;
}

/**
 * @brief 发送函数
 * @note  使用SP协议: 帧头'S','P' + mode(1B) + q[4](16B) + yaw/vel/pitch/vel(16B) + piece_speed(4B) + piece_count(2B) + CRC16(2B) = 43字节(packed)
 */
void VisionSend()
{
    static GimbalToVision_s packet;

    // 设置帧头
    packet.head[0] = VISION_SP_HEADER_1;
    packet.head[1] = VISION_SP_HEADER_2;

    // 工作模式映射: VISION_MODE_DIRECT(0)→AUTO_DIRECT(1), SMALL_BUFF(1)→SMALL_BUFF(2), BIG_BUFF(2)→BIG_BUFF(3)
    // Note: mode=0 (IDLE) is not sent; vision enters IDLE when no valid data received (daemon timeout)
    packet.mode = send_data.work_mode + 1;

    // 统一姿态语义：q 与 yaw/pitch 同源
    FillGimbalToVisionAttitude(&packet);

    // 枚速和枚数
    packet.piece_speed = (float)send_data.piece_speed;
    packet.piece_count = 0; // TODO: 需要从裁判系统获取实际枚计数
    send_data.sp_mode = packet.mode;
    send_data.piece_speed_mps = packet.piece_speed;
    send_data.piece_count = packet.piece_count;

    // 计算CRC16
    packet.crc16 = crc_16((uint8_t *)&packet, sizeof(GimbalToVision_s) - 2);

    USARTSend(vision_usart_instance, (uint8_t *)&packet, sizeof(GimbalToVision_s), USART_TRANSFER_DMA);
}

#endif // VISION_USE_UART

#ifdef VISION_USE_VCP

#include "bsp_usb.h"
static uint8_t *vis_recv_buff;

/**
 * @brief VCP接收解包回调函数
 * @note  使用SP协议: 帧头'S','P' + mode(1B) + yaw/vel/acc(12B) + pitch/vel/acc(12B) + CRC16(2B) = 29字节
 */
static void DecodeVision(uint16_t recv_len)
{
    DecodeVisionBytes(vis_recv_buff, recv_len);
}

/* 视觉通信初始化 */
Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    UNUSED(_handle); // 仅为了消除警告
    USB_Init_Config_s conf = {.rx_cbk = DecodeVision};
    vis_recv_buff = USBInit(conf);

    // 为master process注册daemon,用于判断视觉通信是否离线
    Daemon_Init_Config_s daemon_conf = {
        .callback = VisionOfflineCallback, // 离线时调用的回调函数,会重启串口接收
        .owner_id = NULL,
        .reload_count = 5, // 50ms
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &recv_data;
}

/**
 * @brief VCP发送函数
 * @note  使用SP协议: 帧头'S','P' + mode(1B) + q[4](16B) + yaw/vel/pitch/vel(16B) + piece_speed(4B) + piece_count(2B) + CRC16(2B) = 43字节(packed)
 */
void VisionSend()
{
    static GimbalToVision_s packet;

    // 设置帧头
    packet.head[0] = VISION_SP_HEADER_1;
    packet.head[1] = VISION_SP_HEADER_2;

    // 工作模式映射: VISION_MODE_DIRECT(0)→AUTO_DIRECT(1), SMALL_BUFF(1)→SMALL_BUFF(2), BIG_BUFF(2)→BIG_BUFF(3)
    // Note: mode=0 (IDLE) is not sent; vision enters IDLE when no valid data received (daemon timeout)
    packet.mode = send_data.work_mode + 1;

    // 统一姿态语义：q 与 yaw/pitch 同源
    FillGimbalToVisionAttitude(&packet);

    // 枚速和枚数
    packet.piece_speed = (float)send_data.piece_speed;
    packet.piece_count = 0; // TODO: 需要从裁判系统获取实际枚计数
    send_data.sp_mode = packet.mode;
    send_data.piece_speed_mps = packet.piece_speed;
    send_data.piece_count = packet.piece_count;

    // 计算CRC16
    packet.crc16 = crc_16((uint8_t *)&packet, sizeof(GimbalToVision_s) - 2);

    USBTransmit((uint8_t *)&packet, sizeof(GimbalToVision_s));
}

#endif // VISION_USE_VCP
