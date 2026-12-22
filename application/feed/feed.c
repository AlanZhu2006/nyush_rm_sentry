#include "feed.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"

#ifndef FEED_ROLLER_CAN_BUS
#define FEED_ROLLER_CAN_BUS FEED_CAN_BUS
#endif

#ifndef FEED_INDEXER_CAN_BUS
#define FEED_INDEXER_CAN_BUS FEED_CAN_BUS
#endif

#ifndef FEED_INDEXER_MOTOR_TYPE
#error Missing FEED_INDEXER_MOTOR_TYPE in robot config.
#endif

#define DISABLE_FEED_MOTORS 0
/* 对于双供弹机构的机器人,将下面的数据封装成结构体即可,生成两份feed应用实例 */
static DJIMotorInstance *roller_l, *roller_r, *indexer; // 拨盘电机
// static servo_instance *hatch; 需要增加舱盖

static Publisher_t *feed_pub;
static Subscriber_t *feed_sub;
static Feed_Upload_Data_s feed_feedback_data; // 发布到 feed_state 的供弹反馈

// dwt定时,计算冷却用
static float hibernate_time = 0, dead_time = 0;

void FeedInit()
{
#if DISABLE_FEED_MOTORS
    return;
#endif
    // 左滚轮
    Motor_Init_Config_s roller_config = {
        .can_init_config = {
            .can_handle = &FEED_ROLLER_CAN_BUS,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = FEED_ROLLER_SPEED_PID_KP,
                .Ki = FEED_ROLLER_SPEED_PID_KI,
                .Kd = FEED_ROLLER_SPEED_PID_KD,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = FEED_ROLLER_SPEED_PID_INT_LIMIT,
                .MaxOut = FEED_ROLLER_SPEED_PID_MAX_OUT,
            },
            .current_PID = {
                .Kp = FEED_ROLLER_CURRENT_PID_KP,
                .Ki = FEED_ROLLER_CURRENT_PID_KI,
                .Kd = FEED_ROLLER_CURRENT_PID_KD,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = FEED_ROLLER_CURRENT_PID_INT_LIMIT,
                .MaxOut = FEED_ROLLER_CURRENT_PID_MAX_OUT,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = FEED_ROLLER_L_REVERSE,
        },
        .motor_type = M3508};
    roller_config.can_init_config.tx_id = FEED_ROLLER_L_ID,
    roller_l = DJIMotorInit(&roller_config);

    roller_config.can_init_config.tx_id = FEED_ROLLER_R_ID; // 右滚轮,改txid
    roller_config.controller_setting_init_config.motor_reverse_flag = FEED_ROLLER_R_REVERSE;
    roller_r = DJIMotorInit(&roller_config);

    // 拨盘电机
    Motor_Init_Config_s indexer_config = {
        .can_init_config = {
            .can_handle = &FEED_INDEXER_CAN_BUS,
            .tx_id = FEED_INDEXER_ID,
        },
        .controller_param_init_config = {
            .angle_PID = {
                // 如果启用位置环来控制供弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                .Kp = FEED_INDEXER_ANGLE_PID_KP,
                .Ki = FEED_INDEXER_ANGLE_PID_KI,
                .Kd = FEED_INDEXER_ANGLE_PID_KD,
                .MaxOut = FEED_INDEXER_ANGLE_PID_MAX_OUT,
            },
            .speed_PID = {
                .Kp = FEED_INDEXER_SPEED_PID_KP,
                .Ki = FEED_INDEXER_SPEED_PID_KI,
                .Kd = FEED_INDEXER_SPEED_PID_KD,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = FEED_INDEXER_SPEED_PID_INT_LIMIT,
                .MaxOut = FEED_INDEXER_SPEED_PID_MAX_OUT,
            },
            .current_PID = {
                .Kp = FEED_INDEXER_CURRENT_PID_KP,
                .Ki = FEED_INDEXER_CURRENT_PID_KI,
                .Kd = FEED_INDEXER_CURRENT_PID_KD,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = FEED_INDEXER_CURRENT_PID_INT_LIMIT,
                .MaxOut = FEED_INDEXER_CURRENT_PID_MAX_OUT,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type = CURRENT_LOOP | SPEED_LOOP,
            .motor_reverse_flag = FEED_INDEXER_REVERSE, // 注意方向设置为拨盘的拨出的放行方向
        },
        .motor_type = FEED_INDEXER_MOTOR_TYPE
    };
    indexer = DJIMotorInit(&indexer_config);

    feed_pub = PubRegister("feed_state", sizeof(Feed_Upload_Data_s));
    feed_sub = SubRegister("feed_cmd", sizeof(Feed_Ctrl_Cmd_s));
}

/* 机器人供弹机构控制核心任务 */
void FeedTask()
{
#if DISABLE_FEED_MOTORS
    return;
#endif
    // An empty command queue leaves all feed motors stopped.
    Feed_Ctrl_Cmd_s feed_cmd_recv = {
        .feed_mode = FEED_OFF,
        .load_mode = LOAD_STOP,
        .roller_mode = ROLLER_OFF,
    };
    SubGetMessage(feed_sub, &feed_cmd_recv);

    // 对feed mode等于FEED_OFF的情况特殊处理,直接停止所有电机(紧急停止)
    if (feed_cmd_recv.feed_mode == FEED_OFF)
    {
        DJIMotorStop(roller_l);
        DJIMotorStop(roller_r);
        DJIMotorStop(indexer);
    }
    else // 恢复运行
    {
        DJIMotorEnable(roller_l);
        DJIMotorEnable(roller_r);
        DJIMotorEnable(indexer);
    }

    // 如果上一次触发单次或3次指令的时间加上不应期仍然大于当前时间(尚未休眠完毕),直接返回即可
    // 单次模式主要提供给能量机关激活使用(以及英雄的供弹大部分处于单次)
    // if (hibernate_time + dead_time > DWT_GetTimeline_ms())
    //     return;

    // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
    switch (feed_cmd_recv.load_mode)
    {
    // 停止拨盘
    case LOAD_STOP:
        DJIMotorOuterLoop(indexer, SPEED_LOOP); // 切换到速度环
        DJIMotorSetRef(indexer, 0);             // 同时设定参考值为0,这样停止的速度最快
        break;
    // 单次模式,根据鼠标按下的时间,触发一次之后需要进入不响应输入的状态(否则按下的时间内可能多次进入,导致多次供弹)
    case LOAD_1_PIECE:                                                                     // 激活能量机关/干扰对方用,英雄用.
        DJIMotorOuterLoop(indexer, ANGLE_LOOP);                                              // 切换到角度环
        DJIMotorSetRef(indexer, indexer->measure.total_angle + ONE_PIECE_DELTA_ANGLE); // 控制量增加一枚的角度
        hibernate_time = DWT_GetTimeline_ms();                                              // 记录触发指令的时间
        dead_time = 150;                                                                    // 完成1枚供弹的时间
        break;
    // 三次,如果不需要后续可能删除
    case LOAD_3_PIECE:
        DJIMotorOuterLoop(indexer, ANGLE_LOOP);                                                  // 切换到角度环
        DJIMotorSetRef(indexer, indexer->measure.total_angle + 3 * ONE_PIECE_DELTA_ANGLE); // 增加3次
        hibernate_time = DWT_GetTimeline_ms();                                                  // 记录触发指令的时间
        dead_time = 300;                                                                        // 完成3枚供弹的时间
        break;
    // 连续模式,对速度闭环,供弹速率后续修改为可变,目前固定为1Hz
    case LOAD_STREAM:
        DJIMotorOuterLoop(indexer, SPEED_LOOP);
        DJIMotorSetRef(indexer, feed_cmd_recv.feed_rate * 360 * REDUCTION_RATIO_INDEXER / 8);
        // x颗/秒换算成速度: 已知一圈的装载量,由此计算出1s需要转的角度,注意换算角速度(DJIMotor的速度单位是angle per second)
        break;
    // 拨盘反转,对速度闭环,后续增加卡住检测(通过裁判系统剩余热量反馈和电机电流)
    // 也有可能需要从switch-case中独立出来
    case LOAD_REVERSE:
        DJIMotorOuterLoop(indexer, SPEED_LOOP);
        // ...
        break;
    default:
        while (1)
            ; // 未知模式,停止运行,检查指针越界,内存溢出等问题
    }

    // 确定是否开启滚轮,后续可能修改为键鼠模式下始终开启滚轮(上场时建议一直开启)
    if (feed_cmd_recv.roller_mode == ROLLER_ON)
    {
        // 根据收到的枚速设置设定滚轮电机参考值,需实测后填入
        switch (feed_cmd_recv.piece_speed)
        {
        case SMALL_PIECE_15:
            DJIMotorSetRef(roller_l, 30000);
            DJIMotorSetRef(roller_r, 30000);
            break;
        case SMALL_PIECE_18:
            DJIMotorSetRef(roller_l, 30000);
            DJIMotorSetRef(roller_r, 30000);
            break;
        case SMALL_PIECE_30:
            DJIMotorSetRef(roller_l, 30000);
            DJIMotorSetRef(roller_r, 30000);
            break;
        default: // 当前为了调试设定的默认值30000,因为还没有加入裁判系统无法读取枚速.
            DJIMotorSetRef(roller_l, 37000);
            DJIMotorSetRef(roller_r, 37000);
            break;
        }
    }
    else // 关闭滚轮
    {
        DJIMotorSetRef(roller_l, 0);
        DJIMotorSetRef(roller_r, 0);
    }

    // 开关舱盖
    if (feed_cmd_recv.hatch_mode == HATCH_CLOSE)
    {
        //...
    }
    else if (feed_cmd_recv.hatch_mode == HATCH_OPEN)
    {
        //...
    }

    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡住反馈
    feed_feedback_data.motor_online_bitmap = 0u;
    feed_feedback_data.motor_online_bitmap |= (uint8_t)(DaemonIsOnline(indexer->daemon) ? 0x01u : 0u);
    feed_feedback_data.motor_online_bitmap |= (uint8_t)(DaemonIsOnline(roller_l->daemon) ? 0x02u : 0u);
    feed_feedback_data.motor_online_bitmap |= (uint8_t)(DaemonIsOnline(roller_r->daemon) ? 0x04u : 0u);
    feed_feedback_data.indexer_speed_aps = indexer->measure.speed_aps;
    feed_feedback_data.roller_l_speed_aps = roller_l->measure.speed_aps;
    feed_feedback_data.roller_r_speed_aps = roller_r->measure.speed_aps;
    PubPushMessage(feed_pub, (void *)&feed_feedback_data);
}
