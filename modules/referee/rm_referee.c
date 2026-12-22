/**
 * @file rm_referee.C
 * @author kidneygood (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2022-11-18
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "rm_referee.h"
#include "crc_ref.h"
#include "bsp_usart.h"
#include "daemon.h"
#include "bsp_log.h"
#include "cmsis_os.h"
#include <stddef.h>
#include <string.h>

#define RE_RX_BUFFER_SIZE 255u // 裁判系统接收缓冲区大小

static USARTInstance *referee_usart_instance; // 裁判系统串口实例
static DaemonInstance *referee_daemon;		  // 裁判系统守护进程
static referee_info_t referee_info;			  // 裁判系统数据
static volatile uint8_t referee_has_frame;
/* One incomplete frame followed by one full DMA event. */
static uint8_t referee_rx_window[2u * RE_RX_BUFFER_SIZE - 1u];
static volatile size_t referee_pending_len; /* Cleared by the watchdog task on link loss. */

_Static_assert(sizeof(xFrameHeader) == LEN_HEADER, "referee header wire size");

/* The packed destination determines exactly how many payload bytes we can copy. */
static const struct
{
	uint16_t cmd_id;
	uint16_t size;
	void *destination;
} referee_fields[] = {
#define REFEREE_FIELD(id, field) {id, sizeof(referee_info.field), &referee_info.field}
	REFEREE_FIELD(ID_game_state, GameState),
	REFEREE_FIELD(ID_game_result, GameResult),
	REFEREE_FIELD(ID_game_robot_survivors, GameRobotHP),
	REFEREE_FIELD(ID_event_data, EventData),
	REFEREE_FIELD(ID_supply_projectile_action, SupplyProjectileAction),
	REFEREE_FIELD(ID_game_robot_state, GameRobotState),
	REFEREE_FIELD(ID_power_heat_data, PowerHeatData),
	REFEREE_FIELD(ID_game_robot_pos, GameRobotPos),
	REFEREE_FIELD(ID_buff_musk, BuffMusk),
	REFEREE_FIELD(ID_aerial_robot_energy, AerialRobotEnergy),
	REFEREE_FIELD(ID_robot_hurt, RobotHurt),
	REFEREE_FIELD(ID_feed_data, FeedData),
	REFEREE_FIELD(ID_student_interactive, ReceiveData),
#undef REFEREE_FIELD
};

static uint8_t StoreRefereeFrame(const uint8_t *frame, uint16_t data_len)
{
	const uint16_t cmd_id = (uint16_t)frame[CMD_ID_Offset] |
							((uint16_t)frame[CMD_ID_Offset + 1] << 8);
	for (size_t i = 0; i < sizeof(referee_fields) / sizeof(referee_fields[0]); ++i)
	{
		if (referee_fields[i].cmd_id != cmd_id)
			continue;
		/* Interactive frames may carry extra data after the stored prefix. */
		const uint16_t size = referee_fields[i].size;
		if (data_len < size || (data_len != size && cmd_id != ID_student_interactive))
			return 0u;
		memcpy(referee_fields[i].destination, frame + DATA_Offset, size);
#if defined(ROBOT_TYPE_sentry_swerve) && SENTRY_STEER_NAV2_REFEREE_ENABLED
		if (cmd_id == ID_robot_hurt)
			++referee_info.hurt_counter;
		else if (cmd_id == ID_power_heat_data)
			++referee_info.power_counter;
		else if (cmd_id == ID_game_robot_state)
			++referee_info.state_counter;
		else if (cmd_id == ID_feed_data)
			++referee_info.feed_shot_counter;
#endif
		break;
	}
	memcpy(&referee_info.FrameHeader, frame, LEN_HEADER);
	referee_info.CmdID = cmd_id;
	return 1u;
}

static uint8_t JudgeReadData(uint8_t *buff, uint16_t recv_len)
{
	size_t offset = 0;
	size_t max_len = recv_len;
	uint8_t received = 0u;
	if (buff == NULL || recv_len == 0u || recv_len > RE_RX_BUFFER_SIZE)
		return 0u;

	const size_t pending = referee_pending_len;
	if (pending != 0u)
	{
		memcpy(referee_rx_window + pending, buff, recv_len);
		max_len += pending;
		buff = referee_rx_window;
	}
	while (offset + LEN_HEADER <= max_len)
	{
		uint8_t *frame = buff + offset;
		if (frame[SOF] != REFEREE_SOF || !Verify_CRC8_Check_Sum(frame, LEN_HEADER))
		{
			++offset;
			continue;
		}
		const uint16_t data_len = (uint16_t)frame[1] | ((uint16_t)frame[2] << 8);
		const size_t frame_len = (size_t)data_len + LEN_HEADER + LEN_CMDID + LEN_TAIL;
		if (frame_len > RE_RX_BUFFER_SIZE)
		{
			++offset;
			continue;
		}
		if (frame_len > max_len - offset)
			break;
		if (!Verify_CRC16_Check_Sum(frame, frame_len))
		{
			++offset;
			continue;
		}
		received |= StoreRefereeFrame(frame, data_len);
		offset += frame_len;
	}

	/* Keep only a possible frame prefix. Its length is strictly less than one frame. */
	while (offset < max_len && buff[offset] != REFEREE_SOF)
		++offset;
	const size_t remaining = max_len - offset;
	if (remaining != 0u)
		memmove(referee_rx_window, buff + offset, remaining);
	referee_pending_len = remaining;
	return received;
}

static void RefereeRxCallback(void)
{
	/* USARTRegister starts RX before RefereeInit has finished registration. */
	if (referee_usart_instance != NULL && referee_daemon != NULL &&
		JudgeReadData(referee_usart_instance->recv_buff, referee_usart_instance->recv_len))
	{
		DaemonReload(referee_daemon);
		referee_has_frame = 1u;
	}
}
// 裁判系统丢失回调函数,重新初始化裁判系统串口
static void RefereeLostCallback(void *arg)
{
	referee_pending_len = 0u;
	USARTServiceInit((USARTInstance *)arg);
	LOGWARNING("[rm_ref] lost referee data");
}

/* 裁判系统通信初始化 */
referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle)
{
	USART_Init_Config_s conf;
	conf.module_callback = RefereeRxCallback;
	conf.usart_handle = referee_usart_handle;
	conf.recv_buff_size = RE_RX_BUFFER_SIZE; // mx 255(u8)
	referee_usart_instance = USARTRegister(&conf);

	Daemon_Init_Config_s daemon_conf = {
		.callback = RefereeLostCallback,
		.owner_id = referee_usart_instance,
		.reload_count = 30, // 0.3s没有收到数据,则认为丢失,重启串口接收
	};
	referee_daemon = DaemonRegister(&daemon_conf);

	return &referee_info;
}

uint8_t RefereeIsOnline(void)
{
	if (referee_daemon == NULL || !referee_has_frame)
		return 0u;

	return DaemonIsOnline(referee_daemon);
}

/**
 * @brief 裁判系统数据发送函数
 * @param
 */
void RefereeSend(uint8_t *send, uint16_t tx_len)
{
	USARTSend(referee_usart_instance, send, tx_len, USART_TRANSFER_DMA);
	osDelay(115);
}
