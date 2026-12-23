#include "sentry_steer_nav2.h"
#include "sentry_swerve_kinematics.h"
#include "sentry_vision.h"
#include "sentry_feed.h"
#include "sentry_pitch_dm.h"

#include "FreeRTOS.h"
#include "bsp_can.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "bsp_usb.h"
#include "dji_motor.h"
#include "dmmotor.h"
#include "general_def.h"
#include "led.h"
#include "message_center.h"
#include "robot_def.h"
#if defined(ROBOT_TYPE_sentry_swerve) && SENTRY_STEER_NAV2_INS_ENABLED
#include "ins_task.h"
#endif
#if defined(ROBOT_TYPE_sentry_swerve) && SENTRY_STEER_NAV2_REFEREE_ENABLED
#include "rm_referee.h"
#endif
#include "sentry_head_yaw_limit.h"
#include "sentry_head_yaw_profile.h"
#include "task.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#if defined(ROBOT_TYPE_sentry_swerve) && SENTRY_STEER_NAV2_CONTROL

typedef enum
{
    STEER_NAV2_LF = 0,
    STEER_NAV2_RF,
    STEER_NAV2_LR,
    STEER_NAV2_RR,
} SteerNav2Index_e;

typedef enum
{
    STEER_NAV2_CONTROL_DISABLED = 0,
    STEER_NAV2_CONTROL_HOLD,
    STEER_NAV2_CONTROL_MOTION,
} SteerNav2ControlMode_e;

#define DJI_ECD_FULL_RANGE 8192
#define DJI_ECD_HALF_RANGE 4096
#define DJI_ECD_QUARTER_RANGE 2048
#define STEER_ALL_ONLINE_BITMAP 0x0fu
#define NAV2_PROTOCOL_MAGIC_0 0xa5u
#define NAV2_PROTOCOL_MAGIC_1 0x5au
#define NAV2_PROTOCOL_VERSION 1u
#define NAV2_COMMAND_TYPE 0x01u
#define HEAD_COMMAND_TYPE 0x02u
#define FEED_COMMAND_TYPE 0x03u
#define FEED_FLAG_ENABLE 0x01u
#define FEED_FLAG_ROLLERS_ON 0x08u
#define FEED_FLAG_CLEAR_FAULT 0x10u
#define NAV2_TELEMETRY_TYPE 0x81u
#define HEAD_TELEMETRY_TYPE 0x82u
/* 0x83 health frame, 29 bytes, CRC like 0x81:
   [6]  steer online bitmap (bits 0..3 LF,RF,LR,RR) | drive online bitmap << 4
   [7]  chassis state (NAV2_CHASSIS_*)
   [8]  feed: bits 0..2 indexer/left/right roller online, bits 4..6 registered
   [9]  pitch state | pitch fault << 4      [10] pitch flags: 1 upper, 2 lower, 4 online
   [11..12] pitch position, [13..14] target, [15..16] soft upper, [17..18] soft lower:
            int16 mrad, DaMiao frame (upward is decreasing)
   [19..21] TEC of FDCAN1..3   [22] bus-off bits 0..2, error-passive bits 3..5
   [23] feed runtime flags (bit0 active, bit1 rollers, bit2 indexer, bit3 stall,
        bits4..5 mode, bit6 inhibited, bit7 usb_supported)
   [24..25] feed steps_done (uint16 LE)   [26] avg roller abs RPM / 25 */
#define HEALTH_TELEMETRY_TYPE 0x83u
#define NAV2_CHASSIS_MOTOR_OFFLINE 0u /* a steer or drive motor is offline: all disabled */
#define NAV2_CHASSIS_NO_COMMAND 1u    /* no fresh enabled command from the NUC */
#define NAV2_CHASSIS_STABILIZING 2u   /* all online, waiting for the stable period */
#define NAV2_CHASSIS_HOLDING 3u       /* enabled, zero motion */
#define NAV2_CHASSIS_MOVING 4u
#define NAV2_COMMAND_FRAME_SIZE 15u
#define NAV2_TELEMETRY_FRAME_SIZE 29u
#define NAV2_STATUS_CONTROL_ENABLED 0x01u
#define NAV2_STATUS_COMMAND_FRESH 0x02u
#define NAV2_STATUS_HEAD_YAW_ONLINE 0x04u
#define NAV2_STATUS_LOWER_YAW_ONLINE 0x08u
#define NAV2_STATUS_LOWER_YAW_ENABLED 0x10u
#define NAV2_STATUS_LOWER_SPIN_REQUEST 0x20u
#define NAV2_STATUS_HEAD_YAW_FEEDBACK_SUPPORTED 0x40u
#define NAV2_STATUS_HEAD_YAW_RIGHT_LIMIT 0x80u
#define LOWER_YAW_STATUS_PERIOD_MS 250u
/* Manual yaw is left-positive; SP yaw is right-positive. */
#define HEAD_YAW_SP_COMMAND_SIGN (-SENTRY_HEAD_YAW_COMMAND_SIGN)
#define HEAD_YAW_RIGHT_GUARD_DEG \
    ((float)SENTRY_HEAD_YAW_RIGHT_GUARD_ECD * (360.0f / 8192.0f))
#define HEAD_YAW_LEFT_TRAVEL_DEG \
    ((float)(SENTRY_HEAD_YAW_TRAVEL_ECD - SENTRY_HEAD_YAW_LEFT_GUARD_ECD) * (360.0f / 8192.0f))
#define HEAD_YAW_LIMIT_TOLERANCE_DEG \
    ((float)SENTRY_HEAD_YAW_LIMIT_TOLERANCE_ECD * (360.0f / 8192.0f))
#define HEAD_YAW_LIMIT_BACKOFF_DEG \
    ((float)SENTRY_HEAD_YAW_LIMIT_BACKOFF_ECD * (360.0f / 8192.0f))

#if SENTRY_HEAD_YAW_RIGHT_LIMIT_ECD >= 8192u || SENTRY_HEAD_YAW_LEFT_LIMIT_ECD >= 8192u
#error "Head yaw limits must be valid single-turn encoder positions"
#endif
#if SENTRY_HEAD_YAW_TRAVEL_ECD >= 4096u || \
    SENTRY_HEAD_YAW_TRAVEL_ECD <= (SENTRY_HEAD_YAW_LEFT_GUARD_ECD + SENTRY_HEAD_YAW_RIGHT_GUARD_ECD)
#error "Head yaw span must exceed both guards and remain less than 180 degrees"
#endif
#if SENTRY_HEAD_YAW_LIMIT_BACKOFF_ECD <= SENTRY_HEAD_YAW_LIMIT_TOLERANCE_ECD || \
    (SENTRY_HEAD_YAW_TRAVEL_ECD - SENTRY_HEAD_YAW_LEFT_GUARD_ECD - SENTRY_HEAD_YAW_RIGHT_GUARD_ECD) <= \
        (2u * SENTRY_HEAD_YAW_LIMIT_BACKOFF_ECD)
#error "Head yaw limit backoff margin must exceed tolerance and fit within travel"
#endif
#if SENTRY_HEAD_YAW_COMMAND_SIGN != -1 && SENTRY_HEAD_YAW_COMMAND_SIGN != 1
#error "Head yaw command sign must be -1 or +1"
#endif
_Static_assert(GIMBAL_YAW_MOTOR_REVERSE == MOTOR_DIRECTION_NORMAL,
               "Head yaw limits require normal encoder-feedback polarity");

#if CHASSIS_STEER_NAV2_FLIP_EXIT_ECD >= DJI_ECD_QUARTER_RANGE || \
    CHASSIS_STEER_NAV2_FLIP_ENTER_ECD <= DJI_ECD_QUARTER_RANGE
#error "Swerve flip hysteresis must straddle the 90-degree encoder position"
#endif

#if CHASSIS_STEER_NAV2_BOOST_START_ECD <= 0 || \
    CHASSIS_STEER_NAV2_BOOST_START_ECD >= CHASSIS_STEER_NAV2_BOOST_FULL_ECD || \
    CHASSIS_STEER_NAV2_BOOST_FULL_ECD >= DJI_ECD_QUARTER_RANGE
#error "Swerve steering boost thresholds must satisfy 0 < start < full < 90 degrees"
#endif

#if CHASSIS_STEER_NAV2_DRIVE_BRAKE_MAX_MS == 0u || \
    CHASSIS_STEER_NAV2_DRIVE_BRAKE_SETTLE_MS == 0u || \
    CHASSIS_STEER_NAV2_DRIVE_BRAKE_SETTLE_MS >= \
        CHASSIS_STEER_NAV2_DRIVE_BRAKE_MAX_MS || \
    CHASSIS_STEER_NAV2_DRIVE_BRAKE_SETTLE_RPM <= 0
#error "Swerve drive braking requires positive settle thresholds below the timeout"
#endif

#if CHASSIS_STEER_NAV2_TELEMETRY_TX_TIMEOUT_MS <= \
    CHASSIS_STEER_NAV2_TELEMETRY_PERIOD_MS
#error "Swerve telemetry TX timeout must exceed its normal publish period"
#endif

static DJIMotorInstance *steer_motors[SENTRY_STEER_NAV2_MOTOR_COUNT];
static DJIMotorInstance *drive_motors[SENTRY_STEER_NAV2_MOTOR_COUNT];
static DJIMotorInstance *head_yaw_motor;
static DMMotorInstance *lower_yaw_motor;
static uint8_t lower_yaw_spinning;
static uint8_t lower_yaw_can_conflict;
static uint8_t lower_yaw_last_online = 2u;
static uint8_t lower_yaw_last_request = 2u;
#if SENTRY_HEAD_PITCH_ENABLED
static DJIMotorInstance *head_pitch_motor;
#endif
static volatile int16_t rx_head_yaw_mrad_s;
static volatile int16_t rx_head_pitch_mrad_s;
static volatile uint8_t rx_head_enable;
static volatile uint8_t rx_lower_spin_request;
static volatile uint8_t rx_head_vision_fast;
static volatile uint32_t rx_head_ms;
static volatile uint16_t rx_head_sequence;
static uint16_t handled_head_sequence;
static uint32_t last_head_command_ms;
static uint8_t manual_head_seen;
static int16_t snap_head_yaw_mrad_s;
static int16_t snap_head_pitch_mrad_s;
static uint8_t snap_head_enable;
static uint8_t snap_lower_spin_request;
static uint8_t snap_head_vision_fast;
static uint32_t last_head_update_ms;
static float head_yaw_origin_deg;
static float head_yaw_target_deg;
static float head_yaw_profile_rate_deg_s;
static float head_yaw_speed_feedforward_deg_s;
static uint8_t head_yaw_origin_valid;
static uint8_t head_yaw_active;
static volatile SentryYawLimitFlags_s head_yaw_limit_flags;
static uint8_t head_yaw_last_online = 2u;
#if SENTRY_HEAD_PITCH_ENABLED
static float head_pitch_origin_deg;
static float head_pitch_target_deg;
static uint8_t head_pitch_origin_valid;
static uint8_t head_pitch_active;
#endif
static float target_total_angle_deg[SENTRY_STEER_NAV2_MOTOR_COUNT];
static float drive_target_rpm[SENTRY_STEER_NAV2_MOTOR_COUNT];
static float applied_drive_target_rpm[SENTRY_STEER_NAV2_MOTOR_COUNT];
static uint8_t *usb_rx_buffer;
static void UpdateVisionLink(uint32_t now_ms, uint8_t manual);
static SentryVisionStream_s vision_stream;
static SentryVisionState_s vision_state;
static SentryVisionFeedback_s vision_feedback;
static float vision_yaw_zero_deg;
static uint8_t vision_yaw_zero_valid;
static float vision_ins_yaw_offset_rad;
static uint8_t vision_ins_offset_valid;
static uint8_t vision_ins_was_online;
static uint8_t vision_ins_fault_revoke;
static float chassis_gyro_z_rad_s;
static float vision_referee_piece_speed;
static uint32_t vision_referee_speed_ms;
static uint16_t vision_referee_shot_count;
static uint8_t vision_last_shot_seq;
/* RX ISR owns mailbox writes. Task copies the latest complete frame atomically. */
static uint8_t vision_rx_command[SENTRY_VISION_COMMAND_SIZE];
static volatile uint16_t vision_rx_sequence;
static uint16_t vision_handled_sequence;
static uint16_t vision_handled_invalid;
static volatile uint32_t vision_rx_ms;
static volatile int16_t rx_vx_mm_s;
static volatile int16_t rx_vy_mm_s;
static volatile int16_t rx_wz_mrad_s;
static volatile uint8_t rx_flags;
static uint8_t command_flags;
static float yaw_rad;
static SentryRefereeTelemetry_s telemetry;
#if SENTRY_STEER_NAV2_INS_ENABLED
static Subscriber_t *yaw_sub;
#endif
#if SENTRY_STEER_NAV2_REFEREE_ENABLED
static referee_info_t *referee;
#endif

/* Robot task publishes the limits together for the 1 kHz motor hook. */
typedef struct
{
    float limit_w, buffer_j;
    float spin_fraction[SENTRY_STEER_NAV2_MOTOR_COUNT];
    bool boost;
} PowerSettings_s;
static PowerSettings_s power_settings = {.limit_w = SENTRY_STEER_NAV2_OFFLINE_BUDGET_W, .buffer_j = 40};
static volatile uint8_t power_limited;
static volatile uint16_t rx_sequence;
static uint16_t handled_rx_sequence;
static volatile int16_t rx_feed_indexer_rpm_x10;
static volatile int16_t rx_feed_roller_rpm;
static volatile uint8_t rx_feed_step_request;
static volatile uint8_t rx_feed_flags;
static volatile uint8_t rx_feed_disable_seen;
static volatile uint32_t rx_feed_ms;
static volatile uint16_t rx_feed_sequence;
static uint16_t handled_feed_sequence;
static uint16_t telemetry_sequence;
static uint32_t last_command_ms;
static uint32_t online_stable_start_ms;
static uint32_t last_telemetry_ms;
static uint32_t telemetry_tx_started_ms;
static uint32_t telemetry_busy_started_ms;
static uint32_t telemetry_recovery_count;
static uint32_t last_telemetry_recovery_log_ms;
static uint32_t last_log_ms;
static uint32_t last_slew_ms;
static SentryDriveBrake_s drive_brake;
static uint8_t online_timer_started;
static uint8_t chassis_state = NAV2_CHASSIS_NO_COMMAND;
static uint8_t command_seen;
static volatile uint8_t telemetry_tx_pending;
static uint8_t drive_flip_bitmap;
static uint8_t steer_target_valid_bitmap;
static SteerNav2ControlMode_e control_mode;
static uint16_t drive_common_scale_permille;
static float slewed_vx_mm_s;
static float slewed_vy_mm_s;
static float slewed_wz_mrad_s;
static Publisher_t *dashboard_pub;
static SentrySteerNav2Telemetry_s dashboard_telemetry;
static float ClampFloat(float value, float min_value, float max_value);

volatile SentrySteerNav2State_s sentry_steer_nav2_state;

/* Protocol and kinematics order: LF, RF, LR (ID 4), RR (ID 3). */
static const uint8_t steer_motor_ids[SENTRY_STEER_NAV2_MOTOR_COUNT] = {
    [STEER_NAV2_LF] = CHASSIS_STEER_MOTOR_LF_ID,
    [STEER_NAV2_RF] = CHASSIS_STEER_MOTOR_RF_ID,
    [STEER_NAV2_LR] = CHASSIS_STEER_MOTOR_LB_ID,
    [STEER_NAV2_RR] = CHASSIS_STEER_MOTOR_RB_ID,
};

static const uint8_t drive_motor_ids[SENTRY_STEER_NAV2_MOTOR_COUNT] = {
    [STEER_NAV2_LF] = CHASSIS_DRIVE_MOTOR_LF_ID,
    [STEER_NAV2_RF] = CHASSIS_DRIVE_MOTOR_RF_ID,
    [STEER_NAV2_LR] = CHASSIS_DRIVE_MOTOR_LB_ID,
    [STEER_NAV2_RR] = CHASSIS_DRIVE_MOTOR_RB_ID,
};

static const Motor_Reverse_Flag_e drive_motor_directions[SENTRY_STEER_NAV2_MOTOR_COUNT] = {
    [STEER_NAV2_LF] = CHASSIS_MOTOR_LF_REVERSE,
    [STEER_NAV2_RF] = CHASSIS_MOTOR_RF_REVERSE,
    [STEER_NAV2_LR] = CHASSIS_MOTOR_LB_REVERSE,
    [STEER_NAV2_RR] = CHASSIS_MOTOR_RB_REVERSE,
};

static const uint16_t steer_zero_ecd[SENTRY_STEER_NAV2_MOTOR_COUNT] = {
    [STEER_NAV2_LF] = CHASSIS_STEER_MOTOR_LF_ZERO_ECD,
    [STEER_NAV2_RF] = CHASSIS_STEER_MOTOR_RF_ZERO_ECD,
    [STEER_NAV2_LR] = CHASSIS_STEER_MOTOR_LB_ZERO_ECD,
    [STEER_NAV2_RR] = CHASSIS_STEER_MOTOR_RB_ZERO_ECD,
};

static const int8_t steer_direction_sign[SENTRY_STEER_NAV2_MOTOR_COUNT] = {
    [STEER_NAV2_LF] = CHASSIS_STEER_KEYBOARD_LF_DIRECTION_SIGN,
    [STEER_NAV2_RF] = CHASSIS_STEER_KEYBOARD_RF_DIRECTION_SIGN,
    [STEER_NAV2_LR] = CHASSIS_STEER_KEYBOARD_LR_DIRECTION_SIGN,
    [STEER_NAV2_RR] = CHASSIS_STEER_KEYBOARD_RR_DIRECTION_SIGN,
};

static int16_t ReadI16Le(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static void WriteU16Le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xffu);
    data[1] = (uint8_t)(value >> 8);
}

static void WriteU32Le(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & 0xffu);
    data[1] = (uint8_t)((value >> 8) & 0xffu);
    data[2] = (uint8_t)((value >> 16) & 0xffu);
    data[3] = (uint8_t)(value >> 24);
}

static uint16_t ProtocolCrc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xffffu;

    for (uint16_t i = 0u; i < length; ++i)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0u; bit < 8u; ++bit)
            crc = (crc & 0x8000u) != 0u ? (uint16_t)((crc << 1) ^ 0x1021u)
                                        : (uint16_t)(crc << 1);
    }

    return crc;
}

static int16_t WrapEcdDelta(int32_t delta_ecd)
{
    if (delta_ecd > DJI_ECD_HALF_RANGE)
        delta_ecd -= DJI_ECD_FULL_RANGE;
    else if (delta_ecd < -DJI_ECD_HALF_RANGE)
        delta_ecd += DJI_ECD_FULL_RANGE;

    return (int16_t)delta_ecd;
}

static uint16_t WrapEcdTarget(int32_t target_ecd)
{
    target_ecd %= DJI_ECD_FULL_RANGE;
    if (target_ecd < 0)
        target_ecd += DJI_ECD_FULL_RANGE;
    return (uint16_t)target_ecd;
}

static uint8_t HeadMotorOnline(const DJIMotorInstance *motor)
{
    /* feed_cnt is a DWT timestamp and can be zero after debugger detach.
       Receipt of a full CAN feedback frame is independent of that clock. */
    return motor != NULL && motor->motor_can_instance != NULL &&
           motor->motor_can_instance->rx_len == 8u &&
           DaemonIsOnline(motor->daemon);
}

static uint8_t MotorOnlineBitmap(DJIMotorInstance *const motors[SENTRY_STEER_NAV2_MOTOR_COUNT])
{
    uint8_t bitmap = 0u;

    for (uint8_t i = 0u; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
    {
        if (DaemonIsOnline(motors[i]->daemon))
            bitmap |= (uint8_t)(1u << i);
    }

    return bitmap;
}

static int16_t MotorRpm(const DJIMotorInstance *motor)
{
    float rpm = motor->measure.speed_aps / RPM_2_ANGLE_PER_SEC;
    if (rpm > 32767.0f)
        rpm = 32767.0f;
    else if (rpm < -32768.0f)
        rpm = -32768.0f;
    return (int16_t)lroundf(rpm);
}

static int LogicalDriveMotorRpm(uint8_t index)
{
    int rpm = MotorRpm(drive_motors[index]);

    if (drive_motor_directions[index] == MOTOR_DIRECTION_REVERSE)
        rpm = -rpm;
    return rpm;
}

static int16_t ClampI16(float value)
{
    if (value > 32767.0f)
        value = 32767.0f;
    else if (value < -32768.0f)
        value = -32768.0f;
    return (int16_t)lroundf(value);
}

static int16_t LogicalDriveValue(uint8_t index, float value)
{
    if (drive_motor_directions[index] == MOTOR_DIRECTION_REVERSE)
        value = -value;
    return ClampI16(value);
}

static void PublishDashboardTelemetry(uint8_t command_fresh)
{
    dashboard_telemetry.command_vx_mm_s = sentry_steer_nav2_state.command_vx_mm_s;
    dashboard_telemetry.command_vy_mm_s = sentry_steer_nav2_state.command_vy_mm_s;
    dashboard_telemetry.command_wz_mrad_s = sentry_steer_nav2_state.command_wz_mrad_s;
    dashboard_telemetry.drive_scale_permille = drive_common_scale_permille;
    dashboard_telemetry.steer_online_bitmap = sentry_steer_nav2_state.steer_online_bitmap;
    dashboard_telemetry.drive_online_bitmap = sentry_steer_nav2_state.drive_online_bitmap;
    dashboard_telemetry.aligned_bitmap = sentry_steer_nav2_state.aligned_bitmap;
    dashboard_telemetry.flip_bitmap = drive_flip_bitmap;
    dashboard_telemetry.control_enabled = sentry_steer_nav2_state.control_enabled;
    dashboard_telemetry.command_fresh = command_fresh;

    taskENTER_CRITICAL();
    dashboard_telemetry.head_yaw_online = HeadMotorOnline(head_yaw_motor);
    dashboard_telemetry.head_yaw_active = head_yaw_active;
    dashboard_telemetry.head_yaw_left_limit = head_yaw_limit_flags.at_left_limit;
    dashboard_telemetry.head_yaw_right_limit = head_yaw_limit_flags.at_right_limit;
    dashboard_telemetry.head_yaw_target_deg = head_yaw_target_deg;
    if (head_yaw_motor != NULL)
    {
        dashboard_telemetry.head_yaw_actual_deg = head_yaw_motor->measure.total_angle;
        dashboard_telemetry.head_yaw_actual_speed_deg_s = head_yaw_motor->measure.speed_aps;
        dashboard_telemetry.head_yaw_encoder_raw = head_yaw_motor->measure.ecd;
        dashboard_telemetry.head_yaw_target_speed_deg_s = head_yaw_active
            ? head_yaw_motor->motor_controller.angle_PID.Output + head_yaw_speed_feedforward_deg_s
            : 0.0f;
    }
    taskEXIT_CRITICAL();

    for (uint8_t i = 0u; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
    {
        const int16_t error_ecd = WrapEcdDelta(
            (int32_t)sentry_steer_nav2_state.target_ecd[i] -
            (int32_t)steer_motors[i]->measure.ecd);
        const uint8_t steer_enabled = steer_motors[i]->stop_flag == MOTOR_ENALBED;
        const uint8_t drive_enabled = drive_motors[i]->stop_flag == MOTOR_ENALBED;

        dashboard_telemetry.drive_target_rpm[i] =
            (float)sentry_steer_nav2_state.drive_target_rpm[i];
        dashboard_telemetry.drive_actual_rpm[i] = (float)LogicalDriveMotorRpm(i);
        dashboard_telemetry.steer_target_ecd[i] = sentry_steer_nav2_state.target_ecd[i];
        dashboard_telemetry.steer_actual_ecd[i] = steer_motors[i]->measure.ecd;
        dashboard_telemetry.steer_error_ecd[i] = error_ecd;
        dashboard_telemetry.steer_target_angle_deg[i] = target_total_angle_deg[i];
        dashboard_telemetry.steer_actual_angle_deg[i] = steer_motors[i]->measure.total_angle;
        dashboard_telemetry.steer_target_speed_deg_s[i] =
            steer_enabled ? steer_motors[i]->motor_controller.angle_PID.Output : 0.0f;
        dashboard_telemetry.steer_actual_speed_deg_s[i] = steer_motors[i]->measure.speed_aps;
        dashboard_telemetry.steer_output[i] =
            steer_enabled ? ClampI16(steer_motors[i]->motor_controller.pre_current_ref) : 0;
        dashboard_telemetry.steer_current[i] = steer_motors[i]->measure.real_current;
        dashboard_telemetry.drive_output[i] =
            drive_enabled
                ? LogicalDriveValue(i, drive_motors[i]->motor_controller.pre_current_ref)
                : 0;
        dashboard_telemetry.drive_current[i] =
            LogicalDriveValue(i, (float)drive_motors[i]->measure.real_current);
    }

    /* PubPushMessage shares its queue iterator with the INS publisher. */
    taskENTER_CRITICAL();
    PubPushMessage(dashboard_pub, &dashboard_telemetry);
    taskEXIT_CRITICAL();
}

static void ResetPidState(PIDInstance *pid)
{
    if (pid == NULL)
        return;

    PID_Init_Config_s config = {
        .Kp = pid->Kp,
        .Ki = pid->Ki,
        .Kd = pid->Kd,
        .MaxOut = pid->MaxOut,
        .DeadBand = pid->DeadBand,
        .Improve = pid->Improve,
        .IntegralLimit = pid->IntegralLimit,
        .CoefA = pid->CoefA,
        .CoefB = pid->CoefB,
        .Output_LPF_RC = pid->Output_LPF_RC,
        .Derivative_LPF_RC = pid->Derivative_LPF_RC,
    };

    PIDInit(pid, &config);
}

static void ResetMotorController(DJIMotorInstance *motor)
{
    if (motor == NULL)
        return;

    ResetPidState(&motor->motor_controller.angle_PID);
    ResetPidState(&motor->motor_controller.speed_PID);
    ResetPidState(&motor->motor_controller.current_PID);
    motor->motor_controller.pid_ref = 0.0f;
    motor->motor_controller.pre_current_ref = 0.0f;
}

static void ResetAllMotorControllers(void)
{
    taskENTER_CRITICAL();
    for (uint8_t i = 0u; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
    {
        ResetMotorController(steer_motors[i]);
        ResetMotorController(drive_motors[i]);
    }
    taskEXIT_CRITICAL();
}

static void PrepareClosedLoop(void)
{
    if (control_mode != STEER_NAV2_CONTROL_DISABLED)
        return;

    ResetAllMotorControllers();
}

static void DisableAllMotors(void)
{
    for (uint8_t i = 0u; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
    {
        steer_motors[i]->motor_controller.speed_PID.MaxOut =
            CHASSIS_STEER_NAV2_MAX_STEER_CURRENT;
        DJIMotorSetRef(steer_motors[i], steer_motors[i]->measure.total_angle);
        DJIMotorStop(steer_motors[i]);
        DJIMotorSetRef(drive_motors[i], 0.0f);
        DJIMotorStop(drive_motors[i]);
        drive_target_rpm[i] = 0.0f;
        applied_drive_target_rpm[i] = 0.0f;
        target_total_angle_deg[i] = steer_motors[i]->measure.total_angle;
        sentry_steer_nav2_state.target_ecd[i] = steer_motors[i]->measure.ecd;
        sentry_steer_nav2_state.drive_target_rpm[i] = 0;
    }
    if (control_mode != STEER_NAV2_CONTROL_DISABLED)
        ResetAllMotorControllers();

    slewed_vx_mm_s = 0.0f;
    slewed_vy_mm_s = 0.0f;
    slewed_wz_mrad_s = 0.0f;
    last_slew_ms = 0u;
    drive_flip_bitmap = 0u;
    steer_target_valid_bitmap = 0u;
    drive_brake = (SentryDriveBrake_s){0};
    drive_common_scale_permille = 0u;
    sentry_steer_nav2_state.command_vx_mm_s = 0;
    sentry_steer_nav2_state.command_vy_mm_s = 0;
    sentry_steer_nav2_state.command_wz_mrad_s = 0;
    sentry_steer_nav2_state.control_enabled = 0u;
    control_mode = STEER_NAV2_CONTROL_DISABLED;
}

static void HoldZeroMotion(uint32_t now_ms, bool enabled)
{
    uint8_t aligned_bitmap = 0u;
    const bool moving = control_mode == STEER_NAV2_CONTROL_MOTION;
    if (moving || drive_brake.active)
    {
        int16_t rpm[SENTRY_STEER_NAV2_MOTOR_COUNT];
        for (uint8_t i = 0u; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
            rpm[i] = MotorRpm(drive_motors[i]);
        const bool settled = SentryWheelsSettled(rpm, CHASSIS_STEER_NAV2_DRIVE_BRAKE_SETTLE_RPM);
        SentryUpdateDriveBrake(&drive_brake, now_ms, moving, enabled, settled,
                               CHASSIS_STEER_NAV2_DRIVE_BRAKE_SETTLE_MS,
                               CHASSIS_STEER_NAV2_DRIVE_BRAKE_MAX_MS);
        if (!drive_brake.active && !settled)
            LOGWARNING("[steer-nav2] brake deadline reached with wheels moving");
    }
    if (!drive_brake.active && (!enabled || drive_brake.disable_pending))
    {
        DisableAllMotors();
        sentry_steer_nav2_state.aligned_bitmap = 0u;
        return;
    }
    PrepareClosedLoop();

    for (uint8_t i = 0u; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
    {
        const uint8_t wheel_mask = (uint8_t)(1u << i);

        if ((steer_target_valid_bitmap & wheel_mask) == 0u)
        {
            target_total_angle_deg[i] = steer_motors[i]->measure.total_angle;
            sentry_steer_nav2_state.target_ecd[i] = steer_motors[i]->measure.ecd;
            steer_target_valid_bitmap |= wheel_mask;
        }

        steer_motors[i]->motor_controller.speed_PID.MaxOut =
            CHASSIS_STEER_NAV2_MAX_STEER_CURRENT;
        DJIMotorSetRef(steer_motors[i], target_total_angle_deg[i]);
        DJIMotorEnable(steer_motors[i]);
        DJIMotorSetRef(drive_motors[i], 0.0f);
        if (drive_brake.active)
            DJIMotorEnable(drive_motors[i]);
        else
            DJIMotorStop(drive_motors[i]);
        drive_target_rpm[i] = 0.0f;
        applied_drive_target_rpm[i] = 0.0f;
        sentry_steer_nav2_state.drive_target_rpm[i] = 0;

        const int16_t error_ecd = WrapEcdDelta(
            (int32_t)sentry_steer_nav2_state.target_ecd[i] -
            (int32_t)steer_motors[i]->measure.ecd);
        sentry_steer_nav2_state.current_ecd[i] = steer_motors[i]->measure.ecd;
        sentry_steer_nav2_state.error_ecd[i] = error_ecd;
        if (abs(error_ecd) <= CHASSIS_STEER_NAV2_DRIVE_FULL_ALIGNMENT_ECD)
            aligned_bitmap |= wheel_mask;
    }

    slewed_vx_mm_s = 0.0f;
    slewed_vy_mm_s = 0.0f;
    slewed_wz_mrad_s = 0.0f;
    last_slew_ms = 0u;
    drive_common_scale_permille = 0u;
    sentry_steer_nav2_state.command_vx_mm_s = 0;
    sentry_steer_nav2_state.command_vy_mm_s = 0;
    sentry_steer_nav2_state.command_wz_mrad_s = 0;
    sentry_steer_nav2_state.aligned_bitmap = aligned_bitmap;
    sentry_steer_nav2_state.control_enabled = 1u;
    control_mode = STEER_NAV2_CONTROL_HOLD;
}

static void DecodeCommandFrame(const uint8_t *frame)
{
    const uint16_t received_crc = (uint16_t)frame[NAV2_COMMAND_FRAME_SIZE - 2u] |
                                  ((uint16_t)frame[NAV2_COMMAND_FRAME_SIZE - 1u] << 8);

    if (frame[2] != NAV2_PROTOCOL_VERSION ||
        ProtocolCrc16(frame, NAV2_COMMAND_FRAME_SIZE - 2u) != received_crc)
        return;

    if (frame[3] == HEAD_COMMAND_TYPE)
    {
        rx_head_yaw_mrad_s = ReadI16Le(&frame[6]);
        rx_head_pitch_mrad_s = ReadI16Le(&frame[8]);
        rx_head_enable = frame[12] & NAV2_COMMAND_ENABLE_FLAG;
        rx_lower_spin_request = frame[12] & 0x02u;
        rx_head_vision_fast = (frame[12] & 0x04u) != 0u;
        rx_head_ms = (uint32_t)(xTaskGetTickCountFromISR() * portTICK_PERIOD_MS);
        rx_head_sequence = (uint16_t)(rx_head_sequence + 1u);
        return;
    }
    if (frame[3] == FEED_COMMAND_TYPE)
    {
        rx_feed_indexer_rpm_x10 = ReadI16Le(&frame[6]);
        rx_feed_roller_rpm = ReadI16Le(&frame[8]);
        rx_feed_step_request = frame[10];
        rx_feed_flags = frame[12];
        if ((frame[12] & FEED_FLAG_ENABLE) == 0u)
        {
            rx_feed_disable_seen = 1u;
            SentryFeedNotifyUsbDisableFromIsr();
        }
        rx_feed_ms = (uint32_t)(xTaskGetTickCountFromISR() * portTICK_PERIOD_MS);
        rx_feed_sequence = (uint16_t)(rx_feed_sequence + 1u);
        return;
    }
    if (frame[3] != NAV2_COMMAND_TYPE)
        return;

    rx_vx_mm_s = ReadI16Le(&frame[6]);
    rx_vy_mm_s = ReadI16Le(&frame[8]);
    rx_wz_mrad_s = ReadI16Le(&frame[10]);
    rx_flags = frame[12] & 0x0fu;
    rx_sequence = (uint16_t)(rx_sequence + 1u);
}

static void UpdateHeadYawLimitFlags(uint16_t ecd)
{
    const float relative = SentryYawRelativeDeg(ecd, SENTRY_HEAD_YAW_RIGHT_LIMIT_ECD);
    taskENTER_CRITICAL();
    const SentryYawLimitFlags_s previous = head_yaw_limit_flags;
    head_yaw_limit_flags = SentryYawUpdateLimitFlags(
        relative, HEAD_YAW_LEFT_TRAVEL_DEG, HEAD_YAW_RIGHT_GUARD_DEG,
        HEAD_YAW_LIMIT_TOLERANCE_DEG, HEAD_YAW_LIMIT_BACKOFF_DEG, previous);
    taskEXIT_CRITICAL();
}

static uint8_t HeadYawAtRightLimit(void)
{
    if (!HeadMotorOnline(head_yaw_motor))
        return 0u;
    return head_yaw_limit_flags.at_right_limit;
}

static uint8_t HeadYawAtLeftLimit(void)
{
    if (!HeadMotorOnline(head_yaw_motor))
        return 0u;
    return head_yaw_limit_flags.at_left_limit;
}

static void LimitHeadYawOutput(void)
{
    if (head_yaw_motor == NULL)
        return;
    if (!HeadMotorOnline(head_yaw_motor))
    {
        head_yaw_motor->motor_controller.pre_current_ref = 0.0f;
        return;
    }
    const float relative = SentryYawRelativeDeg(head_yaw_motor->measure.ecd,
                                               SENTRY_HEAD_YAW_RIGHT_LIMIT_ECD);
    UpdateHeadYawLimitFlags(head_yaw_motor->measure.ecd);
    /* This motor uses angle/speed loops with normal output polarity. The
       existing pre-current hook therefore clips the actual outgoing command,
       including speed-PI integral that survives an approach to the edge. */
    head_yaw_motor->motor_controller.pre_current_ref = SentryYawClampOutput(
        head_yaw_motor->motor_controller.pre_current_ref, relative,
        HEAD_YAW_LEFT_TRAVEL_DEG, HEAD_YAW_RIGHT_GUARD_DEG);
    const float output = head_yaw_motor->motor_controller.pre_current_ref;
    if ((head_yaw_limit_flags.at_left_limit && output < 0.0f) ||
        (head_yaw_limit_flags.at_right_limit && output > 0.0f))
        head_yaw_motor->motor_controller.pre_current_ref = 0.0f;
}

static void LimitMotorOutputs(void)
{
    SentryFeedMotorTick((uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS));
    LimitHeadYawOutput();
    taskENTER_CRITICAL();
    const PowerSettings_s settings = power_settings;
    taskEXIT_CRITICAL();
    SentrySwervePowerRequest_s request = {
        .steer_losses = SENTRY_STEER_LOSSES,
        .drive_losses = SENTRY_DRIVE_LOSSES,
        .limit_w = settings.limit_w,
        .buffer_j = settings.buffer_j,
        .boost = settings.boost,
    };
    for (size_t i = 0; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
    {
        const DJIMotorInstance *steer = steer_motors[i], *drive = drive_motors[i];
        /* DJI has already applied motor reversal to the speed reference.
           Direct speed-PI pre_current_ref is the C620 current command and
           shares encoder polarity with shaft speed. */
        const float demand = ClampFloat(drive->motor_controller.pre_current_ref,
                                        -CHASSIS_STEER_NAV2_DRIVE_SPEED_PID_MAX_OUT,
                                        CHASSIS_STEER_NAV2_DRIVE_SPEED_PID_MAX_OUT);
        request.drive[i].torque_nm = drive->stop_flag == MOTOR_STOP ? 0.0f :
            demand * SENTRY_DRIVE_NM_PER_UNIT;
        request.steer[i].torque_nm = steer->stop_flag == MOTOR_STOP ? 0.0f :
            steer->motor_controller.pre_current_ref * SENTRY_STEER_NM_PER_UNIT;
        request.steer[i].omega_rad_s = steer->measure.speed_aps * DEGREE_2_RAD;
        request.drive[i].omega_rad_s = drive->measure.speed_aps * DEGREE_2_RAD;
        request.spin_fraction[i] = settings.spin_fraction[i];
    }
    SentrySwervePower_s power;
    const bool valid = SentrySwerveAllocatePower(&request, &power);
    power_limited = !valid || power.steer_scale < 1 || power.alpha < 1 || power.estimated_w > power.budget_w;
    for (size_t i = 0; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
    {
        Motor_Controller_s *steer = &steer_motors[i]->motor_controller;
        Motor_Controller_s *drive = &drive_motors[i]->motor_controller;
        steer->pre_current_ref = valid ? steer->pre_current_ref * power.steer_scale : 0.0f;
        drive->pre_current_ref = valid ? drive->pre_current_ref * power.drive_scale[i] : 0.0f;
    }
}

static void UpdateHeadYawMotor(float dt_s, uint8_t enabled)
{
    if (!HeadMotorOnline(head_yaw_motor))
    {
        taskENTER_CRITICAL();
        if (head_yaw_motor != NULL)
            DJIMotorStop(head_yaw_motor);
        head_yaw_speed_feedforward_deg_s = 0.0f;
        head_yaw_profile_rate_deg_s = 0.0f;
        head_yaw_active = 0u;
        taskEXIT_CRITICAL();
        return;
    }

    taskENTER_CRITICAL();
    const uint16_t ecd = head_yaw_motor->measure.ecd;
    const float current = head_yaw_motor->measure.total_angle;
    taskEXIT_CRITICAL();
    const float relative = SentryYawRelativeDeg(ecd, SENTRY_HEAD_YAW_RIGHT_LIMIT_ECD);
    head_yaw_origin_deg = current - relative;
    head_yaw_origin_valid = isfinite(relative);
    UpdateHeadYawLimitFlags(ecd);

    const float previous_target = head_yaw_active ? head_yaw_target_deg : current;
    float motor_rate = (float)snap_head_yaw_mrad_s * (float)SENTRY_HEAD_YAW_COMMAND_SIGN;
    if (vision_state.active)
    {
        const uint32_t vision_now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        const int32_t age_ms = (int32_t)(vision_now - vision_state.command_ms);
        if (age_ms < -10 || age_ms > (int32_t)SENTRY_VISION_TIMEOUT_MS ||
            !isfinite(relative) || !isfinite(vision_feedback.yaw))
        {
            vision_state.active = 0u;
            vision_state.seen = 0u;
            vision_state.flags = (vision_state.flags & (uint8_t)~SENTRY_VISION_ACTIVE) |
                                  SENTRY_VISION_TIMEOUT;
            enabled = 0u;
            motor_rate = 0.0f;
        }
        else
        {
            const float age = ClampFloat(age_ms > 0 ? (float)age_ms * 0.001f : 0.0f,
                                         0.0f, 0.2f);
            const float sp_target = vision_state.command.yaw +
                                    vision_state.command.yaw_rate * age +
                                    0.5f * vision_state.command.yaw_accel * age * age;
            const float sp_vel = vision_state.command.yaw_rate +
                                 vision_state.command.yaw_accel * age;
            const float err_meas_rad = remainderf(sp_target - vision_feedback.yaw, 6.283185307f);
            const float raw_rel_deg = relative + err_meas_rad * RAD_2_DEGREE * (float)HEAD_YAW_SP_COMMAND_SIGN;
            const float desired_rel_deg = ClampFloat(raw_rel_deg,
                                                     -HEAD_YAW_LEFT_TRAVEL_DEG,
                                                     -HEAD_YAW_RIGHT_GUARD_DEG);
            const float prev_rel_deg = previous_target - head_yaw_origin_deg;
            const float err_ref_rad = (desired_rel_deg - prev_rel_deg) * DEGREE_2_RAD;
            const float max_rate_rad_s = SENTRY_HEAD_YAW_VISION_MAX_RATE_MRAD_S * 0.001f;
            /* Smooth damped C1 time-optimal reference tracker:
               - Soft gain taper inside +-0.4 deg (0.007 rad) quiets single-frame PnP jitter.
               - brake_traj=26 stays at half of profile brake=52 for near-zero overshoot.
               - Same-direction FF tapers off on large steps (>3 deg) to avoid switch overshoot.
               - Counter-rotates chassis INS yaw rate for zero-lag beyblade / moving lock! */
            const float kp_traj = 28.0f;
            const float brake_traj = 26.0f;
            const float taper_rad = 0.007f;
            const float abs_err = fabsf(err_ref_rad);
            const float kp_eff = abs_err < taper_rad
                                     ? kp_traj * (0.25f + 0.75f * (abs_err / taper_rad))
                                     : kp_traj;
            const float v_p_mag = fminf(kp_eff * abs_err, sqrtf(2.0f * brake_traj * abs_err));
            const float v_p = err_ref_rad >= 0.0f ? v_p_mag : -v_p_mag;
            const float chassis_sp_rate =
                isfinite(vision_feedback.chassis_yaw_rate) ? vision_feedback.chassis_yaw_rate : 0.0f;
            const float rel_sp_vel = sp_vel - chassis_sp_rate;
            float v_ff = ClampFloat(rel_sp_vel * (float)HEAD_YAW_SP_COMMAND_SIGN,
                                    -max_rate_rad_s, max_rate_rad_s);
            if (abs_err > 0.05f && ((v_ff > 0.0f && err_ref_rad > 0.0f) || (v_ff < 0.0f && err_ref_rad < 0.0f)))
            {
                const float blend = ClampFloat(1.0f - (abs_err - 0.05f) / 0.07f, 0.0f, 1.0f);
                v_ff *= blend;
            }
            if ((desired_rel_deg <= -HEAD_YAW_LEFT_TRAVEL_DEG && v_ff < 0.0f) ||
                (desired_rel_deg >= -HEAD_YAW_RIGHT_GUARD_DEG && v_ff > 0.0f))
                v_ff = 0.0f;
            const float requested_rate = ClampFloat(v_p + v_ff, -max_rate_rad_s, max_rate_rad_s);
            motor_rate = requested_rate * 1000.0f;
        }
    }
    const uint8_t fast_profile = vision_state.active || (enabled && snap_head_vision_fast);
    const float max_rate_mrad_s = fast_profile ? SENTRY_HEAD_YAW_VISION_MAX_RATE_MRAD_S
                                               : SENTRY_HEAD_YAW_MAX_RATE_MRAD_S;
    const float accel_rad_s2 = fast_profile ? SENTRY_HEAD_YAW_VISION_ACCEL_RAD_S2
                                            : SENTRY_HEAD_YAW_ACCEL_RAD_S2;
    const float brake_rad_s2 = fast_profile ? SENTRY_HEAD_YAW_VISION_BRAKE_RAD_S2
                                            : SENTRY_HEAD_YAW_BRAKE_RAD_S2;
    const SentryYawProfileResult_s profile = SentryYawProfileStep(
        motor_rate * 0.001f * RAD_2_DEGREE, head_yaw_profile_rate_deg_s,
        relative, previous_target - head_yaw_origin_deg,
        HEAD_YAW_LEFT_TRAVEL_DEG, HEAD_YAW_RIGHT_GUARD_DEG,
        max_rate_mrad_s * 0.001f * RAD_2_DEGREE,
        accel_rad_s2 * RAD_2_DEGREE,
        brake_rad_s2 * RAD_2_DEGREE, dt_s,
        head_yaw_limit_flags.at_left_limit, head_yaw_limit_flags.at_right_limit);
    const float logical_rate = profile.rate_deg_s * DEGREE_2_RAD * 1000.0f *
                               (float)SENTRY_HEAD_YAW_COMMAND_SIGN;
    const SentryYawLimitResult_s limited = SentryYawLimitStepBounded(
        ecd, SENTRY_HEAD_YAW_RIGHT_LIMIT_ECD, current, head_yaw_target_deg,
        logical_rate, SENTRY_HEAD_YAW_COMMAND_SIGN,
        HEAD_YAW_LEFT_TRAVEL_DEG, HEAD_YAW_RIGHT_GUARD_DEG, dt_s, head_yaw_active,
        max_rate_mrad_s);
    const uint8_t blocked =
        (head_yaw_limit_flags.at_left_limit && motor_rate <= 0.0f) ||
        (head_yaw_limit_flags.at_right_limit && motor_rate >= 0.0f);
    if (!enabled || !profile.valid || !limited.enabled || blocked)
    {
        taskENTER_CRITICAL();
        DJIMotorStop(head_yaw_motor);
        if (head_yaw_active)
            ResetMotorController(head_yaw_motor);
        head_yaw_speed_feedforward_deg_s = 0.0f;
        head_yaw_profile_rate_deg_s = 0.0f;
        head_yaw_active = 0u;
        head_yaw_target_deg = current;
        DJIMotorSetRef(head_yaw_motor, current);
        taskEXIT_CRITICAL();
        return;
    }
    /* Feed the velocity of the actual limited target, including edge clipping,
       rather than a raw key rate. Publish it with the target before motorTask. */
    const float max_target_rate = max_rate_mrad_s * 0.001f * RAD_2_DEGREE;
    const float feedforward = ClampFloat((limited.target_deg - previous_target) / dt_s,
                                        -max_target_rate, max_target_rate) *
                              SENTRY_HEAD_YAW_SPEED_FEEDFORWARD_GAIN;
    taskENTER_CRITICAL();
    if (!head_yaw_active)
        ResetMotorController(head_yaw_motor);
    head_yaw_speed_feedforward_deg_s = feedforward;
    head_yaw_profile_rate_deg_s = profile.rate_deg_s;
    head_yaw_target_deg = limited.target_deg;
    head_yaw_active = 1u;
    DJIMotorSetRef(head_yaw_motor, head_yaw_target_deg);
    DJIMotorEnable(head_yaw_motor);
    taskEXIT_CRITICAL();
}

#if SENTRY_HEAD_PITCH_ENABLED
static void UpdateHeadMotor(DJIMotorInstance *motor, float *origin_deg,
                           float *target_deg, uint8_t *origin_valid, uint8_t *active,
                           int16_t rate_mrad_s, float travel_deg, float dt_s,
                           uint8_t enabled)
{
    if (!HeadMotorOnline(motor))
    {
        if (motor != NULL)
            DJIMotorStop(motor);
        *active = 0u;
        return;
    }
    if (!*origin_valid)
    {
        *origin_deg = motor->measure.total_angle;
        *target_deg = *origin_deg;
        *origin_valid = 1u;
    }
    if (!enabled)
    {
        DJIMotorStop(motor);
        *active = 0u;
        return;
    }
    if (!*active)
    {
        const float angle = motor->measure.total_angle;
        if (angle < *origin_deg - travel_deg || angle > *origin_deg + travel_deg)
        {
            DJIMotorStop(motor);
            return;
        }
        taskENTER_CRITICAL();
        ResetMotorController(motor);
        taskEXIT_CRITICAL();
        *target_deg = angle;
        *active = 1u;
    }
    const float rate = ClampFloat((float)rate_mrad_s, -300.0f, 300.0f);
    *target_deg = ClampFloat(*target_deg + rate * 0.001f * RAD_2_DEGREE * dt_s,
                             *origin_deg - travel_deg, *origin_deg + travel_deg);
    DJIMotorSetRef(motor, *target_deg);
    DJIMotorEnable(motor);
}
#endif

static void PollLowerYawStatus(uint32_t now_ms)
{
    static uint32_t last_request_ms;
    if (now_ms - last_request_ms < LOWER_YAW_STATUS_PERIOD_MS)
        return;

    last_request_ms = now_ms;
    DMMotorReadEscId(lower_yaw_motor, SENTRY_LOWER_YAW_MOTOR_ID);
}

static uint8_t DjiRxIdTakenBy(const DJIMotorInstance *motor, const FDCAN_HandleTypeDef *bus, uint32_t rx_id)
{
    return motor != NULL && motor->motor_can_instance != NULL &&
           motor->motor_can_instance->can_handle == bus && motor->motor_can_instance->rx_id == rx_id;
}

/* The DJI driver spins forever on an ID clash, so feed registration asks here first. */
static uint8_t Nav2DjiRxIdTaken(const FDCAN_HandleTypeDef *bus, uint32_t rx_id)
{
    for (uint8_t i = 0u; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
    {
        if (DjiRxIdTakenBy(steer_motors[i], bus, rx_id) || DjiRxIdTakenBy(drive_motors[i], bus, rx_id))
            return 1u;
    }
#if SENTRY_HEAD_PITCH_ENABLED
    if (DjiRxIdTakenBy(head_pitch_motor, bus, rx_id))
        return 1u;
#endif
    return DjiRxIdTakenBy(head_yaw_motor, bus, rx_id);
}

static uint8_t Nav2AnyDjiRxIdTaken(const FDCAN_HandleTypeDef *bus, uint32_t rx_id)
{
    return Nav2DjiRxIdTaken(bus, rx_id) || SentryFeedUsesRxId(bus, rx_id);
}

static uint8_t LowerYawSpeedIdConflicts(const FDCAN_HandleTypeDef *lower_bus, uint32_t lower_id,
                                        const FDCAN_HandleTypeDef *head_bus, uint32_t head_feedback_id)
{
    return lower_bus == head_bus &&
           DM_SPEED_CONTROL_CAN_OFFSET + lower_id == head_feedback_id;
}

static void UpdateManualHead(uint32_t now_ms)
{
    const uint8_t yaw_online = HeadMotorOnline(head_yaw_motor);
    if (yaw_online != head_yaw_last_online)
    {
        head_yaw_last_online = yaw_online;
        if (yaw_online)
            LOGINFO("[steer-nav2] head yaw online");
        else
            LOGWARNING("[steer-nav2] head yaw offline");
    }
    /* Atomically snapshot the entire manual head RX mailbox + ISR receipt timestamp. */
    taskENTER_CRITICAL();
    if (handled_head_sequence != rx_head_sequence)
    {
        handled_head_sequence = rx_head_sequence;
        last_head_command_ms = rx_head_ms;
        manual_head_seen = 1u;
        snap_head_yaw_mrad_s = rx_head_yaw_mrad_s;
        snap_head_pitch_mrad_s = rx_head_pitch_mrad_s;
        snap_head_enable = rx_head_enable;
        snap_lower_spin_request = rx_lower_spin_request;
        snap_head_vision_fast = rx_head_vision_fast;
    }
    taskEXIT_CRITICAL();
    const int32_t head_age_ms = (int32_t)(now_ms - last_head_command_ms);
    const uint8_t enabled = manual_head_seen && snap_head_enable &&
        head_age_ms >= -10 && head_age_ms <= (int32_t)SENTRY_HEAD_COMMAND_TIMEOUT_MS;
    float dt_s = 0.005f;
    if (last_head_update_ms != 0u)
        dt_s = ClampFloat((float)(now_ms - last_head_update_ms) * 0.001f,
                          0.0f, 0.05f);
    last_head_update_ms = now_ms;
    const uint8_t manual_active = enabled &&
        (snap_head_yaw_mrad_s != 0 || snap_head_pitch_mrad_s != 0 || snap_lower_spin_request);
    UpdateVisionLink(now_ms, manual_active);
    UpdateHeadYawMotor(dt_s, enabled || (vision_state.active && (vision_feedback.capabilities & SENTRY_VISION_YAW)));
#if SENTRY_HEAD_PITCH_ENABLED
    UpdateHeadMotor(head_pitch_motor, &head_pitch_origin_deg, &head_pitch_target_deg,
                   &head_pitch_origin_valid, &head_pitch_active, snap_head_pitch_mrad_s,
                   SENTRY_HEAD_PITCH_TRAVEL_DEG, dt_s, enabled);
#endif
    if (vision_state.active && (vision_feedback.capabilities & SENTRY_VISION_PITCH))
    {
        const int32_t v_age_ms = (int32_t)(now_ms - vision_state.command_ms);
        const float v_age = ClampFloat(v_age_ms > 0 ? (float)v_age_ms * 0.001f : 0.0f,
                                       0.0f, 0.2f);
        const float sp_pitch = vision_state.command.pitch +
                               vision_state.command.pitch_rate * v_age +
                               0.5f * vision_state.command.pitch_accel * v_age * v_age;
        const float sp_pitch_vel = vision_state.command.pitch_rate +
                                   vision_state.command.pitch_accel * v_age;
        SentryPitchUpdateVision(now_ms, dt_s, 1u, sp_pitch, sp_pitch_vel);
    }
    else
    {
        SentryPitchUpdate(now_ms, dt_s, enabled, snap_head_pitch_mrad_s);
    }
    if (lower_yaw_motor == NULL)
        return;

    const uint8_t lower_online = DMMotorIsOnline(lower_yaw_motor);
    const uint8_t lower_request = enabled && snap_lower_spin_request && !lower_yaw_can_conflict;
    if (lower_online != lower_yaw_last_online)
    {
        lower_yaw_last_online = lower_online;
        if (lower_online)
            LOGINFO("[steer-nav2] lower yaw online");
        else
            LOGWARNING("[steer-nav2] lower yaw offline");
    }
    if (lower_request != lower_yaw_last_request)
    {
        lower_yaw_last_request = lower_request;
        LOGINFO("[steer-nav2] lower yaw spin request=%u",
                (unsigned int)lower_request);
    }

    if (!enabled)
    {
        DMMotorStop(lower_yaw_motor);
        lower_yaw_spinning = 0u;
    }
    else if (lower_request)
    {
        DMMotorEnable(lower_yaw_motor);
        DMMotorSetRef(lower_yaw_motor,
                      lower_online && DMMotorIsEnabled(lower_yaw_motor) ?
                          SENTRY_LOWER_YAW_SPIN_RAD_S : 0.0f);
        lower_yaw_spinning = 1u;
    }
    else if (lower_yaw_spinning)
    {
        DMMotorSetRef(lower_yaw_motor, 0.0f);
        if (!lower_online || fabsf(lower_yaw_motor->measure.velocity) < 0.15f)
        {
            DMMotorStop(lower_yaw_motor);
            lower_yaw_spinning = 0u;
        }
    }

    if (!lower_yaw_spinning)
        PollLowerYawStatus(now_ms);
}

static void MixedCommandFrame(void *context, const uint8_t *frame, size_t length)
{
    (void)context;
    if (length == NAV2_COMMAND_FRAME_SIZE)
        DecodeCommandFrame(frame);
    else
    {
        memcpy(vision_rx_command, frame, SENTRY_VISION_COMMAND_SIZE);
        vision_rx_ms = (uint32_t)(xTaskGetTickCountFromISR() * portTICK_PERIOD_MS);
        ++vision_rx_sequence;
    }
}

static void Nav2UsbRxCallback(uint16_t length)
{
    SentryVisionStreamPush(&vision_stream, usb_rx_buffer, length, MixedCommandFrame, NULL);
}

uint8_t SentryVisionReadFeedback(SentryVisionFeedback_s *f)
{
    if (f == NULL)
        return 0u;
    memset(f, 0, sizeof(*f));
    const uint8_t yaw_online = HeadMotorOnline(head_yaw_motor);
    const uint8_t pitch_avail = SentryPitchAvailable();
    if (!yaw_online && !pitch_avail)
        return 0u;

    const uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    float sp_yaw_rad = 0.0f;
    float sp_yaw_rate_rad_s = 0.0f;
    float chassis_sp_rate = 0.0f;
    if (yaw_online)
    {
        taskENTER_CRITICAL();
        const float total_angle = head_yaw_motor->measure.total_angle;
        const float speed_aps = head_yaw_motor->measure.speed_aps;
        taskEXIT_CRITICAL();
        if (!vision_yaw_zero_valid && isfinite(total_angle))
        {
            vision_yaw_zero_deg = total_angle;
            vision_yaw_zero_valid = 1u;
        }
        float head_rel_yaw = 0.0f;
        float head_rel_rate = 0.0f;
        if (vision_yaw_zero_valid && isfinite(total_angle))
            head_rel_yaw = remainderf((total_angle - vision_yaw_zero_deg) * DEGREE_2_RAD, 6.283185307f);
        if (isfinite(speed_aps))
            head_rel_rate = ClampFloat(speed_aps * DEGREE_2_RAD, -90.0f, 90.0f);

        /* Fuse chassis INS world yaw (CCW positive -> negate into SP wire CW-positive frame)
           so stationary targets stay stationary in world frame while driving or beyblading.
           If INS drops after previously contributing, trigger an explicit frame discontinuity
           revocation so the tracker resets cleanly instead of chasing a shifted world frame. */
        float chassis_sp_yaw = 0.0f;
        if (telemetry.ins_online && isfinite(yaw_rad))
        {
            if (!vision_ins_offset_valid)
            {
                vision_ins_yaw_offset_rad = yaw_rad;
                vision_ins_offset_valid = 1u;
                if (vision_ins_was_online)
                    vision_ins_fault_revoke = 1u;
            }
            vision_ins_was_online = 1u;
            chassis_sp_yaw = remainderf(-(yaw_rad - vision_ins_yaw_offset_rad), 6.283185307f);
            if (isfinite(chassis_gyro_z_rad_s))
                chassis_sp_rate = ClampFloat(-chassis_gyro_z_rad_s, -90.0f, 90.0f);
        }
        else
        {
            if (vision_ins_was_online)
                vision_ins_fault_revoke = 1u;
            vision_ins_offset_valid = 0u;
        }
        sp_yaw_rad = remainderf(head_rel_yaw + chassis_sp_yaw, 6.283185307f);
        sp_yaw_rate_rad_s = ClampFloat(head_rel_rate + chassis_sp_rate, -90.0f, 90.0f);
    }

    float pitch_rad = 0.0f;
    float pitch_rate_rad_s = 0.0f;
    uint8_t pitch_measured = 0u;
    SentryPitchStatus_s pstat;
    SentryPitchGetStatus(&pstat);
    if (pitch_avail && SentryPitchOnline() && pstat.feedback_count > 0u && isfinite(pstat.position_rad))
    {
        pitch_rad = ClampFloat((pstat.position_rad - SENTRY_PITCH_DM_ZERO_RAD) * SENTRY_PITCH_DM_UP_SIGN,
                               -1.5f, 1.5f);
        if (isfinite(pstat.velocity_rad_s))
            pitch_rate_rad_s = ClampFloat(pstat.velocity_rad_s * SENTRY_PITCH_DM_UP_SIGN, -90.0f, 90.0f);
        pitch_measured = 1u;
    }

    const float cz = cosf(sp_yaw_rad * 0.5f);
    const float sz = sinf(sp_yaw_rad * 0.5f);
    const float cx = cosf(pitch_rad * 0.5f);
    const float sx = sinf(pitch_rad * 0.5f);

    f->timestamp_ms = now_ms;
    f->capabilities = SENTRY_VISION_PIECE_SPEED | SENTRY_VISION_PIECE_COUNT;
    if (!vision_ins_fault_revoke)
        f->capabilities |= SENTRY_VISION_ATTITUDE;
    if (yaw_online)
        f->capabilities |= SENTRY_VISION_YAW;
    if (pitch_measured)
        f->capabilities |= SENTRY_VISION_PITCH;
    f->armed = vision_ins_fault_revoke ? 0u : 1u;
    f->work_mode = vision_ins_fault_revoke ? 0u : 1u;
    if (vision_ins_fault_revoke && telemetry.ins_online && vision_ins_offset_valid)
        vision_ins_fault_revoke = 0u;
    f->quaternion[0] = cz * cx;
    f->quaternion[1] = cz * sx;
    f->quaternion[2] = sz * sx;
    f->quaternion[3] = sz * cx;
    f->yaw = sp_yaw_rad;
    f->pitch = pitch_rad;
    f->roll = 0.0f;
    f->yaw_rate = sp_yaw_rate_rad_s;
    f->pitch_rate = pitch_rate_rad_s;
    f->chassis_yaw_rate = chassis_sp_rate;
    const uint8_t speed_fresh =
        (vision_referee_speed_ms != 0u) && ((uint32_t)(now_ms - vision_referee_speed_ms) <= 60000u);
    f->piece_speed = (speed_fresh && isfinite(vision_referee_piece_speed) &&
                      vision_referee_piece_speed >= 14.0f && vision_referee_piece_speed <= 30.0f)
                         ? vision_referee_piece_speed
                         : 25.0f;
    f->piece_count = vision_referee_shot_count;
    return 1u;
}

static void UpdateVisionLink(uint32_t now_ms, uint8_t manual)
{
    (void)now_ms;
    SentryVisionFeedback_s sample = {0};
    if (!SentryVisionReadFeedback(&sample))
        memset(&sample, 0, sizeof(sample));
    /* Guarded yaw + DaMiao pitch; firing/feeding remains permanently masked off. */
    sample.capabilities &= (SENTRY_VISION_YAW | SENTRY_VISION_PITCH | SENTRY_VISION_ATTITUDE |
                            SENTRY_VISION_PIECE_SPEED | SENTRY_VISION_PIECE_COUNT);
    if (!HeadMotorOnline(head_yaw_motor))
        sample.capabilities &= (uint8_t)~SENTRY_VISION_YAW;
    if (!SentryPitchAvailable() || !SentryPitchOnline())
        sample.capabilities &= (uint8_t)~SENTRY_VISION_PITCH;
    vision_feedback = sample;
    uint8_t frame[SENTRY_VISION_COMMAND_SIZE];
    uint32_t received_ms = 0u;
    uint8_t received = 0u;
    uint16_t invalid_count;
    taskENTER_CRITICAL();
    invalid_count = vision_stream.invalid_sp_count;
    if (vision_handled_sequence != vision_rx_sequence)
    {
        vision_handled_sequence = vision_rx_sequence;
        memcpy(frame, vision_rx_command, sizeof(frame));
        received_ms = vision_rx_ms;
        received = 1u;
    }
    taskEXIT_CRITICAL();
    /* Take evaluation timestamp AFTER snapshotting feedback & RX mailbox so eval_ms >= both. */
    const uint32_t eval_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    if (invalid_count != vision_handled_invalid)
    {
        vision_state.rejected_count += (uint16_t)(invalid_count - vision_handled_invalid);
        vision_handled_invalid = invalid_count;
        vision_state.seen = 0u;
        vision_state.flags |= SENTRY_VISION_REJECTED;
        /* A bad frame in this RX batch revokes even an adjacent valid command. */
        received = 0u;
    }
    if (received)
    {
        SentryVisionAccept(&vision_state, frame, sizeof(frame), eval_ms, &vision_feedback);
        vision_state.command_ms = received_ms;
    }
    SentryVisionUpdate(&vision_state, &vision_feedback, eval_ms, manual);
}

static void Nav2UsbTxCallback(uint16_t length)
{
    (void)length;
    telemetry_tx_pending = 0u;
}

static float ClampFloat(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

static uint8_t IsMotionCommand(float vx_mm_s, float vy_mm_s, float wz_mrad_s)
{
    return fabsf(vx_mm_s) >= CHASSIS_STEER_NAV2_STOP_TRANSLATION_MM_S ||
           fabsf(vy_mm_s) >= CHASSIS_STEER_NAV2_STOP_TRANSLATION_MM_S ||
           fabsf(wz_mrad_s) >= CHASSIS_STEER_NAV2_STOP_ANGULAR_MRAD_S;
}

static float SlewScalar(float current, float target, float max_delta)
{
    const float delta = target - current;

    if (delta > max_delta)
        return current + max_delta;
    if (delta < -max_delta)
        return current - max_delta;
    return target;
}

static void SlewMotionCommand(uint32_t now_ms,
                              float target_vx_mm_s,
                              float target_vy_mm_s,
                              float target_wz_mrad_s)
{
    float dt_s = 0.005f;

    if (last_slew_ms != 0u)
    {
        const uint32_t elapsed_ms = now_ms - last_slew_ms;
        if (elapsed_ms > 0u)
            dt_s = ClampFloat((float)elapsed_ms * 0.001f, 0.001f, 0.05f);
    }
    last_slew_ms = now_ms;

    const float delta_vx = target_vx_mm_s - slewed_vx_mm_s;
    const float delta_vy = target_vy_mm_s - slewed_vy_mm_s;
    const float delta_speed = sqrtf(delta_vx * delta_vx + delta_vy * delta_vy);
    const float max_translation_delta =
        CHASSIS_STEER_NAV2_MAX_TRANSLATION_ACCEL_MM_S2 * dt_s;

    if (delta_speed > max_translation_delta && delta_speed > 0.0f)
    {
        const float scale = max_translation_delta / delta_speed;
        slewed_vx_mm_s += delta_vx * scale;
        slewed_vy_mm_s += delta_vy * scale;
    }
    else
    {
        slewed_vx_mm_s = target_vx_mm_s;
        slewed_vy_mm_s = target_vy_mm_s;
    }

    slewed_wz_mrad_s = SlewScalar(
        slewed_wz_mrad_s,
        target_wz_mrad_s,
        CHASSIS_STEER_NAV2_MAX_ANGULAR_ACCEL_MRAD_S2 * dt_s);
}

static bool CalculateSwerveTargets(float vx_mm_s, float vy_mm_s, float wz_mrad_s)
{
    const SentrySwerveLimits_s limits = {
        .rpm_per_mm_s = 60.0f * REDUCTION_RATIO_WHEEL / (PI2 * RADIUS_WHEEL),
        .max_rpm = CHASSIS_STEER_NAV2_MAX_DRIVE_RPM,
        .world_frame = (command_flags & NAV2_COMMAND_WORLD_FRAME_FLAG) != 0,
        .spin_priority = (command_flags & NAV2_COMMAND_SPIN_PRIORITY_FLAG) != 0,
        .yaw_rad = yaw_rad,
        .phase_lead_s = SENTRY_STEER_NAV2_PHASE_LEAD_S,
    };
    const SentrySwerveTwist_s command = {vx_mm_s, vy_mm_s, wz_mrad_s * 0.001f};
    float steering[SENTRY_STEER_NAV2_MOTOR_COUNT];
    for (size_t i = 0; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
        steering[i] = -steer_direction_sign[i] * WrapEcdDelta(
            (int32_t)steer_motors[i]->measure.ecd - steer_zero_ecd[i]) * (PI2 / DJI_ECD_FULL_RANGE);

    SentrySwerveTargets_s targets;
    if (!SentrySwerveInverseKinematics(command, &limits, steering, &targets))
        return false;

    taskENTER_CRITICAL();
    memcpy(power_settings.spin_fraction, targets.spin_fraction, sizeof(targets.spin_fraction));
    taskEXIT_CRITICAL();
    float min_alignment = 1.0f;
    for (uint8_t i = 0u; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
    {
        const uint8_t wheel_mask = (uint8_t)(1u << i);
        const float x = targets.wheels[i].vx_mm_s, y = targets.wheels[i].vy_mm_s;
        const float speed = sqrtf(x * x + y * y);
        drive_target_rpm[i] = targets.rpm[i];
        if (speed < CHASSIS_STEER_NAV2_DIRECTION_HOLD_MM_S)
        {
            drive_target_rpm[i] = 0.0f;
            if ((steer_target_valid_bitmap & wheel_mask) == 0u)
            {
                target_total_angle_deg[i] = steer_motors[i]->measure.total_angle;
                sentry_steer_nav2_state.target_ecd[i] = steer_motors[i]->measure.ecd;
            }
            sentry_steer_nav2_state.drive_target_rpm[i] = 0;
            continue;
        }

        min_alignment = fminf(min_alignment, targets.rpm[i] / (speed * limits.rpm_per_mm_s));
        const int32_t direction_offset_ecd =
            (int32_t)lroundf(atan2f(-y, x) * (float)DJI_ECD_FULL_RANGE /
                             (2.0f * PI));
        uint16_t target_ecd = WrapEcdTarget(
            (int32_t)steer_zero_ecd[i] +
            (int32_t)steer_direction_sign[i] * direction_offset_ecd);
        int16_t delta_ecd = WrapEcdDelta(
            (int32_t)target_ecd - (int32_t)steer_motors[i]->measure.ecd);
        const int16_t main_delta_ecd = delta_ecd;
        const int16_t main_abs_delta_ecd = (int16_t)abs(main_delta_ecd);
        float drive_sign = 1.0f;

        if ((drive_flip_bitmap & wheel_mask) != 0u)
        {
            if (main_abs_delta_ecd <= CHASSIS_STEER_NAV2_FLIP_EXIT_ECD)
                drive_flip_bitmap &= (uint8_t)~wheel_mask;
        }
        else if (main_abs_delta_ecd >= CHASSIS_STEER_NAV2_FLIP_ENTER_ECD)
        {
            drive_flip_bitmap |= wheel_mask;
        }

        if ((drive_flip_bitmap & wheel_mask) != 0u)
        {
            delta_ecd = main_delta_ecd >= 0
                            ? (int16_t)(main_delta_ecd - DJI_ECD_HALF_RANGE)
                            : (int16_t)(main_delta_ecd + DJI_ECD_HALF_RANGE);
            drive_sign = -1.0f;
        }

        target_ecd = WrapEcdTarget(
            (int32_t)steer_motors[i]->measure.ecd + (int32_t)delta_ecd);
        target_total_angle_deg[i] = steer_motors[i]->measure.total_angle +
                                    (float)delta_ecd * ECD_ANGLE_COEF_DJI;
        drive_target_rpm[i] *= drive_sign;
        sentry_steer_nav2_state.target_ecd[i] = target_ecd;
        steer_target_valid_bitmap |= wheel_mask;
    }
    drive_common_scale_permille = (uint16_t)lroundf(min_alignment * 1000.0f);
    return true;
}

static float SteerCurrentLimit(int16_t abs_error_ecd)
{
    if (abs_error_ecd <= CHASSIS_STEER_NAV2_BOOST_START_ECD)
        return CHASSIS_STEER_NAV2_MAX_STEER_CURRENT;
    if (abs_error_ecd >= CHASSIS_STEER_NAV2_BOOST_FULL_ECD)
        return CHASSIS_STEER_NAV2_BOOST_MAX_STEER_CURRENT;

    const float boost_scale =
        (float)(abs_error_ecd - CHASSIS_STEER_NAV2_BOOST_START_ECD) /
        (float)(CHASSIS_STEER_NAV2_BOOST_FULL_ECD -
                CHASSIS_STEER_NAV2_BOOST_START_ECD);
    return CHASSIS_STEER_NAV2_MAX_STEER_CURRENT +
           boost_scale * (CHASSIS_STEER_NAV2_BOOST_MAX_STEER_CURRENT -
                          CHASSIS_STEER_NAV2_MAX_STEER_CURRENT);
}

static uint8_t ApplySwerveTargets(void)
{
    uint8_t aligned_bitmap = 0u;

    for (uint8_t i = 0u; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
    {
        const int16_t error_ecd = WrapEcdDelta(
            (int32_t)sentry_steer_nav2_state.target_ecd[i] -
            (int32_t)steer_motors[i]->measure.ecd);
        const int16_t abs_error_ecd = (int16_t)abs(error_ecd);

        sentry_steer_nav2_state.current_ecd[i] = steer_motors[i]->measure.ecd;
        sentry_steer_nav2_state.error_ecd[i] = error_ecd;
        steer_motors[i]->motor_controller.speed_PID.MaxOut =
            SteerCurrentLimit(abs_error_ecd);
        DJIMotorSetRef(steer_motors[i], target_total_angle_deg[i]);
        DJIMotorEnable(steer_motors[i]);

        const uint8_t wheel_mask = (uint8_t)(1u << i);

        if (abs_error_ecd <= CHASSIS_STEER_NAV2_DRIVE_FULL_ALIGNMENT_ECD)
            aligned_bitmap |= wheel_mask;

        applied_drive_target_rpm[i] = drive_target_rpm[i];
        sentry_steer_nav2_state.drive_target_rpm[i] =
            (int16_t)lroundf(applied_drive_target_rpm[i]);
        const float drive_target = applied_drive_target_rpm[i] * RPM_2_ANGLE_PER_SEC;
        DJIMotorSetRef(drive_motors[i], drive_target);
        if (fabsf(drive_target_rpm[i]) >= 0.5f)
            DJIMotorEnable(drive_motors[i]);
        else
            DJIMotorStop(drive_motors[i]);
    }

    return aligned_bitmap;
}

static void RecordTelemetryRecovery(uint32_t now_ms, const char *reason)
{
    ++telemetry_recovery_count;
    if (telemetry_recovery_count != 1u &&
        (now_ms - last_telemetry_recovery_log_ms) <
            CHASSIS_STEER_NAV2_TELEMETRY_RECOVERY_LOG_PERIOD_MS)
        return;

    last_telemetry_recovery_log_ms = now_ms;
    LOGWARNING("[steer-nav2] recovered %s USB telemetry transfer count=%lu",
               reason,
               (unsigned long)telemetry_recovery_count);
}

static int16_t RadToMrad(float rad)
{
    return (int16_t)(isfinite(rad) ? lroundf(ClampFloat(rad * 1000.0f, -32767.0f, 32767.0f)) : 0);
}

static void EncodeHealthFrame(uint8_t *f)
{
    static FDCAN_HandleTypeDef *const buses[3] = {&hfdcan1, &hfdcan2, &hfdcan3};
    SentryPitchStatus_s pitch;
    memset(f, 0, NAV2_TELEMETRY_FRAME_SIZE);
    SentryPitchGetStatus(&pitch);
    f[0] = NAV2_PROTOCOL_MAGIC_0;
    f[1] = NAV2_PROTOCOL_MAGIC_1;
    f[2] = NAV2_PROTOCOL_VERSION;
    f[3] = HEALTH_TELEMETRY_TYPE;
    WriteU16Le(&f[4], telemetry_sequence);
    f[6] = (uint8_t)((sentry_steer_nav2_state.steer_online_bitmap & 0x0fu) |
                     ((sentry_steer_nav2_state.drive_online_bitmap & 0x0fu) << 4));
    f[7] = chassis_state;
    f[8] = SentryFeedOnlineBitmap();
    f[9] = (uint8_t)((pitch.state & 0x0fu) | ((pitch.fault & 0x0fu) << 4));
    f[10] = (uint8_t)((pitch.at_upper_limit ? 0x01u : 0u) | (pitch.at_lower_limit ? 0x02u : 0u) |
                      (SentryPitchOnline() ? 0x04u : 0u));
    WriteU16Le(&f[11], (uint16_t)RadToMrad(pitch.position_rad));
    WriteU16Le(&f[13], (uint16_t)RadToMrad(pitch.target_rad));
    WriteU16Le(&f[15], (uint16_t)RadToMrad(pitch.soft_upper_rad));
    WriteU16Le(&f[17], (uint16_t)RadToMrad(pitch.soft_lower_rad));
    for (uint8_t i = 0u; i < 3u; ++i)
    {
        const uint32_t ecr = buses[i]->Instance->ECR;
        const uint32_t psr = buses[i]->Instance->PSR;
        f[19u + i] = (uint8_t)(ecr & 0xffu);
        if (psr & FDCAN_PSR_BO)
            f[22] |= (uint8_t)(1u << i);
        if (psr & FDCAN_PSR_EP)
            f[22] |= (uint8_t)(1u << (3u + i));
    }
    uint8_t feed_flags = 0u;
    uint16_t feed_steps = 0u;
    uint8_t roller_rpm_25 = 0u;
    SentryFeedGetRuntimeStatus(&feed_flags, &feed_steps, &roller_rpm_25);
    f[23] = feed_flags;
    WriteU16Le(&f[24], feed_steps);
    f[26] = roller_rpm_25;
    WriteU16Le(&f[27], ProtocolCrc16(f, NAV2_TELEMETRY_FRAME_SIZE - 2u));
}

static void SendTelemetry(uint32_t now_ms, uint8_t command_fresh)
{
    static uint8_t frame[3u * NAV2_TELEMETRY_FRAME_SIZE + REFEREE_TELEMETRY_SIZE +
                         SENTRY_VISION_TELEMETRY_SIZE + SENTRY_VISION_STATUS_SIZE];
    _Static_assert(sizeof(frame) == 171 && sizeof(frame) <= 2048, "USB telemetry batch size");
    uint8_t status = NAV2_STATUS_HEAD_YAW_FEEDBACK_SUPPORTED;
    uint8_t transmit_result;

    if ((now_ms - last_telemetry_ms) < CHASSIS_STEER_NAV2_TELEMETRY_PERIOD_MS)
        return;
    last_telemetry_ms = now_ms;

    if (telemetry_tx_pending)
    {
        if ((now_ms - telemetry_tx_started_ms) <
            CHASSIS_STEER_NAV2_TELEMETRY_TX_TIMEOUT_MS)
            return;

        const uint8_t abort_result = USBAbortTransmit();
        if (abort_result != USBD_OK)
            return; /* Storage remains owned by the asynchronous transmitter. */
        telemetry_tx_pending = 0u;
        telemetry_busy_started_ms = 0u;
        if (abort_result == USBD_OK)
            RecordTelemetryRecovery(now_ms, "stalled");
    }

    memset(frame, 0, sizeof(frame));

    if (sentry_steer_nav2_state.control_enabled)
        status |= NAV2_STATUS_CONTROL_ENABLED;
    if (command_fresh)
        status |= NAV2_STATUS_COMMAND_FRESH;
    if (HeadMotorOnline(head_yaw_motor))
        status |= NAV2_STATUS_HEAD_YAW_ONLINE;
    if (HeadYawAtRightLimit())
        status |= NAV2_STATUS_HEAD_YAW_RIGHT_LIMIT;
    if (DMMotorIsOnline(lower_yaw_motor))
        status |= NAV2_STATUS_LOWER_YAW_ONLINE;
    if (DMMotorIsEnabled(lower_yaw_motor))
        status |= NAV2_STATUS_LOWER_YAW_ENABLED;
    const int32_t head_age_ms = (int32_t)(now_ms - last_head_command_ms);
    if (manual_head_seen && snap_lower_spin_request && snap_head_enable &&
        head_age_ms >= -10 && head_age_ms <= (int32_t)SENTRY_HEAD_COMMAND_TIMEOUT_MS)
        status |= NAV2_STATUS_LOWER_SPIN_REQUEST;

    frame[0] = NAV2_PROTOCOL_MAGIC_0;
    frame[1] = NAV2_PROTOCOL_MAGIC_1;
    frame[2] = NAV2_PROTOCOL_VERSION;
    frame[3] = NAV2_TELEMETRY_TYPE;
    WriteU16Le(&frame[4], telemetry_sequence);
    WriteU32Le(&frame[6], now_ms);
    for (uint8_t i = 0u; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
        WriteU16Le(&frame[10u + 2u * i], steer_motors[i]->measure.ecd);
    for (uint8_t i = 0u; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
        WriteU16Le(&frame[18u + 2u * i], (uint16_t)MotorRpm(drive_motors[i]));
    frame[26] = status;
    WriteU16Le(&frame[27], ProtocolCrc16(frame, NAV2_TELEMETRY_FRAME_SIZE - 2u));

    uint8_t *head_frame = &frame[NAV2_TELEMETRY_FRAME_SIZE];
    head_frame[0] = NAV2_PROTOCOL_MAGIC_0;
    head_frame[1] = NAV2_PROTOCOL_MAGIC_1;
    head_frame[2] = NAV2_PROTOCOL_VERSION;
    head_frame[3] = HEAD_TELEMETRY_TYPE;
    WriteU16Le(&head_frame[4], telemetry_sequence);
    WriteU32Le(&head_frame[6], now_ms);
    taskENTER_CRITICAL();
    if (head_yaw_motor != NULL)
    {
        WriteU16Le(&head_frame[10], head_yaw_motor->measure.ecd);
        /* STM32H723 and the wire format both use little-endian IEEE754 floats. */
        memcpy(&head_frame[12], &head_yaw_motor->measure.total_angle, sizeof(float));
        memcpy(&head_frame[16], &head_yaw_target_deg, sizeof(float));
        memcpy(&head_frame[20], &head_yaw_motor->measure.speed_aps, sizeof(float));
        const float output = head_yaw_active ? head_yaw_motor->motor_controller.pre_current_ref : 0.0f;
        WriteU16Le(&head_frame[24], (uint16_t)(int16_t)
                   (isfinite(output) ? ClampFloat(output, -32767.0f, 32767.0f) : 0.0f));
    }
    head_frame[26] = (HeadMotorOnline(head_yaw_motor) ? 0x01u : 0u) |
                    (HeadYawAtLeftLimit() ? 0x02u : 0u) |
                    (HeadYawAtRightLimit() ? 0x04u : 0u) |
                    (head_yaw_active ? 0x08u : 0u) |
                    0x10u | /* Chassis readiness reporting is supported. */
                    (sentry_steer_nav2_state.steer_online_bitmap == STEER_ALL_ONLINE_BITMAP ? 0x20u : 0u) |
                    (sentry_steer_nav2_state.drive_online_bitmap == STEER_ALL_ONLINE_BITMAP ? 0x40u : 0u) |
                    (sentry_steer_nav2_state.control_enabled ? 0x80u : 0u);
    taskEXIT_CRITICAL();
    WriteU16Le(&head_frame[27], ProtocolCrc16(head_frame, NAV2_TELEMETRY_FRAME_SIZE - 2u));

    EncodeHealthFrame(&frame[2u * NAV2_TELEMETRY_FRAME_SIZE]);

    uint8_t *ref_frame = frame + 3u * NAV2_TELEMETRY_FRAME_SIZE;
    telemetry.power_limit_active = power_limited;
    SentryEncodeRefereeFrame(ref_frame, telemetry_sequence, &telemetry);
    SentryVisionEncodeTelemetry(&vision_state, &vision_feedback, ref_frame + REFEREE_TELEMETRY_SIZE);
    SentryVisionEncodeStatus(&vision_state, &vision_feedback,
                             ref_frame + REFEREE_TELEMETRY_SIZE + SENTRY_VISION_TELEMETRY_SIZE);

    /* Set the flag before submission so an immediate completion interrupt
       cannot race with the task and leave a false pending state behind. */
    telemetry_tx_pending = 1u;
    transmit_result = USBTransmit(frame, sizeof(frame));
    if (transmit_result == USBD_OK)
    {
        telemetry_tx_started_ms = now_ms;
        telemetry_busy_started_ms = 0u;
        ++telemetry_sequence;
        return;
    }

    telemetry_tx_pending = 0u;
    if (transmit_result != USBD_BUSY)
    {
        telemetry_busy_started_ms = 0u;
        return;
    }

    if (telemetry_busy_started_ms == 0u)
    {
        telemetry_busy_started_ms = now_ms;
        return;
    }

    if ((now_ms - telemetry_busy_started_ms) >=
        CHASSIS_STEER_NAV2_TELEMETRY_TX_TIMEOUT_MS)
    {
        const uint8_t abort_result = USBAbortTransmit();
        telemetry_busy_started_ms = 0u;
        if (abort_result == USBD_OK)
            RecordTelemetryRecovery(now_ms, "busy");
    }
}

static void LogNav2State(uint32_t now_ms, uint8_t command_fresh)
{
    if ((now_ms - last_log_ms) < CHASSIS_STEER_NAV2_LOG_PERIOD_MS)
        return;
    last_log_ms = now_ms;

    LOGINFO("[steer-nav2] cmd=%d/%d/%d fresh=%u enabled=%u aligned=0x%x "
            "drive_scale=%u/1000 flip=0x%x",
            sentry_steer_nav2_state.command_vx_mm_s,
            sentry_steer_nav2_state.command_vy_mm_s,
            sentry_steer_nav2_state.command_wz_mrad_s,
            command_fresh,
            sentry_steer_nav2_state.control_enabled,
            sentry_steer_nav2_state.aligned_bitmap,
            drive_common_scale_permille,
            drive_flip_bitmap);
    LOGINFO("[steer-nav2] steer_error LF/RF/LR/RR=%d/%d/%d/%d",
            sentry_steer_nav2_state.error_ecd[STEER_NAV2_LF],
            sentry_steer_nav2_state.error_ecd[STEER_NAV2_RF],
            sentry_steer_nav2_state.error_ecd[STEER_NAV2_LR],
            sentry_steer_nav2_state.error_ecd[STEER_NAV2_RR]);
    LOGINFO("[steer-nav2] drive_rpm target=%d/%d/%d/%d actual=%d/%d/%d/%d",
            sentry_steer_nav2_state.drive_target_rpm[STEER_NAV2_LF],
            sentry_steer_nav2_state.drive_target_rpm[STEER_NAV2_RF],
            sentry_steer_nav2_state.drive_target_rpm[STEER_NAV2_LR],
            sentry_steer_nav2_state.drive_target_rpm[STEER_NAV2_RR],
            LogicalDriveMotorRpm(STEER_NAV2_LF),
            LogicalDriveMotorRpm(STEER_NAV2_RF),
            LogicalDriveMotorRpm(STEER_NAV2_LR),
            LogicalDriveMotorRpm(STEER_NAV2_RR));

    CAN_Debug_Info_s can1_debug;
    CAN_Debug_Info_s can2_debug;
    CANGetDebugInfo(&hfdcan1, &can1_debug);
    CANGetDebugInfo(&hfdcan2, &can2_debug);
    LOGINFO("[steer-nav2] fdcan1 PSR=0x%08lx ECR=0x%08lx fdcan2 PSR=0x%08lx ECR=0x%08lx online=0x%x/0x%x",
            (unsigned long)can1_debug.msr,
            (unsigned long)can1_debug.esr,
            (unsigned long)can2_debug.msr,
            (unsigned long)can2_debug.esr,
            sentry_steer_nav2_state.steer_online_bitmap,
            sentry_steer_nav2_state.drive_online_bitmap);
}

void SentrySteerNav2Init(void)
{
    Motor_Init_Config_s head_config = {
        .can_init_config.can_handle = &SENTRY_HEAD_YAW_CAN_BUS,
        .can_init_config.tx_id = SENTRY_HEAD_YAW_MOTOR_ID,
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = SENTRY_HEAD_YAW_ANGLE_PID_KP,
                .DeadBand = SENTRY_HEAD_YAW_ANGLE_DEADBAND_DEG,
                .MaxOut = SENTRY_HEAD_YAW_ANGLE_PID_MAX_OUT,
            },
            .speed_PID = {
                .Kp = SENTRY_HEAD_YAW_SPEED_PID_KP,
                .Ki = SENTRY_HEAD_YAW_SPEED_PID_KI,
                .IntegralLimit = SENTRY_HEAD_YAW_SPEED_PID_INT_LIMIT,
                .Output_LPF_RC = SENTRY_HEAD_YAW_SPEED_PID_OUTPUT_LPF_RC,
                .MaxOut = SENTRY_HEAD_YAW_SPEED_PID_MAX_OUT,
                .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
            },
            .speed_feedforward_ptr = &head_yaw_speed_feedforward_deg_s,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = GIMBAL_YAW_MOTOR_REVERSE,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            .feedforward_flag = SPEED_FEEDFORWARD,
        },
        .motor_type = GM6020,
    };
    Motor_Init_Config_s steer_config = {
        .can_init_config.can_handle = NULL,
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = CHASSIS_STEER_NAV2_ANGLE_PID_KP,
                .Ki = CHASSIS_STEER_NAV2_ANGLE_PID_KI,
                .Kd = CHASSIS_STEER_NAV2_ANGLE_PID_KD,
                .DeadBand = CHASSIS_STEER_NAV2_ANGLE_PID_DEADBAND,
                .Improve = PID_IMPROVE_NONE,
                .MaxOut = CHASSIS_STEER_NAV2_MAX_STEER_SPEED_APS,
            },
            .speed_PID = {
                .Kp = CHASSIS_STEER_NAV2_SPEED_PID_KP,
                .Ki = CHASSIS_STEER_NAV2_SPEED_PID_KI,
                .Kd = CHASSIS_STEER_NAV2_SPEED_PID_KD,
                .IntegralLimit = CHASSIS_STEER_NAV2_SPEED_PID_INT_LIMIT,
                .DeadBand = CHASSIS_STEER_NAV2_SPEED_PID_DEADBAND,
                .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
                .Output_LPF_RC = CHASSIS_STEER_NAV2_SPEED_PID_OUTPUT_LPF_RC,
                .MaxOut = CHASSIS_STEER_NAV2_MAX_STEER_CURRENT,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
        },
        .motor_type = GM6020,
    };
    Motor_Init_Config_s drive_config = {
        .can_init_config.can_handle = NULL,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = CHASSIS_STEER_NAV2_DRIVE_SPEED_PID_KP,
                .Ki = CHASSIS_STEER_NAV2_DRIVE_SPEED_PID_KI,
                .Kd = CHASSIS_STEER_NAV2_DRIVE_SPEED_PID_KD,
                .IntegralLimit = CHASSIS_STEER_NAV2_DRIVE_SPEED_PID_INT_LIMIT,
                .DeadBand = CHASSIS_STEER_NAV2_DRIVE_SPEED_PID_DEADBAND,
                .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral,
                .MaxOut = CHASSIS_STEER_NAV2_DRIVE_SPEED_PID_MAX_OUT,
            },
            .current_PID = {
                .Kp = CHASSIS_CURRENT_PID_KP,
                .Ki = CHASSIS_CURRENT_PID_KI,
                .Kd = CHASSIS_CURRENT_PID_KD,
                .IntegralLimit = CHASSIS_CURRENT_PID_INT_LIMIT,
                .MaxOut = CHASSIS_CURRENT_PID_MAX_OUT,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
        },
        .motor_type = M3508,
    };
    USB_Init_Config_s usb_config = {
        .tx_cbk = Nav2UsbTxCallback,
        .rx_cbk = Nav2UsbRxCallback,
    };

    _Static_assert(sizeof(SentrySteerNav2Telemetry_s) <= 255u,
                   "Swerve dashboard topic exceeds message-center limit");
#if SENTRY_STEER_NAV2_INS_ENABLED
    yaw_sub = SubRegister("swerve_ins_yaw_deg", sizeof(float));
#endif
#if SENTRY_STEER_NAV2_REFEREE_ENABLED
    referee = RefereeInit(&huart6);
    if (!referee)
        LOGERROR("[steer-nav2] referee unavailable");
#endif
    dashboard_pub = PubRegister("sentry_steer_feed", sizeof(SentrySteerNav2Telemetry_s));

    for (uint8_t i = 0u; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
    {
        steer_config.can_init_config.can_handle = CHASSIS_MOTOR_CAN_HANDLE(steer_motor_ids[i]);
        steer_config.can_init_config.tx_id = steer_motor_ids[i];
        steer_motors[i] = DJIMotorInit(&steer_config);
        DJIMotorStop(steer_motors[i]);
        sentry_steer_nav2_state.target_ecd[i] = steer_zero_ecd[i];

        drive_config.can_init_config.can_handle = CHASSIS_MOTOR_CAN_HANDLE(drive_motor_ids[i]);
        drive_config.can_init_config.tx_id = drive_motor_ids[i];
        drive_config.controller_setting_init_config.motor_reverse_flag = drive_motor_directions[i];
        drive_motors[i] = DJIMotorInit(&drive_config);
        DJIMotorSetRef(drive_motors[i], 0.0f);
        DJIMotorStop(drive_motors[i]);
    }

    head_yaw_motor = DJIMotorInit(&head_config);
    if (head_yaw_motor == NULL)
        LOGERROR("[steer-nav2] head yaw registration failed");
    else
    {
        DJIMotorStop(head_yaw_motor);
        LOGINFO("[steer-nav2] head yaw registered id=%u",
                (unsigned int)SENTRY_HEAD_YAW_MOTOR_ID);
    }
    DJIMotorRegisterPreCurrentHook(LimitMotorOutputs);
    LOGINFO("[steer-nav2] head yaw edges R=%u L=%u guards=%u/%u sign=%d",
            (unsigned int)SENTRY_HEAD_YAW_RIGHT_LIMIT_ECD,
            (unsigned int)SENTRY_HEAD_YAW_LEFT_LIMIT_ECD,
            (unsigned int)SENTRY_HEAD_YAW_RIGHT_GUARD_ECD,
            (unsigned int)SENTRY_HEAD_YAW_LEFT_GUARD_ECD,
            (int)SENTRY_HEAD_YAW_COMMAND_SIGN);

    if (SENTRY_LOWER_YAW_DM_ENABLED)
    {
        /* GM6020 feedback CAN ID is 0x204 plus its configured motor ID. */
        const uint32_t head_feedback_id = 0x204u + SENTRY_HEAD_YAW_MOTOR_ID;
        lower_yaw_can_conflict = LowerYawSpeedIdConflicts(&SENTRY_LOWER_YAW_CAN_BUS,
                                                         SENTRY_LOWER_YAW_MOTOR_ID,
                                                         &SENTRY_HEAD_YAW_CAN_BUS,
                                                         head_feedback_id);
        if (lower_yaw_can_conflict)
            LOGERROR("[steer-nav2] lower yaw speed blocked: CAN ID 0x%03lx also carries head yaw feedback",
                     (unsigned long)head_feedback_id);

        Motor_Init_Config_s lower_config = {
            .can_init_config = {
                .can_handle = &SENTRY_LOWER_YAW_CAN_BUS,
                .tx_id = SENTRY_LOWER_YAW_MOTOR_ID,
                .rx_id = SENTRY_LOWER_YAW_MASTER_ID,
            },
            .controller_setting_init_config = {
                .angle_feedback_source = MOTOR_FEED,
                .speed_feedback_source = MOTOR_FEED,
                .outer_loop_type = OPEN_LOOP,
                .close_loop_type = OPEN_LOOP,
                .motor_reverse_flag = SENTRY_LOWER_YAW_MOTOR_REVERSE,
                .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            },
            .motor_type = MOTOR_TYPE_NONE,
            .dm_auto_zero_on_boot = 0u,
        };
        lower_yaw_motor = DMMotorInit(&lower_config);
        if (lower_yaw_motor == NULL)
            LOGERROR("[steer-nav2] lower DaMiao yaw registration failed id=%u",
                     (unsigned int)SENTRY_LOWER_YAW_MOTOR_ID);
        else
        {
            DMMotorSetControlMode(lower_yaw_motor, DM_MOTOR_CONTROL_SPEED);
            DMMotorSetRef(lower_yaw_motor, 0.0f);
            DMMotorStop(lower_yaw_motor);
            LOGINFO("[steer-nav2] lower DaMiao yaw registered id=%u",
                    (unsigned int)SENTRY_LOWER_YAW_MOTOR_ID);
        }
    }

#if SENTRY_DM_BUS_PROBE
    /* Probe the buses that do not already have the lower-yaw feedback ID registered. */
    {
        FDCAN_HandleTypeDef *const probe_buses[] = {&hfdcan1, &hfdcan2, &hfdcan3};
        Motor_Init_Config_s probe_config = {
            .can_init_config = {
                .tx_id = SENTRY_LOWER_YAW_MOTOR_ID,
                .rx_id = SENTRY_LOWER_YAW_MASTER_ID,
            },
            .controller_setting_init_config = {
                .angle_feedback_source = MOTOR_FEED,
                .speed_feedback_source = MOTOR_FEED,
                .outer_loop_type = OPEN_LOOP,
                .close_loop_type = OPEN_LOOP,
                .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            },
            .motor_type = MOTOR_TYPE_NONE,
            .dm_auto_zero_on_boot = 0u,
        };
        for (size_t i = 0; i < sizeof(probe_buses) / sizeof(probe_buses[0]); ++i)
        {
            if (lower_yaw_motor != NULL && probe_buses[i] == &SENTRY_LOWER_YAW_CAN_BUS)
                continue;

            probe_config.can_init_config.can_handle = probe_buses[i];
            DMMotorInstance *probe = DMMotorInit(&probe_config);
            if (probe != NULL)
            {
                DMMotorSetControlMode(probe, DM_MOTOR_CONTROL_SPEED);
                DMMotorEnable(probe);
                DMMotorSetRef(probe, 0.0f);
            }
        }
    }
#endif
#if SENTRY_HEAD_PITCH_ENABLED
    head_config.controller_setting_init_config.feedforward_flag = FEEDFORWARD_NONE;
    head_config.controller_param_init_config.speed_feedforward_ptr = NULL;
    head_config.can_init_config.can_handle = &SENTRY_HEAD_PITCH_CAN_BUS;
    head_config.can_init_config.tx_id = SENTRY_HEAD_PITCH_MOTOR_ID;
    head_config.controller_param_init_config.angle_PID.Kp = GIMBAL_PITCH_ANGLE_PID_KP;
    head_config.controller_param_init_config.speed_PID.Kp = GIMBAL_PITCH_SPEED_PID_KP;
    head_config.controller_param_init_config.speed_PID.Ki = GIMBAL_PITCH_SPEED_PID_KI;
    head_config.controller_setting_init_config.motor_reverse_flag = GIMBAL_PITCH_MOTOR_REVERSE;
    head_pitch_motor = DJIMotorInit(&head_config);
    if (head_pitch_motor == NULL)
        LOGERROR("[steer-nav2] head pitch registration failed");
    else
        DJIMotorStop(head_pitch_motor);
#endif

    SentryFeedInit(Nav2DjiRxIdTaken);
    SentryPitchInit(Nav2AnyDjiRxIdTaken);

    usb_rx_buffer = USBInit(usb_config);
    LEDSetStatus(LED_STATUS_RED_ON);
    LOGINFO("[steer-nav2] waiting for motor feedback and USB velocity commands");
}

static void UpdateChassisSensors(uint32_t now_ms)
{
#if SENTRY_STEER_NAV2_INS_ENABLED
    static uint32_t last_yaw_ms;
    static SentryGyroWatchdog_s watchdog;
    float degrees, gyro[3];
    taskENTER_CRITICAL();
    const uint8_t updated = SubGetMessage(yaw_sub, &degrees);
    memcpy(gyro, INS_GetGyro(), sizeof(gyro));
    taskEXIT_CRITICAL();
    const bool fresh = SentryGyroFresh(&watchdog, gyro, now_ms, SENTRY_STEER_NAV2_INS_TIMEOUT_MS);
    if (updated && isfinite(degrees) && fresh)
    {
        last_yaw_ms = now_ms;
        telemetry.ins_online = 1;
        degrees = remainderf(degrees, 360.0f);
        yaw_rad = degrees * DEGREE_2_RAD;
        chassis_gyro_z_rad_s = isfinite(gyro[2]) ? gyro[2] : 0.0f;
        telemetry.mcu_yaw_cdeg = (int16_t)lroundf(degrees * 100.0f);
    }
    else if (!fresh || updated || now_ms - last_yaw_ms > SENTRY_STEER_NAV2_INS_TIMEOUT_MS)
    {
        telemetry.ins_online = 0;
        telemetry.mcu_yaw_cdeg = 0;
        yaw_rad = 0;
        chassis_gyro_z_rad_s = 0.0f;
    }
#endif
    float limit = SENTRY_STEER_NAV2_OFFLINE_BUDGET_W, buffer = 40;
    bool boost = false;
#if SENTRY_STEER_NAV2_REFEREE_ENABLED
    SentryFeedReferee_s feed_ref = {0};
    if (referee)
    {
        static uint8_t last_power, last_state;
        static uint32_t power_ms, state_ms;
        static bool power_fresh, state_fresh;
        taskENTER_CRITICAL();
        const ext_game_state_t game = referee->GameState;
        const ext_game_robot_state_t state = referee->GameRobotState;
        const ext_power_heat_data_t data = referee->PowerHeatData;
        const ext_feed_data_t feed_data = referee->FeedData;
        const uint8_t online = RefereeIsOnline();
        const uint8_t power_seq = referee->power_counter, state_seq = referee->state_counter;
        const uint8_t shot_seq = referee->feed_shot_counter;
        telemetry.hurt_counter = referee->hurt_counter;
        telemetry.hurt_event = referee->RobotHurt.armor_id | (referee->RobotHurt.hurt_type << 4);
        taskEXIT_CRITICAL();
        if (last_power != power_seq)
        {
            last_power = power_seq;
            power_ms = now_ms;
            power_fresh = true;
        }
        if (last_state != state_seq)
        {
            last_state = state_seq;
            state_ms = now_ms;
            state_fresh = true;
        }
        power_fresh &= online && now_ms - power_ms <= SENTRY_STEER_NAV2_POWER_TIMEOUT_MS;
        state_fresh &= online && now_ms - state_ms <= SENTRY_STEER_NAV2_POWER_TIMEOUT_MS;
        telemetry.referee_online = online && state_fresh && power_fresh;
        telemetry.robot_id = state.robot_id;
        telemetry.game_progress = game.game_progress;
        telemetry.stage_remain_time_s = game.stage_remain_time;
        telemetry.current_hp = state.current_HP;
        telemetry.max_hp = state.maximum_HP;
        telemetry.chassis_power_limit_w = state.chassis_power_limit;
        telemetry.chassis_power_dw = isfinite(data.chassis_power) ?
            (uint16_t)lroundf(ClampFloat(data.chassis_power * 10, 0, 65535)) : 0;
        telemetry.buffer_energy_j = data.buffer_energy > 255 ? 255 : (uint8_t)data.buffer_energy;
        telemetry.barrel_heat = data.feed_17mm_1_barrel_heat > data.feed_17mm_2_barrel_heat ?
            data.feed_17mm_1_barrel_heat : data.feed_17mm_2_barrel_heat;
        telemetry.barrel_heat_limit = state.feed_barrel_heat_limit;
        feed_ref.referee_online = telemetry.referee_online;
        feed_ref.state_online = (online && state_fresh) ? 1u : 0u;
        feed_ref.match_active = (game.game_progress == 4u) ? 1u : 0u;
        feed_ref.pmm_feed_power_on = state.power_management_feed_output ? 1u : 0u;
        feed_ref.power_counter = power_seq;
        feed_ref.shot_counter = shot_seq;
        feed_ref.barrel_heat = telemetry.barrel_heat;
        feed_ref.barrel_heat_limit = state.feed_barrel_heat_limit;
        feed_ref.cooling_value = state.feed_barrel_cooling_value;
        feed_ref.bullet_speed = feed_data.piece_speed;
        if (shot_seq != vision_last_shot_seq)
        {
            const uint8_t delta_shots = (uint8_t)(shot_seq - vision_last_shot_seq);
            vision_last_shot_seq = shot_seq;
            vision_referee_shot_count = (uint16_t)(vision_referee_shot_count + delta_shots);
            if (isfinite(feed_data.piece_speed) && feed_data.piece_speed >= 14.0f &&
                feed_data.piece_speed <= 30.0f)
            {
                vision_referee_piece_speed = feed_data.piece_speed;
                vision_referee_speed_ms = now_ms;
            }
        }
        boost = SentryBoostAllowed(command_flags, telemetry.referee_online);
        if (telemetry.referee_online)
        {
            limit = state.chassis_power_limit;
            buffer = data.buffer_energy;
        }
    }
    SentryFeedSetReferee(now_ms, &feed_ref);
#endif
    taskENTER_CRITICAL();
    power_settings.limit_w = limit;
    power_settings.buffer_j = buffer;
    power_settings.boost = boost;
    taskEXIT_CRITICAL();
}

void SentrySteerNav2Task(void)
{
    /* Deadlines must use the RTOS clock: debug attachment and DWT rollover
       bookkeeping can disturb the cycle-counter timeline. */
    const uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    CANPollRecoverAll();
    const uint8_t steer_online = MotorOnlineBitmap(steer_motors);
    const uint8_t drive_online = MotorOnlineBitmap(drive_motors);
    uint8_t command_fresh;
    float vx_mm_s;
    float vy_mm_s;
    float wz_mrad_s;

    taskENTER_CRITICAL();
    if (handled_rx_sequence != rx_sequence)
    {
        handled_rx_sequence = rx_sequence;
        last_command_ms = now_ms;
        command_seen = 1u;
    }

    command_fresh = command_seen &&
                    (now_ms - last_command_ms) <= CHASSIS_STEER_NAV2_COMMAND_TIMEOUT_MS;
    const uint8_t previous_flags = command_flags;
    command_flags = command_fresh ? rx_flags : 0;
    vx_mm_s = rx_vx_mm_s;
    vy_mm_s = rx_vy_mm_s;
    wz_mrad_s = rx_wz_mrad_s;
    taskEXIT_CRITICAL();

    /* Refresh INS and referee power/heat/piece_speed BEFORE head vision & feed consume them. */
    UpdateChassisSensors(now_ms);
    UpdateManualHead(now_ms);

    taskENTER_CRITICAL();
    if (handled_feed_sequence != rx_feed_sequence || rx_feed_disable_seen != 0u)
    {
        handled_feed_sequence = rx_feed_sequence;
        const uint8_t ff = rx_feed_flags;
        const uint8_t feed_en = (ff & FEED_FLAG_ENABLE) != 0u ? 1u : 0u;
        const uint8_t feed_mode = (uint8_t)((ff >> 1) & 0x03u);
        const uint8_t rollers_on = (ff & FEED_FLAG_ROLLERS_ON) != 0u ? 1u : 0u;
        const uint8_t clear_fault = (ff & FEED_FLAG_CLEAR_FAULT) != 0u ? 1u : 0u;
        const uint8_t disable_seen = rx_feed_disable_seen;
        rx_feed_disable_seen = 0u;
        const uint32_t feed_rx_ms = rx_feed_ms;
        const uint8_t feed_step = rx_feed_step_request;
        const float feed_irpm = (float)rx_feed_indexer_rpm_x10 * 0.1f;
        const float feed_rrpm = (float)rx_feed_roller_rpm;
        taskEXIT_CRITICAL();
        SentryFeedSetUsbCommandEx(feed_rx_ms, feed_en, feed_mode, feed_step, rollers_on,
                                  clear_fault, disable_seen, feed_irpm, feed_rrpm);
    }
    else
    {
        taskEXIT_CRITICAL();
    }
    SentryFeedTask(now_ms);
    const bool enabled = (command_flags & NAV2_COMMAND_ENABLE_FLAG) != 0;
    /* Never reinterpret an INS-frame velocity as a body command. */
    if ((command_flags & NAV2_COMMAND_WORLD_FRAME_FLAG) && !telemetry.ins_online)
        vx_mm_s = vy_mm_s = wz_mrad_s = 0;
    if ((previous_flags ^ command_flags) & NAV2_COMMAND_WORLD_FRAME_FLAG)
    {
        const float angle = yaw_rad + slewed_wz_mrad_s * 0.001f * SENTRY_STEER_NAV2_PHASE_LEAD_S;
        const SentrySwerveTwist_s ramp = SentrySwerveRotate(
            (SentrySwerveTwist_s){slewed_vx_mm_s, slewed_vy_mm_s, 0},
            (command_flags & NAV2_COMMAND_WORLD_FRAME_FLAG) ? angle : -angle);
        slewed_vx_mm_s = ramp.vx_mm_s;
        slewed_vy_mm_s = ramp.vy_mm_s;
    }
    const float speed = sqrtf(vx_mm_s * vx_mm_s + vy_mm_s * vy_mm_s);
    if (speed > CHASSIS_STEER_NAV2_MAX_TRANSLATION_MM_S)
    {
        vx_mm_s *= CHASSIS_STEER_NAV2_MAX_TRANSLATION_MM_S / speed;
        vy_mm_s *= CHASSIS_STEER_NAV2_MAX_TRANSLATION_MM_S / speed;
    }
    wz_mrad_s = ClampFloat(wz_mrad_s, -CHASSIS_STEER_NAV2_MAX_ANGULAR_MRAD_S,
                          CHASSIS_STEER_NAV2_MAX_ANGULAR_MRAD_S);

    sentry_steer_nav2_state.steer_online_bitmap = steer_online;
    sentry_steer_nav2_state.drive_online_bitmap = drive_online;

    if (steer_online != STEER_ALL_ONLINE_BITMAP ||
        drive_online != STEER_ALL_ONLINE_BITMAP)
    {
        DisableAllMotors();
        online_timer_started = 0u;
        sentry_steer_nav2_state.aligned_bitmap = 0u;
        chassis_state = NAV2_CHASSIS_MOTOR_OFFLINE;
        LEDSetStatus(LED_STATUS_RED_ON);
        SendTelemetry(now_ms, command_fresh);
        LogNav2State(now_ms, command_fresh);
        PublishDashboardTelemetry(command_fresh);
        return;
    }

    if (!online_timer_started)
    {
        online_stable_start_ms = now_ms;
        online_timer_started = 1u;
    }

    if ((now_ms - online_stable_start_ms) < CHASSIS_STEER_KEYBOARD_ONLINE_STABLE_MS)
    {
        chassis_state = NAV2_CHASSIS_STABILIZING;
        DisableAllMotors();
        sentry_steer_nav2_state.aligned_bitmap = 0u;
        LEDSetStatus(LED_STATUS_BLUE_ON);
        SendTelemetry(now_ms, command_fresh);
        LogNav2State(now_ms, command_fresh);
        PublishDashboardTelemetry(command_fresh);
        return;
    }

    if (!enabled || drive_brake.disable_pending || !IsMotionCommand(vx_mm_s, vy_mm_s, wz_mrad_s))
    {
        chassis_state = !enabled || drive_brake.disable_pending ?
            NAV2_CHASSIS_NO_COMMAND : NAV2_CHASSIS_HOLDING;
        HoldZeroMotion(now_ms, enabled);
        LEDSetStatus(LED_STATUS_BLUE_ON);
        SendTelemetry(now_ms, command_fresh);
        LogNav2State(now_ms, command_fresh);
        PublishDashboardTelemetry(command_fresh);
        return;
    }

    chassis_state = NAV2_CHASSIS_MOVING;
    PrepareClosedLoop();
    drive_brake = (SentryDriveBrake_s){0};
    SlewMotionCommand(now_ms, vx_mm_s, vy_mm_s, wz_mrad_s);
    sentry_steer_nav2_state.command_vx_mm_s = (int16_t)lroundf(slewed_vx_mm_s);
    sentry_steer_nav2_state.command_vy_mm_s = (int16_t)lroundf(slewed_vy_mm_s);
    sentry_steer_nav2_state.command_wz_mrad_s = (int16_t)lroundf(slewed_wz_mrad_s);
    if (!CalculateSwerveTargets(slewed_vx_mm_s, slewed_vy_mm_s, slewed_wz_mrad_s))
    {
        DisableAllMotors();
        LOGERROR("[steer-nav2] invalid swerve targets");
        return;
    }
    sentry_steer_nav2_state.aligned_bitmap = ApplySwerveTargets();
    sentry_steer_nav2_state.control_enabled = 1u;
    control_mode = STEER_NAV2_CONTROL_MOTION;
    LEDSetStatus(sentry_steer_nav2_state.aligned_bitmap == STEER_ALL_ONLINE_BITMAP
                     ? LED_STATUS_GREEN_ON
                     : LED_STATUS_YELLOW_ON);
    SendTelemetry(now_ms, command_fresh);
    LogNav2State(now_ms, command_fresh);
    PublishDashboardTelemetry(command_fresh);
}

#else

volatile SentrySteerNav2State_s sentry_steer_nav2_state;

void SentrySteerNav2Init(void) {}
void SentrySteerNav2Task(void) {}

#endif
