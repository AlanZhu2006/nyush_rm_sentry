#include "sentry_feed.h"

#include "robot_def.h"

#include <stddef.h>

#if defined(ROBOT_TYPE_sentry_swerve) && SENTRY_STEER_NAV2_CONTROL

#include "FreeRTOS.h"
#include "bsp_log.h"
#include "controller.h"
#include "daemon.h"
#include "dji_motor.h"
#include "general_def.h"
#include "stm32h7xx.h"
#include "task.h"

#include <math.h>
#include <string.h>

/* ---- configuration (override in robot_sentry_swerve.h) ---------------- */
#ifndef SENTRY_FEED_ENABLED
#define SENTRY_FEED_ENABLED 0
#endif
#ifndef SENTRY_FEED_INDEXER_CAN_BUS
#define SENTRY_FEED_INDEXER_CAN_BUS hfdcan2
#endif
#ifndef SENTRY_FEED_ROLLER_CAN_BUS
#define SENTRY_FEED_ROLLER_CAN_BUS SENTRY_FEED_INDEXER_CAN_BUS
#endif
#ifndef SENTRY_FEED_INDEXER_ID
#define SENTRY_FEED_INDEXER_ID 5
#endif
#ifndef SENTRY_FEED_ROLLER_L_ID
#define SENTRY_FEED_ROLLER_L_ID 6
#endif
#ifndef SENTRY_FEED_ROLLER_R_ID
#define SENTRY_FEED_ROLLER_R_ID 7
#endif
#ifndef SENTRY_FEED_INDEXER_REVERSE
#define SENTRY_FEED_INDEXER_REVERSE FEED_INDEXER_REVERSE
#endif
#ifndef SENTRY_FEED_ROLLER_L_REVERSE
#define SENTRY_FEED_ROLLER_L_REVERSE FEED_ROLLER_L_REVERSE
#endif
#ifndef SENTRY_FEED_ROLLER_R_REVERSE
#define SENTRY_FEED_ROLLER_R_REVERSE FEED_ROLLER_R_REVERSE
#endif
/* Indexer gearbox and one-piece travel at the OUTPUT shaft (robot_sentry.h). */
#ifndef SENTRY_FEED_INDEXER_RATIO
#define SENTRY_FEED_INDEXER_RATIO REDUCTION_RATIO_INDEXER
#endif
#ifndef SENTRY_FEED_PIECE_DEG
#define SENTRY_FEED_PIECE_DEG ((float)ONE_PIECE_DELTA_ANGLE)
#endif
/* Command limits; requests beyond them are clamped. */
#ifndef SENTRY_FEED_INDEXER_MAX_RPM
#define SENTRY_FEED_INDEXER_MAX_RPM 60.0f /* output shaft: 1 rev/s (10 pieces/s) */
#endif
#ifndef SENTRY_FEED_ROLLER_MAX_RPM
#define SENTRY_FEED_ROLLER_MAX_RPM 4000.0f /* rotor */
#endif
/* Speed-loop gains: output in ESC raw units per rotor deg/s. */
#ifndef SENTRY_FEED_INDEXER_SPEED_KP
#define SENTRY_FEED_INDEXER_SPEED_KP 6.0f
#endif
#ifndef SENTRY_FEED_INDEXER_SPEED_KI
#define SENTRY_FEED_INDEXER_SPEED_KI 30.0f
#endif
#ifndef SENTRY_FEED_INDEXER_MAX_OUT
#define SENTRY_FEED_INDEXER_MAX_OUT 5000.0f /* C610: 5 A of 10 A */
#endif
#ifndef SENTRY_FEED_INDEXER_ANGLE_KP
#define SENTRY_FEED_INDEXER_ANGLE_KP 15.0f /* rotor deg/s per rotor deg */
#endif
#ifndef SENTRY_FEED_INDEXER_ANGLE_MAX_OUT
#define SENTRY_FEED_INDEXER_ANGLE_MAX_OUT 12000.0f /* rotor deg/s (~2000 rpm) */
#endif
#ifndef SENTRY_FEED_ROLLER_SPEED_KP
#define SENTRY_FEED_ROLLER_SPEED_KP 4.0f
#endif
#ifndef SENTRY_FEED_ROLLER_SPEED_KI
#define SENTRY_FEED_ROLLER_SPEED_KI 20.0f
#endif
#ifndef SENTRY_FEED_ROLLER_MAX_OUT
#define SENTRY_FEED_ROLLER_MAX_OUT 8000.0f /* C620: ~10 A of 20 A */
#endif

/* ---- 1 kHz DOB & blocked-impulse jam detector configuration ----------- */
/* Shadow mode by default (0): DOB computes and logs to sentry_feed_diag,
   while the uncalibrated blocked-impulse detector uses measured torque current.
   Set to 1 after fitting J_EQ and B_EQ on hardware. */
#ifndef SENTRY_FEED_DOB_ACTUATE
#define SENTRY_FEED_DOB_ACTUATE 0
#endif
#ifndef SENTRY_FEED_DOB_BANDWIDTH_RAD_S
#define SENTRY_FEED_DOB_BANDWIDTH_RAD_S 67.0f /* tau_f ~= 15 ms */
#endif
#ifndef SENTRY_FEED_DOB_J_EQ
#define SENTRY_FEED_DOB_J_EQ 0.0f /* raw / (rad/s^2), fit on board */
#endif
#ifndef SENTRY_FEED_DOB_B_EQ
#define SENTRY_FEED_DOB_B_EQ 0.0f /* raw / (rad/s), fit on board */
#endif
#ifndef SENTRY_FEED_JAM_TAU_BASE
#define SENTRY_FEED_JAM_TAU_BASE 2500.0f /* raw C610 units (2.5 A) */
#endif
#ifndef SENTRY_FEED_JAM_DECAY
#define SENTRY_FEED_JAM_DECAY 500.0f /* raw units */
#endif
#ifndef SENTRY_FEED_JAM_E_TRIG
#define SENTRY_FEED_JAM_E_TRIG 110.0f /* raw * s (~55 ms at 5 A hard stall) */
#endif
#ifndef SENTRY_FEED_REV_JAM_E_TRIG
#define SENTRY_FEED_REV_JAM_E_TRIG 60.0f /* raw * s (~30 ms compliant reverse bounce) */
#endif
#ifndef SENTRY_FEED_JAM_E_MAX
#define SENTRY_FEED_JAM_E_MAX 220.0f
#endif
#ifndef SENTRY_FEED_OMEGA_MIN_RAD_S
#define SENTRY_FEED_OMEGA_MIN_RAD_S 20.0f /* rotor rad/s (~191 rotor rpm) */
#endif
#ifndef SENTRY_FEED_LOW_SPEED_STALL_MS
#define SENTRY_FEED_LOW_SPEED_STALL_MS 300u /* STEP near-target residual stall fallback */
#endif
#ifndef SENTRY_FEED_RX_STALE_MS
#define SENTRY_FEED_RX_STALE_MS 50u /* require fresh CAN RX before judging jam or authorizing torque */
#endif
#ifndef SENTRY_FEED_BLANK_MS
#if SENTRY_FEED_DOB_ACTUATE
#define SENTRY_FEED_BLANK_MS 20u
#else
#define SENTRY_FEED_BLANK_MS 50u
#endif
#endif

/* ---- graduated speed-loop backoff & escalation ------------------------ */
#ifndef SENTRY_FEED_UNJAM_L1_TEETH
#define SENTRY_FEED_UNJAM_L1_TEETH 0.40f /* 14.4 deg output > 1..3 deg backlash */
#endif
#ifndef SENTRY_FEED_UNJAM_L1_ROTOR_RPM
#define SENTRY_FEED_UNJAM_L1_ROTOR_RPM 1500.0f
#endif
#ifndef SENTRY_FEED_UNJAM_L1_TIMEOUT_MS
#define SENTRY_FEED_UNJAM_L1_TIMEOUT_MS 120u
#endif
#ifndef SENTRY_FEED_UNJAM_L2_TEETH
#define SENTRY_FEED_UNJAM_L2_TEETH 1.25f /* 45 deg output */
#endif
#ifndef SENTRY_FEED_UNJAM_L2_ROTOR_RPM
#define SENTRY_FEED_UNJAM_L2_ROTOR_RPM 1800.0f
#endif
#ifndef SENTRY_FEED_UNJAM_L2_TIMEOUT_MS
#define SENTRY_FEED_UNJAM_L2_TIMEOUT_MS 240u
#endif
#ifndef SENTRY_FEED_UNJAM_SETTLE_MS
#define SENTRY_FEED_UNJAM_SETTLE_MS 20u
#endif
#ifndef SENTRY_FEED_MAX_UNJAM_ATTEMPTS
#define SENTRY_FEED_MAX_UNJAM_ATTEMPTS 4u /* 1x L1 + 2x L2, 4th -> L3 hard jam */
#endif
#ifndef SENTRY_FEED_CLEAN_PROGRESS_TEETH
#define SENTRY_FEED_CLEAN_PROGRESS_TEETH 1.5f /* new high-water travel to reset retries */
#endif
#ifndef SENTRY_FEED_STEP_MAX_LEAD_PIECES
#define SENTRY_FEED_STEP_MAX_LEAD_PIECES 2.0f
#endif
#ifndef SENTRY_FEED_FAULT_EXPLICIT_COOLDOWN_MS
#define SENTRY_FEED_FAULT_EXPLICIT_COOLDOWN_MS 500u
#endif

/* ---- roller-ready interlock & diagnostic shot detector ---------------- */
#ifndef SENTRY_FEED_ROLLER_MIN_READY_RPM
#define SENTRY_FEED_ROLLER_MIN_READY_RPM 500.0f
#endif
#ifndef SENTRY_FEED_ROLLER_READY_ENTER_RATIO
#define SENTRY_FEED_ROLLER_READY_ENTER_RATIO 0.80f
#endif
#ifndef SENTRY_FEED_ROLLER_READY_EXIT_RATIO
#define SENTRY_FEED_ROLLER_READY_EXIT_RATIO 0.65f
#endif
#ifndef SENTRY_FEED_ROLLER_READY_MS
#define SENTRY_FEED_ROLLER_READY_MS 60u
#endif
#ifndef SENTRY_FEED_SHOT_RPM_DROP_TH
#define SENTRY_FEED_SHOT_RPM_DROP_TH 120.0f /* both rollers must dip >= this */
#endif
#ifndef SENTRY_FEED_SHOT_CUR_PULSE_TH
#define SENTRY_FEED_SHOT_CUR_PULSE_TH 400.0f /* both rollers must pulse >= this */
#endif
#ifndef SENTRY_FEED_SHOT_REFRACTORY_MS
#define SENTRY_FEED_SHOT_REFRACTORY_MS 25u
#endif

/* ---- local delay-compensated barrel heat governor --------------------- */
#ifndef SENTRY_FEED_HEAT_PER_PIECE
#define SENTRY_FEED_HEAT_PER_PIECE 10.0f
#endif
#ifndef SENTRY_FEED_HEAT_LATENCY_MS
#define SENTRY_FEED_HEAT_LATENCY_MS 80u
#endif
#ifndef SENTRY_FEED_HEAT_ALIGN_QUIET_MS
#define SENTRY_FEED_HEAT_ALIGN_QUIET_MS 150u
#endif
#ifndef SENTRY_FEED_HEAT_HARD_MARGIN
#define SENTRY_FEED_HEAT_HARD_MARGIN 25.0f /* keep 2.5 shots reserve */
#endif
#ifndef SENTRY_FEED_HEAT_TAPER_MARGIN
#define SENTRY_FEED_HEAT_TAPER_MARGIN 60.0f
#endif

#if SENTRY_FEED_INDEXER_ID < 1 || SENTRY_FEED_INDEXER_ID > 8 || \
    SENTRY_FEED_ROLLER_L_ID < 1 || SENTRY_FEED_ROLLER_L_ID > 8 || \
    SENTRY_FEED_ROLLER_R_ID < 1 || SENTRY_FEED_ROLLER_R_ID > 8
#error "C610/C620 ESC IDs must be 1..8"
#endif

#define FEED_CACHE_ROUND(n) ((((n) + 31u) / 32u) * 32u)
#define FEED_DEG_TO_RAD 0.017453292519943295f
#define FEED_SHOT_RING_SIZE 8u

typedef union
{
    SentryFeedCommand_s v;
    uint8_t raw[FEED_CACHE_ROUND(sizeof(SentryFeedCommand_s))];
} SentryFeedCommandBlock_u;
typedef union
{
    SentryFeedStatus_s v;
    uint8_t raw[FEED_CACHE_ROUND(sizeof(SentryFeedStatus_s))];
} SentryFeedStatusBlock_u;
typedef union
{
    SentryFeedDiag_s v;
    uint8_t raw[FEED_CACHE_ROUND(sizeof(SentryFeedDiag_s))];
} SentryFeedDiagBlock_u;

volatile SentryFeedCommandBlock_u sentry_feed_cmd __attribute__((aligned(32)));
volatile SentryFeedStatusBlock_u sentry_feed_status __attribute__((aligned(32)));
volatile SentryFeedDiagBlock_u sentry_feed_diag __attribute__((aligned(32)));
#define CMD (sentry_feed_cmd.v)
#define STATUS (sentry_feed_status.v)
#define DIAG (sentry_feed_diag.v)

__attribute__((unused)) static void FetchCommand(void)
{
    SCB_InvalidateDCache_by_Addr((void *)&sentry_feed_cmd, (int32_t)sizeof(sentry_feed_cmd));
}

static void FlushStatus(void)
{
    SCB_CleanDCache_by_Addr((void *)&sentry_feed_status, (int32_t)sizeof(sentry_feed_status));
    SCB_CleanDCache_by_Addr((void *)&sentry_feed_diag, (int32_t)sizeof(sentry_feed_diag));
}

#if SENTRY_FEED_ENABLED

typedef struct
{
    uint8_t valid;
    uint8_t clear_fault;
    uint32_t rx_ms;
    SentryFeedCommand_s cmd;
} JlinkMailbox_s;

typedef struct
{
    uint8_t seen;
    uint8_t enabled;
    uint8_t clear_fault;
    uint8_t disable_latched;
    uint32_t seq;
    uint32_t rx_ms;
    SentryFeedCommand_s cmd;
} UsbMailbox_s;

typedef struct
{
    uint8_t online;
    uint16_t ecd;
    float speed_aps;
    float total_angle;
    int16_t real_current;
    uint8_t temperature;
    uint32_t rx_seq;
} MotorSample_s;

typedef struct
{
    uint8_t valid;
    uint32_t last_rx_seq;
    uint32_t last_rx_ms;
    uint32_t feedback_frames;
} MotorRxTrack_s;

/* Log event flags emitted by 1 kHz hook and logged lazily by 200 Hz task. */
enum
{
    LOG_EVT_STALE = (1u << 0),
    LOG_EVT_UNJAM_L1 = (1u << 1),
    LOG_EVT_UNJAM_L2 = (1u << 2),
    LOG_EVT_HARD_JAM = (1u << 3),
    LOG_EVT_REV_BOUNCE = (1u << 4),
    LOG_EVT_FAULT_CLEARED = (1u << 5),
};

static DJIMotorInstance *feed_motors[SENTRY_FEED_MOTOR_COUNT];

/* Cross-task mailboxes (written by 200 Hz task, read by 1 kHz motor tick). */
static JlinkMailbox_s jlink_mailbox;
static UsbMailbox_s usb_mailbox;
static SentryFeedReferee_s ref_mailbox;
static uint8_t ref_mailbox_valid;
static volatile uint8_t usb_isr_disable_flag;
static uint32_t jlink_task_last_hb;
static uint8_t jlink_task_hb_seen;

/* Published snapshots (written by 1 kHz motor tick, read by 200 Hz task & health). */
static SentryFeedStatus_s status_shadow;
static SentryFeedDiag_s diag_shadow;
static uint8_t runtime_indexer_mode;
static volatile uint8_t pending_log_events;

/* ---- 1 kHz MotorTick-owned state (never touched outside MotorTick/Init) ---- */
static uint8_t jlink_session_armed;
static uint8_t jlink_session_active;
static uint32_t jlink_last_hb;
static uint32_t jlink_last_hb_ms;
static uint32_t jlink_heartbeat_seen_total;

static uint8_t usb_blocked_until_new_seq;
static uint32_t usb_blocked_seq;
static uint8_t usb_expired_latched;
static uint32_t usb_expired_seq;
static uint8_t active_source;
static uint8_t was_active;

static uint8_t indexer_mode;
static int8_t last_speed_dir;
static uint8_t last_step_request;
static uint8_t indexer_angle_synced;
static float indexer_target_deg;
static uint32_t steps_done_count;

/* 1 kHz observer & anti-jam FSM state */
static uint8_t unjam_state;
static uint8_t unjam_level;
static uint8_t unjam_attempts;
static uint8_t stall_latched;
static uint8_t fault_ack_armed;
static uint32_t fault_latched_ms;
static uint32_t total_unjams_count;
static uint32_t unjam_phase_ms;
static float backoff_target_deg;
static float backoff_rpm;
static uint32_t backoff_timeout_ms;
static float saved_step_target_deg;
static uint8_t saved_step_valid;
static float jam_high_water_deg;
static uint8_t jam_high_water_valid;

static float dob_lpf;
static float dob_slow;
static float dob_load;
static float dob_spike;
static float jam_energy;
static float rev_jam_energy;
static uint32_t blanking_ms;
static uint32_t low_speed_stall_ms;
static uint8_t last_tick_valid;
static uint32_t last_tick_ms;

/* Roller readiness & diagnostic shot detector state */
static uint8_t rollers_ready;
static uint8_t roller_ready_timer_active;
static uint32_t roller_ready_since_ms;
static float roller_base_rpm[2];
static float roller_base_cur[2];
static uint8_t roller_base_init;
static uint32_t last_roller_shot_ms;
static uint8_t last_roller_shot_valid;
static uint32_t roller_shots_detected;

/* Referee / PMM / local heat state */
static uint8_t ref_ever_seen;
static uint8_t match_active_seen;
static uint8_t pmm_latched_off;
static uint8_t last_ref_power_counter;
static uint8_t last_ref_power_valid;
static uint8_t last_ref_shot_counter;
static uint8_t last_ref_shot_valid;
static uint32_t ref_shots_seen;
static uint16_t active_heat_limit;
static uint16_t active_cooling_rate;
static float latest_bullet_speed;
static float est_heat;
static float heat_high_water_deg;
static uint8_t heat_high_water_valid;
static uint32_t high_water_shots;
static uint32_t shot_ts_ring[FEED_SHOT_RING_SIZE];
static uint8_t shot_ts_count;
static uint8_t shot_ts_head;
static uint32_t last_local_shot_ms;
static uint8_t last_local_shot_valid;

static MotorRxTrack_s motor_rx[SENTRY_FEED_MOTOR_COUNT];

static float ClampF(float value, float lo, float hi)
{
    if (value < lo)
        return lo;
    if (value > hi)
        return hi;
    return value;
}

static uint8_t BusIndex(const FDCAN_HandleTypeDef *bus)
{
    if (bus == &hfdcan1)
        return 1u;
    if (bus == &hfdcan2)
        return 2u;
    if (bus == &hfdcan3)
        return 3u;
    return 0u;
}

static float Sign(const DJIMotorInstance *motor)
{
    return motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
}

static uint8_t MotorOnline(const DJIMotorInstance *motor)
{
    return motor != NULL && motor->motor_can_instance != NULL &&
           motor->motor_can_instance->rx_len == 8u && DaemonIsOnline(motor->daemon);
}

static void ResetPidWithLimits(PIDInstance *pid, float max_out, float integral_limit)
{
    PID_Init_Config_s config = {
        .Kp = pid->Kp,
        .Ki = pid->Ki,
        .Kd = pid->Kd,
        .MaxOut = max_out,
        .DeadBand = pid->DeadBand,
        .Improve = pid->Improve,
        .IntegralLimit = integral_limit,
        .CoefA = pid->CoefA,
        .CoefB = pid->CoefB,
        .Output_LPF_RC = pid->Output_LPF_RC,
        .Derivative_LPF_RC = pid->Derivative_LPF_RC,
    };
    PIDInit(pid, &config);
}

static void ResetMotorPidsNominal(SentryFeedMotor_e slot, DJIMotorInstance *motor)
{
    if (motor == NULL)
        return;
    const uint8_t is_indexer = (slot == SENTRY_FEED_INDEXER);
    const float speed_max = is_indexer ? SENTRY_FEED_INDEXER_MAX_OUT : SENTRY_FEED_ROLLER_MAX_OUT;
    const float speed_int = 0.6f * speed_max;
    ResetPidWithLimits(&motor->motor_controller.angle_PID, SENTRY_FEED_INDEXER_ANGLE_MAX_OUT, 0.0f);
    ResetPidWithLimits(&motor->motor_controller.speed_PID, speed_max, speed_int);
    ResetPidWithLimits(&motor->motor_controller.current_PID, speed_max, speed_int);
}

static void StopMotorSafe(SentryFeedMotor_e slot, DJIMotorInstance *motor)
{
    if (motor == NULL)
        return;
    DJIMotorStop(motor);
    DJIMotorSetRef(motor, 0.0f);
    motor->motor_controller.pre_current_ref = 0.0f;
    ResetMotorPidsNominal(slot, motor);
}

static void ResetObserverState(void)
{
    dob_lpf = 0.0f;
    dob_slow = 0.0f;
    dob_load = 0.0f;
    dob_spike = 0.0f;
    jam_energy = 0.0f;
    rev_jam_energy = 0.0f;
    low_speed_stall_ms = 0u;
    blanking_ms = 0u;
}

static void StopAllMotors(void)
{
    for (uint8_t i = 0u; i < SENTRY_FEED_MOTOR_COUNT; ++i)
        StopMotorSafe((SentryFeedMotor_e)i, feed_motors[i]);
    indexer_mode = SENTRY_FEED_INDEXER_STOP;
    last_speed_dir = 0;
    if (unjam_state != SENTRY_FEED_UNJAM_HARD_JAM)
    {
        unjam_state = SENTRY_FEED_UNJAM_NORMAL;
        unjam_level = 0u;
    }
    saved_step_valid = 0u;
    indexer_angle_synced = 0u;
    rollers_ready = 0u;
    roller_ready_timer_active = 0u;
    roller_base_init = 0u;
    ResetObserverState();
}

static DJIMotorInstance *RegisterMotor(SentryFeedMotor_e slot, FDCAN_HandleTypeDef *bus, uint8_t esc_id,
                                       Motor_Type_e type, Motor_Reverse_Flag_e reverse,
                                       SentryFeedRxIdTakenFn rx_id_taken)
{
    SentryFeedMotorStatus_s *st = &status_shadow.motor[slot];
    const uint32_t rx_id = 0x200u + esc_id;

    st->can_bus = BusIndex(bus);
    st->motor_id = esc_id;
    st->feedback_id = (uint16_t)rx_id;

    uint8_t taken = rx_id_taken != NULL && rx_id_taken(bus, rx_id);
    for (uint8_t i = 0u; i < SENTRY_FEED_MOTOR_COUNT && !taken; ++i)
    {
        const DJIMotorInstance *m = feed_motors[i];
        taken = m != NULL && m->motor_can_instance != NULL &&
                m->motor_can_instance->can_handle == bus && m->motor_can_instance->rx_id == rx_id;
    }
    if (taken)
    {
        st->registration = SENTRY_FEED_REG_ID_CONFLICT;
        LOGERROR("[feed] CAN%u feedback 0x%03lx already used; motor %u not registered",
                 (unsigned int)st->can_bus, (unsigned long)rx_id, (unsigned int)slot);
        return NULL;
    }

    const uint8_t indexer = slot == SENTRY_FEED_INDEXER;
    Motor_Init_Config_s config = {
        .can_init_config = {
            .can_handle = bus,
            .tx_id = esc_id,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = SENTRY_FEED_INDEXER_ANGLE_KP,
                .MaxOut = SENTRY_FEED_INDEXER_ANGLE_MAX_OUT,
            },
            .speed_PID = {
                .Kp = indexer ? SENTRY_FEED_INDEXER_SPEED_KP : SENTRY_FEED_ROLLER_SPEED_KP,
                .Ki = indexer ? SENTRY_FEED_INDEXER_SPEED_KI : SENTRY_FEED_ROLLER_SPEED_KI,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 0.6f * (indexer ? SENTRY_FEED_INDEXER_MAX_OUT : SENTRY_FEED_ROLLER_MAX_OUT),
                .MaxOut = indexer ? SENTRY_FEED_INDEXER_MAX_OUT : SENTRY_FEED_ROLLER_MAX_OUT,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = indexer ? (ANGLE_LOOP | SPEED_LOOP) : SPEED_LOOP,
            .motor_reverse_flag = reverse,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
        },
        .motor_type = type,
    };

    DJIMotorInstance *motor = DJIMotorInit(&config);
    if (motor == NULL || motor->motor_can_instance == NULL)
    {
        st->registration = SENTRY_FEED_REG_FAILED;
        LOGERROR("[feed] CAN%u ID%u registration failed", (unsigned int)st->can_bus, (unsigned int)esc_id);
        return NULL;
    }
    StopMotorSafe(slot, motor); /* DJIMotorInit enables the motor; keep stopped until commanded */
    st->registration = SENTRY_FEED_REG_OK;
    LOGINFO("[feed] motor %u on CAN%u ID%u (feedback 0x%03lx)", (unsigned int)slot,
            (unsigned int)st->can_bus, (unsigned int)esc_id, (unsigned long)rx_id);
    return motor;
}

static void PushShotTimestamp(uint32_t now_ms)
{
    shot_ts_ring[shot_ts_head] = now_ms;
    shot_ts_head = (uint8_t)((shot_ts_head + 1u) % FEED_SHOT_RING_SIZE);
    if (shot_ts_count < FEED_SHOT_RING_SIZE)
        shot_ts_count++;
    last_local_shot_ms = now_ms;
    last_local_shot_valid = 1u;
}

static uint8_t CountInflightShots(uint32_t now_ms)
{
    uint8_t inflight = 0u;
    for (uint8_t i = 0u; i < shot_ts_count; ++i)
    {
        if ((uint32_t)(now_ms - shot_ts_ring[i]) <= SENTRY_FEED_HEAT_LATENCY_MS)
            inflight++;
    }
    return inflight;
}

static void UpdateRefereeAndHeat(uint32_t now_ms, float dt_s, const SentryFeedReferee_s *ref,
                                 uint8_t ref_valid, uint8_t indexer_online, float logical_angle,
                                 uint8_t *heat_inhibit_out, float *heat_max_rpm_out)
{
    const float piece_rotor_deg = SENTRY_FEED_PIECE_DEG * SENTRY_FEED_INDEXER_RATIO;
    *heat_inhibit_out = 0u;
    *heat_max_rpm_out = SENTRY_FEED_INDEXER_MAX_RPM;

    const uint8_t state_ok = ref_valid && (ref->state_online || ref->referee_online);
    if (state_ok)
    {
        ref_ever_seen = 1u;
        if (ref->match_active)
            match_active_seen = 1u;
        pmm_latched_off = ref->pmm_feed_power_on ? 0u : 1u;

        if (ref->barrel_heat_limit > 0u)
            active_heat_limit = ref->barrel_heat_limit;
        active_cooling_rate = ref->cooling_value;

        if (!last_ref_shot_valid)
        {
            last_ref_shot_valid = 1u;
            last_ref_shot_counter = ref->shot_counter;
        }
        else if (ref->shot_counter != last_ref_shot_counter)
        {
            const uint8_t delta = (uint8_t)(ref->shot_counter - last_ref_shot_counter);
            last_ref_shot_counter = ref->shot_counter;
            ref_shots_seen += delta;
            if (isfinite(ref->bullet_speed) && ref->bullet_speed > 0.0f && ref->bullet_speed < 100.0f)
                latest_bullet_speed = ref->bullet_speed;
        }
    }

    const uint8_t heat_enforced =
        (state_ok || match_active_seen) && active_heat_limit > 0u;

    /* Cool local estimate continuously. */
    if (active_cooling_rate > 0u && dt_s > 0.0f)
    {
        est_heat -= (float)active_cooling_rate * dt_s;
        if (est_heat < 0.0f)
            est_heat = 0.0f;
    }

    /* Count shots strictly via new high-water forward tooth crossings (never double-count backoff). */
    if (!indexer_online || pmm_latched_off)
    {
        heat_high_water_valid = 0u;
    }
    else if (!heat_high_water_valid)
    {
        heat_high_water_deg = logical_angle;
        heat_high_water_valid = 1u;
    }
    else if (unjam_state == SENTRY_FEED_UNJAM_NORMAL && indexer_mode != SENTRY_FEED_INDEXER_STOP)
    {
        uint8_t guard = 0u;
        while ((logical_angle - heat_high_water_deg) >= 0.75f * piece_rotor_deg && guard < 4u)
        {
            heat_high_water_deg += piece_rotor_deg;
            high_water_shots++;
            est_heat += SENTRY_FEED_HEAT_PER_PIECE;
            PushShotTimestamp(now_ms);
            guard++;
        }
    }

    /* Sync with fresh referee 0x0202 heat frame conservatively (never underestimate). */
    if (ref_valid && ref->referee_online)
    {
        const uint8_t fresh_power = !last_ref_power_valid || ref->power_counter != last_ref_power_counter;
        if (fresh_power)
        {
            last_ref_power_valid = 1u;
            last_ref_power_counter = ref->power_counter;
            const uint8_t inflight = CountInflightShots(now_ms);
            const float ref_aligned = (float)ref->barrel_heat + (float)inflight * SENTRY_FEED_HEAT_PER_PIECE;
            if (ref_aligned > est_heat)
            {
                est_heat = ref_aligned;
            }
            else if (!last_local_shot_valid ||
                     (uint32_t)(now_ms - last_local_shot_ms) >= SENTRY_FEED_HEAT_ALIGN_QUIET_MS)
            {
                est_heat = ref_aligned;
            }
        }
    }

    if (!heat_enforced)
        return;

    const float rem = (float)active_heat_limit - est_heat;
    if (rem < SENTRY_FEED_HEAT_HARD_MARGIN)
    {
        *heat_inhibit_out = 1u;
        *heat_max_rpm_out = 0.0f;
        return;
    }

    if (rem < SENTRY_FEED_HEAT_TAPER_MARGIN &&
        SENTRY_FEED_HEAT_TAPER_MARGIN > SENTRY_FEED_HEAT_HARD_MARGIN)
    {
        const float pieces_per_rev = 360.0f / SENTRY_FEED_PIECE_DEG;
        const float max_shots_s = SENTRY_FEED_INDEXER_MAX_RPM * pieces_per_rev / 60.0f;
        const float eq_shots_s =
            fmaxf(1.0f, (float)active_cooling_rate / SENTRY_FEED_HEAT_PER_PIECE);
        const float low_shots_s = fminf(eq_shots_s, max_shots_s);
        const float frac = ClampF((rem - SENTRY_FEED_HEAT_HARD_MARGIN) /
                                      (SENTRY_FEED_HEAT_TAPER_MARGIN - SENTRY_FEED_HEAT_HARD_MARGIN),
                                  0.0f, 1.0f);
        const float allowed_shots_s = low_shots_s + frac * (max_shots_s - low_shots_s);
        *heat_max_rpm_out = ClampF(allowed_shots_s * 60.0f / pieces_per_rev,
                                   0.0f, SENTRY_FEED_INDEXER_MAX_RPM);
    }
}

static void UpdateRollers1kHz(uint32_t now_ms, const SentryFeedCommand_s *cmd,
                              const MotorSample_s samples[SENTRY_FEED_MOTOR_COUNT],
                              const uint8_t rx_fresh[SENTRY_FEED_MOTOR_COUNT])
{
    if (cmd == NULL || pmm_latched_off || !cmd->rollers_on)
    {
        StopMotorSafe(SENTRY_FEED_ROLLER_L, feed_motors[SENTRY_FEED_ROLLER_L]);
        StopMotorSafe(SENTRY_FEED_ROLLER_R, feed_motors[SENTRY_FEED_ROLLER_R]);
        rollers_ready = 0u;
        roller_ready_timer_active = 0u;
        roller_base_init = 0u;
        return;
    }

    float rpm = cmd->roller_rpm;
    if (!isfinite(rpm))
        rpm = 0.0f;
    rpm = ClampF(rpm, -SENTRY_FEED_ROLLER_MAX_RPM, SENTRY_FEED_ROLLER_MAX_RPM);

    for (uint8_t i = SENTRY_FEED_ROLLER_L; i <= SENTRY_FEED_ROLLER_R; ++i)
    {
        DJIMotorInstance *m = feed_motors[i];
        if (m == NULL)
            continue;
        if (!samples[i].online || !rx_fresh[i])
        {
            StopMotorSafe((SentryFeedMotor_e)i, m);
            continue;
        }
        if (m->stop_flag != MOTOR_ENALBED)
        {
            ResetMotorPidsNominal((SentryFeedMotor_e)i, m);
            DJIMotorSetRef(m, rpm * RPM_2_ANGLE_PER_SEC);
            DJIMotorEnable(m);
            m->motor_controller.pre_current_ref = 0.0f; /* clean start until next PIDCalculate */
        }
        else
        {
            DJIMotorSetRef(m, rpm * RPM_2_ANGLE_PER_SEC);
        }
    }

    /* Roller-ready interlock: strictly forward positive RPM with 80%/65% hysteresis & 60 ms qualification. */
    const uint8_t both_online =
        feed_motors[SENTRY_FEED_ROLLER_L] != NULL && feed_motors[SENTRY_FEED_ROLLER_R] != NULL &&
        samples[SENTRY_FEED_ROLLER_L].online && samples[SENTRY_FEED_ROLLER_R].online &&
        rx_fresh[SENTRY_FEED_ROLLER_L] && rx_fresh[SENTRY_FEED_ROLLER_R];
    if (!both_online || rpm < SENTRY_FEED_ROLLER_MIN_READY_RPM)
    {
        rollers_ready = 0u;
        roller_ready_timer_active = 0u;
        roller_base_init = 0u;
        return;
    }

    const float rpm_l = Sign(feed_motors[SENTRY_FEED_ROLLER_L]) * samples[SENTRY_FEED_ROLLER_L].speed_aps / RPM_2_ANGLE_PER_SEC;
    const float rpm_r = Sign(feed_motors[SENTRY_FEED_ROLLER_R]) * samples[SENTRY_FEED_ROLLER_R].speed_aps / RPM_2_ANGLE_PER_SEC;
    const float ratio_l = rpm_l / rpm;
    const float ratio_r = rpm_r / rpm;
    const float ratio_min = fminf(ratio_l, ratio_r);

    if (!rollers_ready)
    {
        if (ratio_min >= SENTRY_FEED_ROLLER_READY_ENTER_RATIO)
        {
            if (!roller_ready_timer_active)
            {
                roller_ready_timer_active = 1u;
                roller_ready_since_ms = now_ms;
            }
            else if ((uint32_t)(now_ms - roller_ready_since_ms) >= SENTRY_FEED_ROLLER_READY_MS)
            {
                rollers_ready = 1u;
            }
        }
        else
        {
            roller_ready_timer_active = 0u;
        }
    }
    else if (ratio_min < SENTRY_FEED_ROLLER_READY_EXIT_RATIO)
    {
        rollers_ready = 0u;
        roller_ready_timer_active = 0u;
        roller_base_init = 0u;
    }

    /* Diagnostic-only dual-roller simultaneous dip detector (never feeds heat). */
    if (rollers_ready)
    {
        const float cur_l = Sign(feed_motors[SENTRY_FEED_ROLLER_L]) * (float)samples[SENTRY_FEED_ROLLER_L].real_current;
        const float cur_r = Sign(feed_motors[SENTRY_FEED_ROLLER_R]) * (float)samples[SENTRY_FEED_ROLLER_R].real_current;
        const float spd_l = rpm_l;
        const float spd_r = rpm_r;

        if (!roller_base_init)
        {
            roller_base_rpm[0] = spd_l;
            roller_base_rpm[1] = spd_r;
            roller_base_cur[0] = cur_l;
            roller_base_cur[1] = cur_r;
            roller_base_init = 1u;
        }
        else
        {
            const float drop_l = roller_base_rpm[0] - spd_l;
            const float drop_r = roller_base_rpm[1] - spd_r;
            const float pulse_l = cur_l - roller_base_cur[0];
            const float pulse_r = cur_r - roller_base_cur[1];
            const uint8_t refractory_clear =
                !last_roller_shot_valid ||
                (uint32_t)(now_ms - last_roller_shot_ms) >= SENTRY_FEED_SHOT_REFRACTORY_MS;
            if (refractory_clear &&
                fminf(drop_l, drop_r) >= SENTRY_FEED_SHOT_RPM_DROP_TH &&
                fminf(pulse_l, pulse_r) >= SENTRY_FEED_SHOT_CUR_PULSE_TH)
            {
                roller_shots_detected++;
                last_roller_shot_ms = now_ms;
                last_roller_shot_valid = 1u;
            }
            /* Slow baseline EMA (~100 ms at 1 kHz). */
            roller_base_rpm[0] += 0.01f * (spd_l - roller_base_rpm[0]);
            roller_base_rpm[1] += 0.01f * (spd_r - roller_base_rpm[1]);
            roller_base_cur[0] += 0.01f * (cur_l - roller_base_cur[0]);
            roller_base_cur[1] += 0.01f * (cur_r - roller_base_cur[1]);
        }
    }
}

static void EnterBackoff(DJIMotorInstance *m, uint32_t now_ms, float logical_angle, float piece_rotor_deg)
{
    if (unjam_attempts == 0u)
    {
        jam_high_water_deg = jam_high_water_valid ? fmaxf(jam_high_water_deg, logical_angle) : logical_angle;
        jam_high_water_valid = 1u;
    }
    unjam_attempts++;
    total_unjams_count++;

    if (unjam_attempts >= SENTRY_FEED_MAX_UNJAM_ATTEMPTS)
    {
        StopMotorSafe(SENTRY_FEED_INDEXER, m);
        indexer_mode = SENTRY_FEED_INDEXER_STOP;
        last_speed_dir = 0;
        unjam_state = SENTRY_FEED_UNJAM_HARD_JAM;
        unjam_level = 3u;
        stall_latched = 1u;
        fault_ack_armed = 0u;
        fault_latched_ms = now_ms;
        saved_step_valid = 0u;
        ResetObserverState();
        pending_log_events |= LOG_EVT_HARD_JAM;
        return;
    }

    unjam_level = (unjam_attempts == 1u) ? 1u : 2u;
    const float backoff_deg =
        (unjam_level == 1u ? SENTRY_FEED_UNJAM_L1_TEETH : SENTRY_FEED_UNJAM_L2_TEETH) * piece_rotor_deg;
    backoff_target_deg = logical_angle - backoff_deg;
    backoff_rpm = (unjam_level == 1u) ? SENTRY_FEED_UNJAM_L1_ROTOR_RPM : SENTRY_FEED_UNJAM_L2_ROTOR_RPM;
    backoff_timeout_ms =
        (unjam_level == 1u) ? SENTRY_FEED_UNJAM_L1_TIMEOUT_MS : SENTRY_FEED_UNJAM_L2_TIMEOUT_MS;
    if (indexer_mode == SENTRY_FEED_INDEXER_STEP)
    {
        saved_step_target_deg = indexer_target_deg;
        saved_step_valid = 1u;
    }
    else
    {
        saved_step_valid = 0u;
    }

    /* Immediate torque cut on trigger tick, switch to SPEED_LOOP for bounded-time backoff. */
    StopMotorSafe(SENTRY_FEED_INDEXER, m);
    last_speed_dir = 0;
    DJIMotorOuterLoop(m, SPEED_LOOP);
    DJIMotorSetRef(m, -backoff_rpm * RPM_2_ANGLE_PER_SEC);
    DJIMotorEnable(m);
    m->motor_controller.pre_current_ref = 0.0f;

    unjam_state = SENTRY_FEED_UNJAM_BACKOFF;
    unjam_phase_ms = now_ms;
    jam_energy = 0.0f;
    rev_jam_energy = 0.0f;
    low_speed_stall_ms = 0u;
    blanking_ms = 20u;
    pending_log_events |= (unjam_level == 1u) ? LOG_EVT_UNJAM_L1 : LOG_EVT_UNJAM_L2;
}

static void EnterSettle(DJIMotorInstance *m, uint32_t now_ms)
{
    StopMotorSafe(SENTRY_FEED_INDEXER, m);
    last_speed_dir = 0;
    unjam_state = SENTRY_FEED_UNJAM_SETTLE;
    unjam_phase_ms = now_ms;
    jam_energy = 0.0f;
    rev_jam_energy = 0.0f;
    low_speed_stall_ms = 0u;
}

static void UpdateIndexer1kHz(uint32_t now_ms, float dt_s, uint32_t dt_ms,
                              uint8_t src, uint8_t source_changed, uint8_t clear_fault,
                              const SentryFeedCommand_s *cmd,
                              const MotorSample_s *sample, uint8_t rx_fresh,
                              uint8_t heat_inhibit, float heat_max_rpm,
                              uint8_t *inhibit_flags_out)
{
    DJIMotorInstance *m = feed_motors[SENTRY_FEED_INDEXER];
    uint8_t inhibit = SENTRY_FEED_INHIBIT_NONE;
    if (m == NULL || !sample->online || !rx_fresh)
        inhibit |= SENTRY_FEED_INHIBIT_OFFLINE;
    if (pmm_latched_off)
        inhibit |= SENTRY_FEED_INHIBIT_PMM_OFF;
    if (stall_latched)
        inhibit |= SENTRY_FEED_INHIBIT_HARD_JAM;

    if (m == NULL)
    {
        *inhibit_flags_out = inhibit;
        return;
    }

    const float s = Sign(m);
    const float logical_angle = s * sample->total_angle;
    const float piece_rotor_deg = SENTRY_FEED_PIECE_DEG * SENTRY_FEED_INDEXER_RATIO;
    const float omega_rad_s = s * sample->speed_aps * FEED_DEG_TO_RAD;
    const float i_meas_logical = s * (float)sample->real_current;
    const float omega_ref_rad_s = s * m->motor_controller.speed_PID.Ref * FEED_DEG_TO_RAD;

    /* 1. Hard-offline, stale CAN feedback, or PMM-off: stop immediately and discard queued steps. */
    if (!sample->online || !rx_fresh || pmm_latched_off)
    {
        StopMotorSafe(SENTRY_FEED_INDEXER, m);
        indexer_mode = SENTRY_FEED_INDEXER_STOP;
        last_speed_dir = 0;
        if (unjam_state != SENTRY_FEED_UNJAM_HARD_JAM)
        {
            unjam_state = SENTRY_FEED_UNJAM_NORMAL;
            unjam_level = 0u;
        }
        saved_step_valid = 0u;
        indexer_angle_synced = 0u;
        if (cmd != NULL)
            last_step_request = cmd->step_request;
        ResetObserverState();
        *inhibit_flags_out = inhibit;
        return;
    }

    /* Re-seed target after reconnect / power-cycle so total_angle shifts never launch motion. */
    if (!indexer_angle_synced)
    {
        indexer_target_deg = logical_angle;
        indexer_angle_synced = 1u;
        if (cmd != NULL)
            last_step_request = cmd->step_request;
    }

    /* 2. Run 1 kHz DOB (always logged in diag; actuates only if SENTRY_FEED_DOB_ACTUATE != 0)
          and signed blocked-impulse leaky integrator when feedback is fresh. */
    if (rx_fresh && dt_s > 0.0f)
    {
        const float g = SENTRY_FEED_DOB_BANDWIDTH_RAD_S;
        const float alpha = (g * dt_s) / (1.0f + g * dt_s);
        const float u_obs = i_meas_logical - SENTRY_FEED_DOB_B_EQ * omega_rad_s +
                            g * SENTRY_FEED_DOB_J_EQ * omega_rad_s;
        dob_lpf += alpha * (u_obs - dob_lpf);
        dob_load = dob_lpf - g * SENTRY_FEED_DOB_J_EQ * omega_rad_s;
        dob_slow += 0.01f * (dob_load - dob_slow);
        dob_spike = dob_load - dob_slow;

        if (m->stop_flag == MOTOR_ENALBED)
        {
            const float torque_sig = SENTRY_FEED_DOB_ACTUATE ? dob_load : i_meas_logical;
            if (blanking_ms > 0u)
            {
                blanking_ms = (dt_ms >= blanking_ms) ? 0u : (blanking_ms - dt_ms);
                jam_energy = fmaxf(0.0f, jam_energy - SENTRY_FEED_JAM_DECAY * dt_s);
                rev_jam_energy = fmaxf(0.0f, rev_jam_energy - SENTRY_FEED_JAM_DECAY * dt_s);
                low_speed_stall_ms = 0u;
            }
            else if (fabsf(omega_ref_rad_s) >= SENTRY_FEED_OMEGA_MIN_RAD_S)
            {
                const float dir = (omega_ref_rad_s >= 0.0f) ? 1.0f : -1.0f;
                const float eta = ClampF((dir * omega_rad_s) / fabsf(omega_ref_rad_s), 0.0f, 1.0f);
                const float load = dir * torque_sig;
                const float delta =
                    (fmaxf(0.0f, load - SENTRY_FEED_JAM_TAU_BASE) * (1.0f - eta) - SENTRY_FEED_JAM_DECAY) * dt_s;
                if (dir > 0.0f && unjam_state == SENTRY_FEED_UNJAM_NORMAL)
                {
                    jam_energy = ClampF(jam_energy + delta, 0.0f, SENTRY_FEED_JAM_E_MAX);
                    rev_jam_energy = fmaxf(0.0f, rev_jam_energy - SENTRY_FEED_JAM_DECAY * dt_s);
                }
                else if (dir < 0.0f)
                {
                    rev_jam_energy = ClampF(rev_jam_energy + delta, 0.0f, SENTRY_FEED_JAM_E_MAX);
                    jam_energy = fmaxf(0.0f, jam_energy - SENTRY_FEED_JAM_DECAY * dt_s);
                }
                low_speed_stall_ms = 0u;
            }
            else
            {
                /* Low-speed stall fallback (covers both slow SPEED < 5.3 rpm and near-target STEP). */
                jam_energy = fmaxf(0.0f, jam_energy - SENTRY_FEED_JAM_DECAY * dt_s);
                rev_jam_energy = fmaxf(0.0f, rev_jam_energy - SENTRY_FEED_JAM_DECAY * dt_s);
                const float abs_cur = fabsf(i_meas_logical);
                const float abs_rpm = fabsf(sample->speed_aps) / RPM_2_ANGLE_PER_SEC;
                const uint8_t step_stalled =
                    (indexer_mode == SENTRY_FEED_INDEXER_STEP) &&
                    ((indexer_target_deg - logical_angle) > 0.05f * piece_rotor_deg);
                const uint8_t slow_speed_stalled =
                    (indexer_mode == SENTRY_FEED_INDEXER_SPEED) &&
                    (fabsf(omega_ref_rad_s) > 0.5f);
                if (unjam_state == SENTRY_FEED_UNJAM_NORMAL &&
                    (step_stalled || slow_speed_stalled) &&
                    abs_cur >= 0.85f * SENTRY_FEED_INDEXER_MAX_OUT && abs_rpm < 100.0f)
                {
                    low_speed_stall_ms += dt_ms;
                }
                else
                {
                    low_speed_stall_ms = 0u;
                }
            }
        }
        else
        {
            jam_energy = fmaxf(0.0f, jam_energy - SENTRY_FEED_JAM_DECAY * dt_s);
            rev_jam_energy = fmaxf(0.0f, rev_jam_energy - SENTRY_FEED_JAM_DECAY * dt_s);
            low_speed_stall_ms = 0u;
        }
    }

    /* Reset escalation counter only after clean new high-water forward travel. */
    if (unjam_state == SENTRY_FEED_UNJAM_NORMAL && unjam_attempts > 0u && jam_high_water_valid &&
        (logical_angle - jam_high_water_deg) >= SENTRY_FEED_CLEAN_PROGRESS_TEETH * piece_rotor_deg)
    {
        unjam_attempts = 0u;
        unjam_level = 0u;
        jam_high_water_deg = logical_angle;
    }

    /* 3. No active command -> stop cleanly (preserving L3 latch and escalation counter). */
    if (cmd == NULL)
    {
        StopMotorSafe(SENTRY_FEED_INDEXER, m);
        indexer_mode = SENTRY_FEED_INDEXER_STOP;
        if (unjam_state != SENTRY_FEED_UNJAM_HARD_JAM)
        {
            unjam_state = SENTRY_FEED_UNJAM_NORMAL;
            unjam_level = 0u;
        }
        saved_step_valid = 0u;
        *inhibit_flags_out = inhibit;
        return;
    }

    const uint8_t mode = cmd->indexer_mode;
    float req_rpm = cmd->indexer_rpm;
    if (!isfinite(req_rpm))
        req_rpm = 0.0f;
    req_rpm = ClampF(req_rpm, -SENTRY_FEED_INDEXER_MAX_RPM, SENTRY_FEED_INDEXER_MAX_RPM);

    const uint8_t forward_requested =
        (mode == SENTRY_FEED_INDEXER_STEP) ||
        (mode == SENTRY_FEED_INDEXER_SPEED && req_rpm > 0.0f);
    const uint8_t jlink_bench_bypass = (src == SENTRY_FEED_SRC_JLINK && !cmd->rollers_on);

    if (forward_requested && !rollers_ready && !jlink_bench_bypass)
        inhibit |= SENTRY_FEED_INHIBIT_ROLLERS;
    if (forward_requested && heat_inhibit)
        inhibit |= SENTRY_FEED_INHIBIT_HEAT;

    if (source_changed)
    {
        last_step_request = cmd->step_request;
        indexer_target_deg = logical_angle;
        saved_step_valid = 0u;
        if (unjam_state != SENTRY_FEED_UNJAM_HARD_JAM)
        {
            StopMotorSafe(SENTRY_FEED_INDEXER, m);
            unjam_state = SENTRY_FEED_UNJAM_NORMAL;
            unjam_level = 0u;
            indexer_mode = SENTRY_FEED_INDEXER_STOP;
            last_speed_dir = 0;
            ResetObserverState();
        }
    }

    /* 4. L3 Hard-jam fault latch: requires cooldown + one-shot rising-edge explicit clear_fault + STOP. */
    if (stall_latched)
    {
        StopMotorSafe(SENTRY_FEED_INDEXER, m);
        indexer_mode = SENTRY_FEED_INDEXER_STOP;
        last_speed_dir = 0;
        unjam_state = SENTRY_FEED_UNJAM_HARD_JAM;
        last_step_request = cmd->step_request;
        indexer_target_deg = logical_angle;
        if (!clear_fault)
            fault_ack_armed = 1u;
        const uint32_t fault_age = (uint32_t)(now_ms - fault_latched_ms);
        const uint8_t explicit_ack =
            (mode == SENTRY_FEED_INDEXER_STOP) && clear_fault && fault_ack_armed &&
            (fault_age >= SENTRY_FEED_FAULT_EXPLICIT_COOLDOWN_MS);
        if (explicit_ack)
        {
            stall_latched = 0u;
            fault_ack_armed = 0u;
            unjam_state = SENTRY_FEED_UNJAM_NORMAL;
            unjam_level = 0u;
            unjam_attempts = 0u;
            jam_high_water_valid = 0u;
            ResetObserverState();
            inhibit &= (uint8_t)~SENTRY_FEED_INHIBIT_HARD_JAM;
            pending_log_events |= LOG_EVT_FAULT_CLEARED;
        }
        *inhibit_flags_out = inhibit;
        return;
    }

    /* 5. Active graduated unjam backoff (runs in SPEED_LOOP, ends on measured angle / reverse bounce / timeout). */
    if (unjam_state == SENTRY_FEED_UNJAM_BACKOFF)
    {
        if (!forward_requested)
        {
            /* Host stopped or commanded manual reverse: abort backoff immediately. */
            StopMotorSafe(SENTRY_FEED_INDEXER, m);
            unjam_state = SENTRY_FEED_UNJAM_NORMAL;
            unjam_level = 0u;
            saved_step_valid = 0u;
            indexer_mode = SENTRY_FEED_INDEXER_STOP;
            last_step_request = cmd->step_request;
            indexer_target_deg = logical_angle;
            *inhibit_flags_out = inhibit;
            return;
        }

        const uint8_t reached_angle = (logical_angle <= backoff_target_deg);
        const uint8_t rev_jammed = (rev_jam_energy >= SENTRY_FEED_REV_JAM_E_TRIG);
        const uint8_t timed_out = ((uint32_t)(now_ms - unjam_phase_ms) >= backoff_timeout_ms);
        if (rev_jammed)
            pending_log_events |= LOG_EVT_REV_BOUNCE;
        if (reached_angle || rev_jammed || timed_out)
        {
            EnterSettle(m, now_ms);
        }
        else
        {
            DJIMotorOuterLoop(m, SPEED_LOOP);
            DJIMotorSetRef(m, -backoff_rpm * RPM_2_ANGLE_PER_SEC);
            DJIMotorEnable(m);
        }
        *inhibit_flags_out = inhibit;
        return;
    }

    /* 6. Unjam settle pause (20 ms zero torque to release mechanical stress and clear integral). */
    if (unjam_state == SENTRY_FEED_UNJAM_SETTLE)
    {
        StopMotorSafe(SENTRY_FEED_INDEXER, m);
        if (!forward_requested)
        {
            unjam_state = SENTRY_FEED_UNJAM_NORMAL;
            unjam_level = 0u;
            saved_step_valid = 0u;
            indexer_mode = SENTRY_FEED_INDEXER_STOP;
            last_step_request = cmd->step_request;
            indexer_target_deg = logical_angle;
            *inhibit_flags_out = inhibit;
            return;
        }
        if ((uint32_t)(now_ms - unjam_phase_ms) >= SENTRY_FEED_UNJAM_SETTLE_MS)
        {
            unjam_state = SENTRY_FEED_UNJAM_NORMAL;
            blanking_ms = SENTRY_FEED_BLANK_MS;
            jam_energy = 0.0f;
            rev_jam_energy = 0.0f;
            low_speed_stall_ms = 0u;
            if (mode == SENTRY_FEED_INDEXER_STEP && saved_step_valid)
            {
                const float ref_base = jam_high_water_valid ? fmaxf(jam_high_water_deg, logical_angle) : logical_angle;
                const float max_target = ref_base + SENTRY_FEED_STEP_MAX_LEAD_PIECES * piece_rotor_deg;
                indexer_target_deg = fminf(saved_step_target_deg, max_target);
                indexer_mode = SENTRY_FEED_INDEXER_STEP;
                DJIMotorOuterLoop(m, ANGLE_LOOP);
                DJIMotorSetRef(m, indexer_target_deg);
                DJIMotorEnable(m);
                m->motor_controller.pre_current_ref = 0.0f;
            }
            else if (mode == SENTRY_FEED_INDEXER_SPEED)
            {
                const float capped_rpm = fminf(req_rpm, heat_max_rpm);
                indexer_mode = SENTRY_FEED_INDEXER_SPEED;
                DJIMotorOuterLoop(m, SPEED_LOOP);
                DJIMotorSetRef(m, capped_rpm * SENTRY_FEED_INDEXER_RATIO * RPM_2_ANGLE_PER_SEC);
                DJIMotorEnable(m);
                m->motor_controller.pre_current_ref = 0.0f;
            }
            saved_step_valid = 0u;
        }
        *inhibit_flags_out = inhibit;
        return;
    }

    /* 7. Forward feed inhibited by rollers-not-ready or heat limit -> hold stopped, reject new steps. */
    if (forward_requested && (inhibit & (SENTRY_FEED_INHIBIT_ROLLERS | SENTRY_FEED_INHIBIT_HEAT)) != 0u)
    {
        StopMotorSafe(SENTRY_FEED_INDEXER, m);
        indexer_mode = SENTRY_FEED_INDEXER_STOP;
        indexer_target_deg = logical_angle;
        last_step_request = cmd->step_request;
        *inhibit_flags_out = inhibit;
        return;
    }

    /* 8. Normal mode transitions (single-threaded inside 1 kHz MotorTick: zero race). */
    const uint8_t mode_changed = (mode != indexer_mode);
    if (mode_changed)
    {
        StopMotorSafe(SENTRY_FEED_INDEXER, m);
        indexer_mode = mode;
        last_speed_dir = 0;
        indexer_target_deg = logical_angle;
        last_step_request = cmd->step_request;
        jam_energy = 0.0f;
        rev_jam_energy = 0.0f;
        low_speed_stall_ms = 0u;
        blanking_ms = SENTRY_FEED_BLANK_MS;
        if (mode == SENTRY_FEED_INDEXER_SPEED)
            DJIMotorOuterLoop(m, SPEED_LOOP);
        else if (mode == SENTRY_FEED_INDEXER_STEP)
            DJIMotorOuterLoop(m, ANGLE_LOOP);
    }

    if (mode == SENTRY_FEED_INDEXER_SPEED)
    {
        const float eff_rpm = (req_rpm > 0.0f) ? fminf(req_rpm, heat_max_rpm) : req_rpm;
        const int8_t speed_dir = (eff_rpm > 0.0f) ? 1 : ((eff_rpm < 0.0f) ? -1 : 0);
        if (speed_dir != 0 && last_speed_dir != 0 && speed_dir != last_speed_dir)
        {
            blanking_ms = SENTRY_FEED_BLANK_MS;
            jam_energy = 0.0f;
            rev_jam_energy = 0.0f;
            low_speed_stall_ms = 0u;
        }
        if (speed_dir != 0)
            last_speed_dir = speed_dir;

        const uint8_t was_stopped = (m->stop_flag != MOTOR_ENALBED);
        DJIMotorOuterLoop(m, SPEED_LOOP);
        DJIMotorSetRef(m, eff_rpm * SENTRY_FEED_INDEXER_RATIO * RPM_2_ANGLE_PER_SEC);
        DJIMotorEnable(m);
        if (was_stopped)
        {
            m->motor_controller.pre_current_ref = 0.0f;
            blanking_ms = SENTRY_FEED_BLANK_MS;
        }

        /* Manual reverse stall protection (stops and latches fault; never auto-forwards). */
        if (eff_rpm < 0.0f &&
            (rev_jam_energy >= SENTRY_FEED_JAM_E_TRIG ||
             low_speed_stall_ms >= SENTRY_FEED_LOW_SPEED_STALL_MS))
        {
            StopMotorSafe(SENTRY_FEED_INDEXER, m);
            indexer_mode = SENTRY_FEED_INDEXER_STOP;
            last_speed_dir = 0;
            unjam_state = SENTRY_FEED_UNJAM_HARD_JAM;
            unjam_level = 3u;
            stall_latched = 1u;
            fault_ack_armed = 0u;
            fault_latched_ms = now_ms;
            ResetObserverState();
            inhibit |= SENTRY_FEED_INHIBIT_HARD_JAM;
            pending_log_events |= LOG_EVT_HARD_JAM;
            *inhibit_flags_out = inhibit;
            return;
        }
    }
    else if (mode == SENTRY_FEED_INDEXER_STEP)
    {
        if (cmd->step_request != last_step_request)
        {
            last_step_request = cmd->step_request;
            const float max_target = logical_angle + SENTRY_FEED_STEP_MAX_LEAD_PIECES * piece_rotor_deg;
            if ((indexer_target_deg + piece_rotor_deg) <= max_target + 1.0f)
            {
                indexer_target_deg += piece_rotor_deg;
                steps_done_count++;
                if (blanking_ms < 25u)
                    blanking_ms = 25u;
            }
        }
        const uint8_t was_stopped = (m->stop_flag != MOTOR_ENALBED);
        DJIMotorOuterLoop(m, ANGLE_LOOP);
        DJIMotorSetRef(m, indexer_target_deg);
        DJIMotorEnable(m);
        if (was_stopped)
            m->motor_controller.pre_current_ref = 0.0f;
    }
    else
    {
        StopMotorSafe(SENTRY_FEED_INDEXER, m);
        indexer_target_deg = logical_angle;
    }

    /* 9. Forward jam trigger -> immediate 1 kHz torque cut + graduated speed-loop backoff. */
    if (forward_requested &&
        (jam_energy >= SENTRY_FEED_JAM_E_TRIG || low_speed_stall_ms >= SENTRY_FEED_LOW_SPEED_STALL_MS))
    {
        EnterBackoff(m, now_ms, logical_angle, piece_rotor_deg);
        if (stall_latched)
            inhibit |= SENTRY_FEED_INHIBIT_HARD_JAM;
    }

    *inhibit_flags_out = inhibit;
}

static void SnapshotOutputs1kHz(const MotorSample_s samples[SENTRY_FEED_MOTOR_COUNT],
                                uint8_t inhibit_flags)
{
    SentryFeedStatus_s st = status_shadow;
    SentryFeedDiag_s dg = {0};

    st.magic = SENTRY_FEED_CMD_MAGIC;
    st.build_enabled = SENTRY_FEED_ENABLED;
    st.command_active = (active_source != SENTRY_FEED_SRC_NONE) ? 1u : 0u;
    st.heartbeat_seen = jlink_heartbeat_seen_total;
    st.steps_done = steps_done_count;
    st.indexer_stalled = stall_latched;
    st.indexer_target_angle_deg = indexer_target_deg;

    for (uint8_t i = 0u; i < SENTRY_FEED_MOTOR_COUNT; ++i)
    {
        DJIMotorInstance *m = feed_motors[i];
        SentryFeedMotorStatus_s *ms = &st.motor[i];
        if (m == NULL)
        {
            ms->online = 0u;
            ms->enabled = 0u;
            continue;
        }
        const float s = Sign(m);
        ms->online = samples[i].online;
        ms->enabled = (m->stop_flag == MOTOR_ENALBED) ? 1u : 0u;
        ms->ecd = samples[i].ecd;
        ms->rpm = s * samples[i].speed_aps / RPM_2_ANGLE_PER_SEC;
        ms->total_angle_deg = s * samples[i].total_angle;
        /* Preserve legacy 112-byte ABI raw ESC polarity for output & current. */
        ms->output = ms->enabled ? m->motor_controller.pre_current_ref : 0.0f;
        ms->current = samples[i].real_current;
        ms->temperature = samples[i].temperature;
        ms->feedback_frames = motor_rx[i].feedback_frames;
    }

    dg.magic = SENTRY_FEED_DIAG_MAGIC;
    dg.version = SENTRY_FEED_DIAG_VERSION;
    dg.unjam_state = unjam_state;
    dg.unjam_level = unjam_level;
    dg.unjam_attempts = unjam_attempts;
    dg.inhibit_flags = inhibit_flags;
    dg.rollers_ready = rollers_ready;
    dg.command_source = active_source;
    dg.pmm_latched_off = pmm_latched_off;
    dg.dob_actuate_enabled = SENTRY_FEED_DOB_ACTUATE;
    dg.total_unjams = total_unjams_count;
    dg.roller_shots_detected = roller_shots_detected;
    dg.high_water_shots = high_water_shots;
    dg.ref_shots_seen = ref_shots_seen;
    if (feed_motors[SENTRY_FEED_INDEXER] != NULL)
    {
        const float s = Sign(feed_motors[SENTRY_FEED_INDEXER]);
        const uint8_t en = (feed_motors[SENTRY_FEED_INDEXER]->stop_flag == MOTOR_ENALBED) ? 1u : 0u;
        dg.indexer_logical_rpm = s * samples[SENTRY_FEED_INDEXER].speed_aps / RPM_2_ANGLE_PER_SEC;
        dg.indexer_logical_current = s * (float)samples[SENTRY_FEED_INDEXER].real_current;
        dg.indexer_logical_output = en ? (s * feed_motors[SENTRY_FEED_INDEXER]->motor_controller.pre_current_ref) : 0.0f;
    }
    dg.dob_load = dob_load;
    dg.dob_spike = dob_spike;
    dg.jam_energy = jam_energy;
    dg.rev_jam_energy = rev_jam_energy;
    dg.est_heat = est_heat;
    dg.heat_limit = (float)active_heat_limit;
    dg.cooling_rate = (float)active_cooling_rate;
    dg.ref_bullet_speed = latest_bullet_speed;

    taskENTER_CRITICAL();
    status_shadow = st;
    diag_shadow = dg;
    runtime_indexer_mode = indexer_mode;
    taskEXIT_CRITICAL();
}

#endif /* SENTRY_FEED_ENABLED: control helpers */

void SentryFeedInit(SentryFeedRxIdTakenFn rx_id_taken)
{
    memset((void *)&sentry_feed_status, 0, sizeof(sentry_feed_status));
    memset((void *)&sentry_feed_diag, 0, sizeof(sentry_feed_diag));
    STATUS.magic = SENTRY_FEED_CMD_MAGIC;
    STATUS.build_enabled = SENTRY_FEED_ENABLED;
    DIAG.magic = SENTRY_FEED_DIAG_MAGIC;
    DIAG.version = SENTRY_FEED_DIAG_VERSION;
#if SENTRY_FEED_ENABLED
    memset(&jlink_mailbox, 0, sizeof(jlink_mailbox));
    memset(&usb_mailbox, 0, sizeof(usb_mailbox));
    memset(&ref_mailbox, 0, sizeof(ref_mailbox));
    ref_mailbox_valid = 0u;
    usb_isr_disable_flag = 0u;
    jlink_task_last_hb = 0u;
    jlink_task_hb_seen = 0u;
    memset(&status_shadow, 0, sizeof(status_shadow));
    memset(&diag_shadow, 0, sizeof(diag_shadow));
    status_shadow.magic = SENTRY_FEED_CMD_MAGIC;
    status_shadow.build_enabled = SENTRY_FEED_ENABLED;
    diag_shadow.magic = SENTRY_FEED_DIAG_MAGIC;
    diag_shadow.version = SENTRY_FEED_DIAG_VERSION;
    runtime_indexer_mode = SENTRY_FEED_INDEXER_STOP;
    pending_log_events = 0u;

    jlink_session_armed = 0u;
    jlink_session_active = 0u;
    jlink_last_hb = 0u;
    jlink_last_hb_ms = 0u;
    jlink_heartbeat_seen_total = 0u;
    usb_blocked_until_new_seq = 0u;
    usb_blocked_seq = 0u;
    usb_expired_latched = 0u;
    usb_expired_seq = 0u;
    active_source = SENTRY_FEED_SRC_NONE;
    was_active = 0u;

    indexer_mode = SENTRY_FEED_INDEXER_STOP;
    last_speed_dir = 0;
    last_step_request = 0u;
    indexer_angle_synced = 0u;
    indexer_target_deg = 0.0f;
    steps_done_count = 0u;

    unjam_state = SENTRY_FEED_UNJAM_NORMAL;
    unjam_level = 0u;
    unjam_attempts = 0u;
    stall_latched = 0u;
    fault_ack_armed = 0u;
    fault_latched_ms = 0u;
    total_unjams_count = 0u;
    unjam_phase_ms = 0u;
    backoff_target_deg = 0.0f;
    backoff_rpm = 0.0f;
    backoff_timeout_ms = 0u;
    saved_step_target_deg = 0.0f;
    saved_step_valid = 0u;
    jam_high_water_deg = 0.0f;
    jam_high_water_valid = 0u;
    ResetObserverState();
    last_tick_valid = 0u;
    last_tick_ms = 0u;

    rollers_ready = 0u;
    roller_ready_timer_active = 0u;
    roller_ready_since_ms = 0u;
    roller_base_init = 0u;
    last_roller_shot_ms = 0u;
    last_roller_shot_valid = 0u;
    roller_shots_detected = 0u;

    ref_ever_seen = 0u;
    match_active_seen = 0u;
    pmm_latched_off = 0u;
    last_ref_power_counter = 0u;
    last_ref_power_valid = 0u;
    last_ref_shot_counter = 0u;
    last_ref_shot_valid = 0u;
    ref_shots_seen = 0u;
    active_heat_limit = 0u;
    active_cooling_rate = 0u;
    latest_bullet_speed = 0.0f;
    est_heat = 0.0f;
    heat_high_water_deg = 0.0f;
    heat_high_water_valid = 0u;
    high_water_shots = 0u;
    memset(shot_ts_ring, 0, sizeof(shot_ts_ring));
    shot_ts_count = 0u;
    shot_ts_head = 0u;
    last_local_shot_ms = 0u;
    last_local_shot_valid = 0u;
    memset(motor_rx, 0, sizeof(motor_rx));
    memset(feed_motors, 0, sizeof(feed_motors));

    feed_motors[SENTRY_FEED_INDEXER] =
        RegisterMotor(SENTRY_FEED_INDEXER, &SENTRY_FEED_INDEXER_CAN_BUS, SENTRY_FEED_INDEXER_ID, M2006,
                      SENTRY_FEED_INDEXER_REVERSE, rx_id_taken);
    feed_motors[SENTRY_FEED_ROLLER_L] =
        RegisterMotor(SENTRY_FEED_ROLLER_L, &SENTRY_FEED_ROLLER_CAN_BUS, SENTRY_FEED_ROLLER_L_ID, M3508,
                      SENTRY_FEED_ROLLER_L_REVERSE, rx_id_taken);
    feed_motors[SENTRY_FEED_ROLLER_R] =
        RegisterMotor(SENTRY_FEED_ROLLER_R, &SENTRY_FEED_ROLLER_CAN_BUS, SENTRY_FEED_ROLLER_R_ID, M3508,
                      SENTRY_FEED_ROLLER_R_REVERSE, rx_id_taken);
    STATUS = status_shadow;
    DIAG = diag_shadow;
#else
    (void)rx_id_taken;
    LOGINFO("[feed] disabled at build time (SENTRY_FEED_ENABLED=0)");
#endif
    FlushStatus();
}

void SentryFeedSetUsbCommandEx(uint32_t rx_ms, uint8_t enabled, uint8_t mode,
                               uint8_t step_request, uint8_t rollers_on,
                               uint8_t clear_fault, uint8_t disable_seen,
                               float indexer_rpm, float roller_rpm)
{
#if SENTRY_FEED_ENABLED
    /* Reject malformed enabled frames with reserved mode without renewing authority or clearing faults. */
    if (enabled && mode > SENTRY_FEED_INDEXER_STEP)
        return;
    taskENTER_CRITICAL();
    usb_mailbox.cmd.magic = SENTRY_FEED_CMD_MAGIC;
    usb_mailbox.cmd.indexer_mode = mode <= SENTRY_FEED_INDEXER_STEP ? mode : SENTRY_FEED_INDEXER_STOP;
    usb_mailbox.cmd.step_request = step_request;
    usb_mailbox.cmd.rollers_on = rollers_on ? 1u : 0u;
    usb_mailbox.cmd.reserved = clear_fault ? 1u : 0u;
    usb_mailbox.cmd.indexer_rpm = indexer_rpm;
    usb_mailbox.cmd.roller_rpm = roller_rpm;
    usb_mailbox.enabled = enabled ? 1u : 0u;
    usb_mailbox.clear_fault = clear_fault ? 1u : 0u;
    if (disable_seen || !enabled)
        usb_mailbox.disable_latched = 1u;
    usb_mailbox.seen = 1u;
    usb_mailbox.rx_ms = rx_ms;
    usb_mailbox.seq++;
    taskEXIT_CRITICAL();
#else
    (void)rx_ms; (void)enabled; (void)mode; (void)step_request;
    (void)rollers_on; (void)clear_fault; (void)disable_seen;
    (void)indexer_rpm; (void)roller_rpm;
#endif
}

void SentryFeedNotifyUsbDisableFromIsr(void)
{
#if SENTRY_FEED_ENABLED
    usb_isr_disable_flag = 1u;
#endif
}

void SentryFeedSetUsbCommand(uint32_t rx_ms, uint8_t enabled, uint8_t mode,
                             uint8_t step_request, uint8_t rollers_on,
                             float indexer_rpm, float roller_rpm)
{
    SentryFeedSetUsbCommandEx(rx_ms, enabled, mode, step_request, rollers_on,
                              0u, enabled ? 0u : 1u, indexer_rpm, roller_rpm);
}

void SentryFeedSetReferee(uint32_t now_ms, const SentryFeedReferee_s *ref)
{
    (void)now_ms;
#if SENTRY_FEED_ENABLED
    if (ref == NULL)
        return;
    taskENTER_CRITICAL();
    ref_mailbox = *ref;
    ref_mailbox_valid = 1u;
    taskEXIT_CRITICAL();
#else
    (void)ref;
#endif
}

void SentryFeedMotorTick(uint32_t now_ms)
{
#if SENTRY_FEED_ENABLED
    uint32_t dt_ms = 1u;
    if (last_tick_valid)
    {
        dt_ms = (uint32_t)(now_ms - last_tick_ms);
        if (dt_ms > 50u)
            dt_ms = 50u;
    }
    last_tick_valid = 1u;
    last_tick_ms = now_ms;
    const float dt_s = (float)dt_ms * 0.001f;

    /* Coherent snapshot of mailboxes + ISR-updated motor feedback. */
    JlinkMailbox_s jm;
    UsbMailbox_s um;
    SentryFeedReferee_s rm;
    uint8_t rm_valid;
    MotorSample_s samples[SENTRY_FEED_MOTOR_COUNT];
    memset(samples, 0, sizeof(samples));

    uint8_t isr_disable = 0u;
    taskENTER_CRITICAL();
    jm = jlink_mailbox;
    um = usb_mailbox;
    usb_mailbox.disable_latched = 0u;
    isr_disable = usb_isr_disable_flag;
    usb_isr_disable_flag = 0u;
    rm = ref_mailbox;
    rm_valid = ref_mailbox_valid;
    for (uint8_t i = 0u; i < SENTRY_FEED_MOTOR_COUNT; ++i)
    {
        const DJIMotorInstance *m = feed_motors[i];
        if (m == NULL)
            continue;
        samples[i].online = MotorOnline(m);
        samples[i].ecd = m->measure.ecd;
        samples[i].speed_aps = m->measure.speed_aps;
        samples[i].total_angle = m->measure.total_angle;
        samples[i].real_current = m->measure.real_current;
        samples[i].temperature = m->measure.temperature;
        samples[i].rx_seq = m->rx_seq;
    }
    taskEXIT_CRITICAL();

    /* Track per-motor CAN RX freshness using rx_seq (independent of DWT feed_cnt). */
    uint8_t motor_rx_fresh[SENTRY_FEED_MOTOR_COUNT] = {0};
    for (uint8_t i = 0u; i < SENTRY_FEED_MOTOR_COUNT; ++i)
    {
        if (!samples[i].online)
        {
            motor_rx[i].valid = 0u;
            continue;
        }
        if (!motor_rx[i].valid)
        {
            if (samples[i].rx_seq != 0u)
            {
                motor_rx[i].valid = 1u;
                motor_rx[i].last_rx_seq = samples[i].rx_seq;
                motor_rx[i].last_rx_ms = now_ms;
                motor_rx[i].feedback_frames++;
            }
        }
        else if (samples[i].rx_seq != motor_rx[i].last_rx_seq)
        {
            const uint32_t delta = (uint32_t)(samples[i].rx_seq - motor_rx[i].last_rx_seq);
            motor_rx[i].last_rx_seq = samples[i].rx_seq;
            motor_rx[i].last_rx_ms = now_ms;
            motor_rx[i].feedback_frames += delta;
        }
        if (motor_rx[i].valid)
        {
            motor_rx_fresh[i] =
                ((uint32_t)(now_ms - motor_rx[i].last_rx_ms) <= SENTRY_FEED_RX_STALE_MS) ? 1u : 0u;
        }
    }
    const uint8_t idx_rx_fresh = motor_rx_fresh[SENTRY_FEED_INDEXER];

    /* Evaluate J-Link session freshness (session-scoped arming; magic=0 resets session). */
    uint8_t jlink_fresh = 0u;
    if (isr_disable)
    {
        /* USB disable received in ISR dominates all sources on the very next 1 kHz tick. */
        jlink_session_armed = 0u;
        jlink_session_active = 0u;
    }
    else if (!jm.valid || jm.cmd.magic != SENTRY_FEED_CMD_MAGIC)
    {
        jlink_session_armed = 0u;
        jlink_session_active = 0u;
    }
    else
    {
        const uint32_t hb = jm.cmd.heartbeat;
        if (!jlink_session_armed)
        {
            jlink_session_armed = 1u;
            jlink_session_active = 0u;
            jlink_last_hb = hb;
            jlink_last_hb_ms = jm.rx_ms;
        }
        else if (hb != jlink_last_hb)
        {
            jlink_session_active = 1u;
            jlink_last_hb = hb;
            jlink_last_hb_ms = jm.rx_ms;
            jlink_heartbeat_seen_total++;
        }
        const int32_t j_age_s = (int32_t)(now_ms - jlink_last_hb_ms);
        const uint32_t j_age_ms = (j_age_s < 0 && j_age_s >= -5) ? 0u : (uint32_t)j_age_s;
        if (jlink_session_active && j_age_ms > SENTRY_FEED_CMD_TIMEOUT_MS)
        {
            jlink_session_armed = 0u;
            jlink_session_active = 0u;
        }
        jlink_fresh = jlink_session_active && (j_age_ms <= SENTRY_FEED_CMD_TIMEOUT_MS);
    }

    /* Evaluate USB freshness (respect ISR disable, sticky disable, wrap-safe expiry, and handover). */
    if (um.disable_latched || isr_disable)
    {
        usb_blocked_until_new_seq = 1u;
        usb_blocked_seq = um.seq;
    }
    if (active_source == SENTRY_FEED_SRC_JLINK && !jlink_fresh)
    {
        /* Releasing J-Link never silently revives an old already-sitting USB command. */
        usb_blocked_until_new_seq = 1u;
        usb_blocked_seq = um.seq;
    }
    if (usb_blocked_until_new_seq && !isr_disable && um.seen && um.enabled && um.seq != usb_blocked_seq)
        usb_blocked_until_new_seq = 0u;
    if (usb_expired_latched && um.seq != usb_expired_seq)
        usb_expired_latched = 0u;

    const int32_t u_age_s = (int32_t)(now_ms - um.rx_ms);
    const uint32_t u_age_ms = (u_age_s < 0 && u_age_s >= -5) ? 0u : (uint32_t)u_age_s;
    if (um.seen && um.enabled && u_age_ms > SENTRY_FEED_CMD_TIMEOUT_MS)
    {
        usb_expired_latched = 1u;
        usb_expired_seq = um.seq;
    }

    const uint8_t usb_fresh =
        !isr_disable && !jlink_fresh && !usb_blocked_until_new_seq && !usb_expired_latched &&
        um.seen && um.enabled && (u_age_ms <= SENTRY_FEED_CMD_TIMEOUT_MS);

    const uint8_t new_source =
        jlink_fresh ? SENTRY_FEED_SRC_JLINK : (usb_fresh ? SENTRY_FEED_SRC_USB : SENTRY_FEED_SRC_NONE);
    const uint8_t source_changed = (new_source != active_source);
    active_source = new_source;

    const SentryFeedCommand_s *cmd = NULL;
    uint8_t clear_fault = 0u;
    if (new_source == SENTRY_FEED_SRC_JLINK)
    {
        cmd = &jm.cmd;
        clear_fault = jm.clear_fault;
    }
    else if (new_source == SENTRY_FEED_SRC_USB)
    {
        cmd = &um.cmd;
        clear_fault = um.clear_fault;
    }

    /* Referee & local heat update (runs even while idle so cooling & PMM latch stay exact). */
    const float idx_logical_angle =
        feed_motors[SENTRY_FEED_INDEXER] != NULL
            ? Sign(feed_motors[SENTRY_FEED_INDEXER]) * samples[SENTRY_FEED_INDEXER].total_angle
            : 0.0f;
    uint8_t heat_inhibit = 0u;
    float heat_max_rpm = SENTRY_FEED_INDEXER_MAX_RPM;
    UpdateRefereeAndHeat(now_ms, dt_s, &rm, rm_valid, samples[SENTRY_FEED_INDEXER].online,
                         idx_logical_angle, &heat_inhibit, &heat_max_rpm);

    /* Actuate rollers and indexer. */
    uint8_t inhibit_flags = SENTRY_FEED_INHIBIT_NONE;
    if (cmd == NULL)
    {
        if (was_active)
            pending_log_events |= LOG_EVT_STALE;
        was_active = 0u;
        StopAllMotors();
        if (feed_motors[SENTRY_FEED_INDEXER] == NULL || !samples[SENTRY_FEED_INDEXER].online)
            inhibit_flags |= SENTRY_FEED_INHIBIT_OFFLINE;
        if (pmm_latched_off)
            inhibit_flags |= SENTRY_FEED_INHIBIT_PMM_OFF;
        if (stall_latched)
        {
            fault_ack_armed = 1u;
            inhibit_flags |= SENTRY_FEED_INHIBIT_HARD_JAM;
        }
    }
    else
    {
        was_active = 1u;
        UpdateRollers1kHz(now_ms, cmd, samples, motor_rx_fresh);
        UpdateIndexer1kHz(now_ms, dt_s, dt_ms, new_source, source_changed, clear_fault,
                          cmd, &samples[SENTRY_FEED_INDEXER], idx_rx_fresh,
                          heat_inhibit, heat_max_rpm, &inhibit_flags);
    }

    SnapshotOutputs1kHz(samples, inhibit_flags);
#else
    (void)now_ms;
#endif
}

void SentryFeedTask(uint32_t now_ms)
{
#if SENTRY_FEED_ENABLED
    /* Poll J-Link command block: commit ONLY on a new heartbeat (writer updates body before heartbeat). */
    FetchCommand();
    const uint32_t magic1 = CMD.magic;
    const uint32_t hb1 = CMD.heartbeat;
    SentryFeedCommand_s snap = {
        .magic = magic1,
        .heartbeat = hb1,
        .indexer_mode = CMD.indexer_mode,
        .step_request = CMD.step_request,
        .rollers_on = CMD.rollers_on,
        .reserved = CMD.reserved,
        .indexer_rpm = CMD.indexer_rpm,
        .roller_rpm = CMD.roller_rpm,
    };
    const uint32_t hb2 = CMD.heartbeat;
    const uint32_t magic2 = CMD.magic;

    if (magic1 != SENTRY_FEED_CMD_MAGIC || magic2 != SENTRY_FEED_CMD_MAGIC)
    {
        jlink_task_hb_seen = 0u;
        taskENTER_CRITICAL();
        jlink_mailbox.valid = 0u;
        jlink_mailbox.cmd.magic = 0u;
        taskEXIT_CRITICAL();
    }
    else if (hb1 == hb2 && (!jlink_task_hb_seen || hb1 != jlink_task_last_hb))
    {
        if (snap.indexer_mode <= SENTRY_FEED_INDEXER_STEP)
        {
            jlink_task_last_hb = hb1;
            jlink_task_hb_seen = 1u;
            taskENTER_CRITICAL();
            jlink_mailbox.valid = 1u;
            jlink_mailbox.clear_fault = (snap.reserved & 0x01u) ? 1u : 0u;
            jlink_mailbox.rx_ms = now_ms;
            jlink_mailbox.cmd = snap;
            taskEXIT_CRITICAL();
        }
    }

    /* Copy published 1 kHz status & diagnostics out to J-Link memory and flush cache. */
    SentryFeedStatus_s st_copy;
    SentryFeedDiag_s dg_copy;
    uint8_t evts;
    taskENTER_CRITICAL();
    st_copy = status_shadow;
    dg_copy = diag_shadow;
    evts = pending_log_events;
    pending_log_events = 0u;
    taskEXIT_CRITICAL();

    STATUS = st_copy;
    DIAG = dg_copy;

    if (evts & LOG_EVT_STALE)
        LOGINFO("[feed] command stale; feed motors stopped");
    if (evts & LOG_EVT_UNJAM_L1)
        LOGWARNING("[feed] jam detected -> L1 micro-backoff");
    if (evts & LOG_EVT_UNJAM_L2)
        LOGWARNING("[feed] repeated jam -> L2 deep-backoff");
    if (evts & LOG_EVT_REV_BOUNCE)
        LOGWARNING("[feed] reverse jam during backoff -> compliant bounce");
    if (evts & LOG_EVT_HARD_JAM)
        LOGERROR("[feed] L3 hard jam latched; stopped until explicit STOP/clear");
    if (evts & LOG_EVT_FAULT_CLEARED)
        LOGINFO("[feed] hard jam latch cleared");
#endif
    FlushStatus();
}

uint8_t SentryFeedUsesRxId(const FDCAN_HandleTypeDef *bus, uint32_t rx_id)
{
#if SENTRY_FEED_ENABLED
    for (uint8_t i = 0u; i < SENTRY_FEED_MOTOR_COUNT; ++i)
    {
        const DJIMotorInstance *m = feed_motors[i];
        if (m != NULL && m->motor_can_instance != NULL && m->motor_can_instance->can_handle == bus &&
            m->motor_can_instance->rx_id == rx_id)
            return 1u;
    }
#else
    (void)bus;
    (void)rx_id;
#endif
    return 0u;
}

uint8_t SentryFeedOnlineBitmap(void)
{
    uint8_t bitmap = 0u;
#if SENTRY_FEED_ENABLED
    for (uint8_t i = 0u; i < SENTRY_FEED_MOTOR_COUNT; ++i)
    {
        if (feed_motors[i] == NULL)
            continue;
        bitmap |= (uint8_t)(1u << (4u + i));
        if (MotorOnline(feed_motors[i]))
            bitmap |= (uint8_t)(1u << i);
    }
#endif
    return bitmap;
}

void SentryFeedGetRuntimeStatus(uint8_t *flags_out, uint16_t *steps_done_out,
                                uint8_t *roller_rpm_25_out)
{
    uint8_t flags = 0u;
    uint16_t steps_done = 0u;
    uint8_t rpm_25 = 0u;
#if SENTRY_FEED_ENABLED
    SentryFeedStatus_s st;
    SentryFeedDiag_s dg;
    uint8_t mode;
    taskENTER_CRITICAL();
    st = status_shadow;
    dg = diag_shadow;
    mode = runtime_indexer_mode;
    taskEXIT_CRITICAL();

    flags |= SENTRY_FEED_STATUS_FLAG_USB_SUPPORTED;
    if (st.command_active)
        flags |= SENTRY_FEED_STATUS_FLAG_ACTIVE;
    if (st.motor[SENTRY_FEED_ROLLER_L].enabled || st.motor[SENTRY_FEED_ROLLER_R].enabled)
        flags |= SENTRY_FEED_STATUS_FLAG_ROLLERS;
    if (st.motor[SENTRY_FEED_INDEXER].enabled)
        flags |= SENTRY_FEED_STATUS_FLAG_INDEXER;
    if (st.indexer_stalled)
        flags |= SENTRY_FEED_STATUS_FLAG_STALLED;
    flags |= (uint8_t)((mode & 0x03u) << 4);
    if ((dg.inhibit_flags & (SENTRY_FEED_INHIBIT_OFFLINE | SENTRY_FEED_INHIBIT_PMM_OFF |
                             SENTRY_FEED_INHIBIT_ROLLERS | SENTRY_FEED_INHIBIT_HEAT)) != 0u)
        flags |= SENTRY_FEED_STATUS_FLAG_INHIBITED;

    steps_done = (uint16_t)(st.steps_done & 0xFFFFu);
    const float avg_rpm = 0.5f * (fabsf(st.motor[SENTRY_FEED_ROLLER_L].rpm) +
                                  fabsf(st.motor[SENTRY_FEED_ROLLER_R].rpm));
    if (isfinite(avg_rpm) && avg_rpm > 0.0f)
    {
        /* 40 RPM per LSB covers 0..10,200 RPM across the full M3508 range. */
        const long scaled = lroundf(avg_rpm / 40.0f);
        rpm_25 = scaled >= 255L ? 255u : (uint8_t)scaled;
    }
#endif
    if (flags_out != NULL)
        *flags_out = flags;
    if (steps_done_out != NULL)
        *steps_done_out = steps_done;
    if (roller_rpm_25_out != NULL)
        *roller_rpm_25_out = rpm_25;
}

#else /* !(ROBOT_TYPE_sentry_swerve && SENTRY_STEER_NAV2_CONTROL) */

void SentryFeedInit(SentryFeedRxIdTakenFn rx_id_taken) { (void)rx_id_taken; }
void SentryFeedMotorTick(uint32_t now_ms) { (void)now_ms; }
void SentryFeedTask(uint32_t now_ms) { (void)now_ms; }
void SentryFeedSetUsbCommand(uint32_t rx_ms, uint8_t enabled, uint8_t mode,
                             uint8_t step_request, uint8_t rollers_on,
                             float indexer_rpm, float roller_rpm)
{
    (void)rx_ms; (void)enabled; (void)mode; (void)step_request;
    (void)rollers_on; (void)indexer_rpm; (void)roller_rpm;
}
void SentryFeedSetUsbCommandEx(uint32_t rx_ms, uint8_t enabled, uint8_t mode,
                               uint8_t step_request, uint8_t rollers_on,
                               uint8_t clear_fault, uint8_t disable_seen,
                               float indexer_rpm, float roller_rpm)
{
    (void)rx_ms; (void)enabled; (void)mode; (void)step_request;
    (void)rollers_on; (void)clear_fault; (void)disable_seen;
    (void)indexer_rpm; (void)roller_rpm;
}
void SentryFeedSetReferee(uint32_t now_ms, const SentryFeedReferee_s *ref)
{
    (void)now_ms; (void)ref;
}
void SentryFeedNotifyUsbDisableFromIsr(void) {}
uint8_t SentryFeedUsesRxId(const FDCAN_HandleTypeDef *bus, uint32_t rx_id)
{
    (void)bus; (void)rx_id;
    return 0u;
}
uint8_t SentryFeedOnlineBitmap(void) { return 0u; }
void SentryFeedGetRuntimeStatus(uint8_t *flags_out, uint16_t *steps_done_out,
                                uint8_t *roller_rpm_25_out)
{
    if (flags_out != NULL)
        *flags_out = 0u;
    if (steps_done_out != NULL)
        *steps_done_out = 0u;
    if (roller_rpm_25_out != NULL)
        *roller_rpm_25_out = 0u;
}

#endif
