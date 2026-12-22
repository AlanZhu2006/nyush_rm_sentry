#include "sentry_feed.h"

#include "robot_def.h"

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
#include <stddef.h>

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
#define SENTRY_FEED_INDEXER_MAX_RPM 60.0f /* output shaft: 1 rev/s */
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
/* Stall: output saturated while the rotor barely turns. */
#ifndef SENTRY_FEED_STALL_MS
#define SENTRY_FEED_STALL_MS 400u
#endif

#if SENTRY_FEED_INDEXER_ID < 1 || SENTRY_FEED_INDEXER_ID > 8 || \
    SENTRY_FEED_ROLLER_L_ID < 1 || SENTRY_FEED_ROLLER_L_ID > 8 || \
    SENTRY_FEED_ROLLER_R_ID < 1 || SENTRY_FEED_ROLLER_R_ID > 8
#error "C610/C620 ESC IDs must be 1..8"
#endif

#define FEED_CACHE_ROUND(n) ((((n) + 31u) / 32u) * 32u)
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

volatile SentryFeedCommandBlock_u sentry_feed_cmd __attribute__((aligned(32)));
volatile SentryFeedStatusBlock_u sentry_feed_status __attribute__((aligned(32)));
#define CMD (sentry_feed_cmd.v)
#define STATUS (sentry_feed_status.v)

/* Debugger writes land in SRAM behind the D-cache: drop stale lines before reading. */
__attribute__((unused)) static void FetchCommand(void)
{
    SCB_InvalidateDCache_by_Addr((void *)&sentry_feed_cmd, (int32_t)sizeof(sentry_feed_cmd));
}

/* Push status out of the write-back cache so the debugger sees it. */
static void FlushStatus(void)
{
    SCB_CleanDCache_by_Addr((void *)&sentry_feed_status, (int32_t)sizeof(sentry_feed_status));
}

#if SENTRY_FEED_ENABLED
static DJIMotorInstance *feed_motors[SENTRY_FEED_MOTOR_COUNT];
static uint32_t last_heartbeat;
static uint32_t last_heartbeat_ms;
static uint8_t heartbeat_valid;
static uint8_t active;
static uint8_t indexer_mode;
static uint8_t last_step_request;
static float indexer_target_deg;      /* logical rotor degrees, STEP mode */
static uint32_t stall_since_ms;
static uint8_t stall_latched;
static uint32_t last_feed_cnt[SENTRY_FEED_MOTOR_COUNT];
static SentryFeedCommand_s usb_cmd;
static uint32_t usb_cmd_ms;
static uint8_t usb_cmd_seen;
static uint8_t usb_cmd_enabled;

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

static void ResetPid(PIDInstance *pid)
{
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

static void StopMotor(DJIMotorInstance *motor)
{
    if (motor == NULL)
        return;
    taskENTER_CRITICAL();
    DJIMotorStop(motor);
    DJIMotorSetRef(motor, 0.0f);
    /* The driver keeps integrating while stopped; clear it so re-enable does not jump. */
    ResetPid(&motor->motor_controller.angle_PID);
    ResetPid(&motor->motor_controller.speed_PID);
    ResetPid(&motor->motor_controller.current_PID);
    motor->motor_controller.pre_current_ref = 0.0f;
    taskEXIT_CRITICAL();
}

static void StopAll(void)
{
    for (uint8_t i = 0u; i < SENTRY_FEED_MOTOR_COUNT; ++i)
        StopMotor(feed_motors[i]);
    indexer_mode = SENTRY_FEED_INDEXER_STOP;
    stall_since_ms = 0u;
}

static DJIMotorInstance *RegisterMotor(SentryFeedMotor_e slot, FDCAN_HandleTypeDef *bus, uint8_t esc_id,
                                       Motor_Type_e type, Motor_Reverse_Flag_e reverse,
                                       SentryFeedRxIdTakenFn rx_id_taken)
{
    volatile SentryFeedMotorStatus_s *st = &STATUS.motor[slot];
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
    StopMotor(motor); /* DJIMotorInit enables the motor; keep it at zero until commanded */
    st->registration = SENTRY_FEED_REG_OK;
    LOGINFO("[feed] motor %u on CAN%u ID%u (feedback 0x%03lx)", (unsigned int)slot,
            (unsigned int)st->can_bus, (unsigned int)esc_id, (unsigned long)rx_id);
    return motor;
}

#endif /* SENTRY_FEED_ENABLED: registration helpers */

void SentryFeedInit(SentryFeedRxIdTakenFn rx_id_taken)
{
    STATUS.magic = SENTRY_FEED_CMD_MAGIC;
    STATUS.build_enabled = SENTRY_FEED_ENABLED;
#if SENTRY_FEED_ENABLED
    feed_motors[SENTRY_FEED_INDEXER] =
        RegisterMotor(SENTRY_FEED_INDEXER, &SENTRY_FEED_INDEXER_CAN_BUS, SENTRY_FEED_INDEXER_ID, M2006,
                      SENTRY_FEED_INDEXER_REVERSE, rx_id_taken);
    feed_motors[SENTRY_FEED_ROLLER_L] =
        RegisterMotor(SENTRY_FEED_ROLLER_L, &SENTRY_FEED_ROLLER_CAN_BUS, SENTRY_FEED_ROLLER_L_ID, M3508,
                      SENTRY_FEED_ROLLER_L_REVERSE, rx_id_taken);
    feed_motors[SENTRY_FEED_ROLLER_R] =
        RegisterMotor(SENTRY_FEED_ROLLER_R, &SENTRY_FEED_ROLLER_CAN_BUS, SENTRY_FEED_ROLLER_R_ID, M3508,
                      SENTRY_FEED_ROLLER_R_REVERSE, rx_id_taken);
#else
    (void)rx_id_taken;
    LOGINFO("[feed] disabled at build time (SENTRY_FEED_ENABLED=0)");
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

#if SENTRY_FEED_ENABLED
static uint8_t CommandFresh(uint32_t now_ms)
{
    if (CMD.magic != SENTRY_FEED_CMD_MAGIC)
    {
        heartbeat_valid = 0u;
        return 0u;
    }
    const uint32_t hb = CMD.heartbeat;
    if (!heartbeat_valid || hb != last_heartbeat)
    {
        /* The first heartbeat seen only arms the timer; output starts on a change. */
        const uint8_t was_valid = heartbeat_valid;
        heartbeat_valid = 1u;
        last_heartbeat = hb;
        last_heartbeat_ms = now_ms;
        if (was_valid)
            STATUS.heartbeat_seen++;
        return was_valid;
    }
    return (now_ms - last_heartbeat_ms) <= SENTRY_FEED_CMD_TIMEOUT_MS && STATUS.heartbeat_seen > 0u;
}

static void UpdateIndexer(uint32_t now_ms, const SentryFeedCommand_s *cmd)
{
    DJIMotorInstance *m = feed_motors[SENTRY_FEED_INDEXER];
    if (m == NULL)
        return;

    const uint8_t mode = cmd->indexer_mode;
    if (stall_latched)
    {
        /* Stay stopped until the host acknowledges with indexer_mode = STOP. */
        StopMotor(m);
        if (mode == SENTRY_FEED_INDEXER_STOP)
        {
            stall_latched = 0u;
            STATUS.indexer_stalled = 0u;
        }
        indexer_mode = SENTRY_FEED_INDEXER_STOP;
        return;
    }
    const float logical_angle = Sign(m) * m->measure.total_angle;
    const float piece_rotor_deg = SENTRY_FEED_PIECE_DEG * SENTRY_FEED_INDEXER_RATIO;

    if (mode != indexer_mode)
    {
        StopMotor(m);
        stall_since_ms = 0u;
        indexer_mode = mode;
        indexer_target_deg = logical_angle;
        last_step_request = cmd->step_request;
        if (mode == SENTRY_FEED_INDEXER_SPEED)
            DJIMotorOuterLoop(m, SPEED_LOOP);
        else if (mode == SENTRY_FEED_INDEXER_STEP)
            DJIMotorOuterLoop(m, ANGLE_LOOP);
    }

    if (mode == SENTRY_FEED_INDEXER_SPEED)
    {
        float rpm = cmd->indexer_rpm;
        if (!isfinite(rpm))
            rpm = 0.0f;
        rpm = fmaxf(-SENTRY_FEED_INDEXER_MAX_RPM, fminf(SENTRY_FEED_INDEXER_MAX_RPM, rpm));
        DJIMotorSetRef(m, rpm * SENTRY_FEED_INDEXER_RATIO * RPM_2_ANGLE_PER_SEC);
        DJIMotorEnable(m);
    }
    else if (mode == SENTRY_FEED_INDEXER_STEP)
    {
        if (cmd->step_request != last_step_request)
        {
            last_step_request = cmd->step_request;
            indexer_target_deg += piece_rotor_deg;
            STATUS.steps_done++;
        }
        DJIMotorSetRef(m, indexer_target_deg);
        DJIMotorEnable(m);
    }
    else
    {
        StopMotor(m);
    }
    STATUS.indexer_target_angle_deg = indexer_target_deg;

    /* Stall protection: saturated output with almost no rotation -> stop the indexer. */
    if (m->stop_flag == MOTOR_ENALBED)
    {
        const float out = fabsf(m->motor_controller.pre_current_ref);
        const float rpm = fabsf(m->measure.speed_aps) / RPM_2_ANGLE_PER_SEC;
        if (out >= 0.9f * SENTRY_FEED_INDEXER_MAX_OUT && rpm < 100.0f)
        {
            if (stall_since_ms == 0u)
                stall_since_ms = now_ms | 1u;
            else if (now_ms - stall_since_ms >= SENTRY_FEED_STALL_MS)
            {
                LOGWARNING("[feed] indexer stalled; stopped until indexer_mode=STOP is sent");
                StopMotor(m);
                indexer_mode = SENTRY_FEED_INDEXER_STOP;
                stall_since_ms = 0u;
                stall_latched = 1u;
                STATUS.indexer_stalled = 1u;
            }
        }
        else
        {
            stall_since_ms = 0u;
        }
    }
}

static void UpdateRollers(const SentryFeedCommand_s *cmd)
{
    float rpm = cmd->roller_rpm;
    if (!isfinite(rpm) || !cmd->rollers_on)
        rpm = 0.0f;
    rpm = fmaxf(-SENTRY_FEED_ROLLER_MAX_RPM, fminf(SENTRY_FEED_ROLLER_MAX_RPM, rpm));

    for (uint8_t i = SENTRY_FEED_ROLLER_L; i <= SENTRY_FEED_ROLLER_R; ++i)
    {
        DJIMotorInstance *m = feed_motors[i];
        if (m == NULL)
            continue;
        if (!cmd->rollers_on)
        {
            StopMotor(m);
            continue;
        }
        if (m->stop_flag != MOTOR_ENALBED)
        {
            taskENTER_CRITICAL();
            ResetPid(&m->motor_controller.speed_PID);
            DJIMotorEnable(m);
            taskEXIT_CRITICAL();
        }
        DJIMotorSetRef(m, rpm * RPM_2_ANGLE_PER_SEC);
    }
}

static void PublishStatus(void)
{
    for (uint8_t i = 0u; i < SENTRY_FEED_MOTOR_COUNT; ++i)
    {
        DJIMotorInstance *m = feed_motors[i];
        volatile SentryFeedMotorStatus_s *st = &STATUS.motor[i];
        if (m == NULL)
        {
            st->online = 0u;
            st->enabled = 0u;
            continue;
        }
        const float s = Sign(m);
        st->online = MotorOnline(m);
        st->enabled = m->stop_flag == MOTOR_ENALBED;
        st->ecd = m->measure.ecd;
        st->rpm = s * m->measure.speed_aps / RPM_2_ANGLE_PER_SEC;
        st->total_angle_deg = s * m->measure.total_angle;
        st->output = st->enabled ? m->motor_controller.pre_current_ref : 0.0f;
        st->current = m->measure.real_current;
        st->temperature = m->measure.temperature;
        if (m->feed_cnt != last_feed_cnt[i])
        {
            last_feed_cnt[i] = m->feed_cnt;
            st->feedback_frames++;
        }
    }
}

#endif /* SENTRY_FEED_ENABLED: control helpers */

void SentryFeedSetUsbCommand(uint32_t now_ms, uint8_t enable, uint8_t mode,
                             uint8_t step_request, uint8_t rollers_on,
                             float indexer_rpm, float roller_rpm)
{
#if SENTRY_FEED_ENABLED
    usb_cmd.magic = SENTRY_FEED_CMD_MAGIC;
    usb_cmd.indexer_mode = mode;
    usb_cmd.step_request = step_request;
    usb_cmd.rollers_on = rollers_on ? 1u : 0u;
    usb_cmd.indexer_rpm = isfinite(indexer_rpm) ? indexer_rpm : 0.0f;
    usb_cmd.roller_rpm = isfinite(roller_rpm) ? roller_rpm : 0.0f;
    usb_cmd_enabled = enable ? 1u : 0u;
    usb_cmd_ms = now_ms;
    usb_cmd_seen = 1u;
#else
    (void)now_ms; (void)enable; (void)mode; (void)step_request;
    (void)rollers_on; (void)indexer_rpm; (void)roller_rpm;
#endif
}

void SentryFeedGetRuntimeStatus(uint8_t *flags_out, uint16_t *steps_out,
                                uint8_t *roller_rpm_25_out)
{
    uint8_t flags = 0x80u; /* USB 0x03/0x83 feed control supported */
    uint16_t steps = 0u;
    uint8_t rpm25 = 0u;
#if SENTRY_FEED_ENABLED
    const DJIMotorInstance *idx_m = feed_motors[SENTRY_FEED_INDEXER];
    const DJIMotorInstance *rl = feed_motors[SENTRY_FEED_ROLLER_L];
    const DJIMotorInstance *rr = feed_motors[SENTRY_FEED_ROLLER_R];
    const uint8_t rollers_on =
        (rl != NULL && rl->stop_flag == MOTOR_ENALBED) ||
        (rr != NULL && rr->stop_flag == MOTOR_ENALBED);
    const uint8_t indexer_on = idx_m != NULL && idx_m->stop_flag == MOTOR_ENALBED;
    if (active)
        flags |= 0x01u;
    if (rollers_on)
        flags |= 0x02u;
    if (indexer_on)
        flags |= 0x04u;
    if (stall_latched)
        flags |= 0x08u;
    flags |= (uint8_t)((indexer_mode & 0x03u) << 4);
    steps = (uint16_t)(STATUS.steps_done & 0xffffu);
    float sum_rpm = 0.0f;
    uint8_t cnt = 0u;
    if (rl != NULL && MotorOnline(rl))
    {
        sum_rpm += fabsf(rl->measure.speed_aps) / RPM_2_ANGLE_PER_SEC;
        cnt++;
    }
    if (rr != NULL && MotorOnline(rr))
    {
        sum_rpm += fabsf(rr->measure.speed_aps) / RPM_2_ANGLE_PER_SEC;
        cnt++;
    }
    if (cnt > 0u)
    {
        const float scaled = (sum_rpm / (float)cnt) / 25.0f;
        rpm25 = scaled >= 255.0f ? 255u : (uint8_t)lroundf(scaled);
    }
#endif
    if (flags_out != NULL)
        *flags_out = flags;
    if (steps_out != NULL)
        *steps_out = steps;
    if (roller_rpm_25_out != NULL)
        *roller_rpm_25_out = rpm25;
}

void SentryFeedTask(uint32_t now_ms)
{
#if SENTRY_FEED_ENABLED
    FetchCommand();
    const uint8_t jlink_fresh = CommandFresh(now_ms);
    const uint8_t usb_fresh = !jlink_fresh && usb_cmd_seen && usb_cmd_enabled &&
                              (now_ms - usb_cmd_ms) <= SENTRY_FEED_CMD_TIMEOUT_MS;
    if (!jlink_fresh && !usb_fresh)
    {
        if (active)
            LOGINFO("[feed] command stale; feed motors stopped");
        active = 0u;
        StopAll();
    }
    else
    {
        const SentryFeedCommand_s cmd_copy = jlink_fresh ? CMD : usb_cmd;
        active = 1u;
        UpdateIndexer(now_ms, &cmd_copy);
        UpdateRollers(&cmd_copy);
    }
    STATUS.command_active = active;
    PublishStatus();
#else
    (void)now_ms;
#endif
    FlushStatus();
}

#else

void SentryFeedInit(SentryFeedRxIdTakenFn rx_id_taken) { (void)rx_id_taken; }
void SentryFeedTask(uint32_t now_ms) { (void)now_ms; }
void SentryFeedSetUsbCommand(uint32_t now_ms, uint8_t enable, uint8_t mode,
                             uint8_t step_request, uint8_t rollers_on,
                             float indexer_rpm, float roller_rpm)
{
    (void)now_ms; (void)enable; (void)mode; (void)step_request;
    (void)rollers_on; (void)indexer_rpm; (void)roller_rpm;
}
void SentryFeedGetRuntimeStatus(uint8_t *flags_out, uint16_t *steps_out,
                                uint8_t *roller_rpm_25_out)
{
    if (flags_out != NULL) *flags_out = 0u;
    if (steps_out != NULL) *steps_out = 0u;
    if (roller_rpm_25_out != NULL) *roller_rpm_25_out = 0u;
}

#endif

uint8_t SentryFeedOnlineBitmap(void)
{
    uint8_t bitmap = 0u;
    for (uint8_t i = 0u; i < SENTRY_FEED_MOTOR_COUNT; ++i)
    {
        if (feed_motors[i] == NULL)
            continue;
        bitmap |= (uint8_t)(1u << (4u + i));
        if (MotorOnline(feed_motors[i]))
            bitmap |= (uint8_t)(1u << i);
    }
    return bitmap;
}
