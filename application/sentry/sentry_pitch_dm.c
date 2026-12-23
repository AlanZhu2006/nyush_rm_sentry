#include "sentry_pitch_dm.h"

#include <math.h>
#include <string.h>

#include "bsp_log.h"
#include "dmmotor.h"
#include "robot_def.h"
#include "stm32h7xx.h"

#ifndef SENTRY_PITCH_DM_ENABLED
#define SENTRY_PITCH_DM_ENABLED 0
#endif

#if SENTRY_PITCH_DM_ENABLED

#ifndef SENTRY_PITCH_DM_LIMIT_MARGIN_RAD
#define SENTRY_PITCH_DM_LIMIT_MARGIN_RAD 0.05f
#endif
#ifndef SENTRY_PITCH_DM_VALID_TOLERANCE_RAD
#define SENTRY_PITCH_DM_VALID_TOLERANCE_RAD 0.10f
#endif
#ifndef SENTRY_PITCH_DM_UP_SIGN
#define SENTRY_PITCH_DM_UP_SIGN (-1.0f) /* upward moves toward the upper stop */
#endif
#ifndef SENTRY_PITCH_DM_MAX_RATE_RAD_S
#define SENTRY_PITCH_DM_MAX_RATE_RAD_S 0.6f
#endif
#ifndef SENTRY_PITCH_DM_POSITION_KP
#define SENTRY_PITCH_DM_POSITION_KP 8.0f
#endif
#ifndef SENTRY_PITCH_DM_VEL_FF
#define SENTRY_PITCH_DM_VEL_FF 0.85f
#endif
#ifndef SENTRY_PITCH_DM_MAX_SPEED_RAD_S
#define SENTRY_PITCH_DM_MAX_SPEED_RAD_S 1.0f
#endif
#ifndef SENTRY_PITCH_DM_HOLD_WITHOUT_COMMAND
#define SENTRY_PITCH_DM_HOLD_WITHOUT_COMMAND 1
#endif
#ifndef SENTRY_PITCH_DM_ZERO_RAD
#define SENTRY_PITCH_DM_ZERO_RAD (-0.50f)
#endif
#ifndef SENTRY_PITCH_DM_VISION_MAX_RATE_RAD_S
#define SENTRY_PITCH_DM_VISION_MAX_RATE_RAD_S 2.0f
#endif
#define SENTRY_PITCH_ARM_TIMEOUT_MS 500u
#define SENTRY_PITCH_ARM_MIN_FEEDBACK 5u
#define SENTRY_PITCH_RETRY_MS 1000u
#define SENTRY_PITCH_LIMIT_FLAG_RAD 0.01f

/* The hard stops are DaMiao positions: the upper stop has the smaller value
 * when SENTRY_PITCH_DM_UP_SIGN is negative. Work in [min, max] internally. */
#define PITCH_STOP_MIN fminf(SENTRY_PITCH_DM_UPPER_STOP_RAD, SENTRY_PITCH_DM_LOWER_STOP_RAD)
#define PITCH_STOP_MAX fmaxf(SENTRY_PITCH_DM_UPPER_STOP_RAD, SENTRY_PITCH_DM_LOWER_STOP_RAD)

_Static_assert(SENTRY_PITCH_DM_LIMIT_MARGIN_RAD > 0.0f, "pitch limit margin must be positive");

#endif

typedef union
{
    SentryPitchStatus_s v;
    uint8_t pad[((sizeof(SentryPitchStatus_s) + 31u) / 32u) * 32u];
} SentryPitchStatusBlock_u;

volatile SentryPitchStatusBlock_u sentry_pitch_status __attribute__((aligned(32)));
#define STATUS (sentry_pitch_status.v)

#if SENTRY_PITCH_DM_ENABLED

static DMMotorInstance *pitch_motor;
static uint8_t state = SENTRY_PITCH_OFF;
static uint8_t fault = SENTRY_PITCH_FAULT_NONE;
static uint8_t last_enabled;
static uint8_t last_vision_active;
static uint32_t arm_start_ms;
static uint32_t arm_rx_count;
static uint32_t retry_after_ms;
static float target_rad;
static float soft_min_rad;
static float soft_max_rad;
static float last_speed_cmd;
static float last_rate_cmd;

static float ClampF(float value, float lo, float hi)
{
    return value < lo ? lo : (value > hi ? hi : value);
}

static void Stop(void)
{
    DMMotorSetRef(pitch_motor, 0.0f);
    DMMotorStop(pitch_motor);
    last_speed_cmd = 0.0f;
}

static void Fail(uint8_t reason, uint32_t now_ms)
{
    Stop();
    if (state != SENTRY_PITCH_FAULT || fault != reason)
        LOGERROR("[pitch] fault %u at %ld mrad, motor stopped",
                 (unsigned int)reason, (long)lroundf(pitch_motor->measure.position * 1000.0f));
    state = SENTRY_PITCH_FAULT;
    fault = reason;
    retry_after_ms = now_ms + SENTRY_PITCH_RETRY_MS;
}

static uint8_t PositionPlausible(float position)
{
    return position >= PITCH_STOP_MIN - SENTRY_PITCH_DM_VALID_TOLERANCE_RAD &&
           position <= PITCH_STOP_MAX + SENTRY_PITCH_DM_VALID_TOLERANCE_RAD;
}

static void Publish(void)
{
    const float position = pitch_motor != NULL ? pitch_motor->measure.position : 0.0f;
    const float upper_soft = SENTRY_PITCH_DM_UP_SIGN < 0.0f ? soft_min_rad : soft_max_rad;
    const float lower_soft = SENTRY_PITCH_DM_UP_SIGN < 0.0f ? soft_max_rad : soft_min_rad;
    STATUS.magic = SENTRY_PITCH_STATUS_MAGIC;
    STATUS.state = state;
    STATUS.fault = fault;
    STATUS.at_upper_limit = SentryPitchAtUpperLimit();
    STATUS.at_lower_limit = SentryPitchAtLowerLimit();
    STATUS.position_rad = position;
    STATUS.target_rad = target_rad;
    STATUS.rate_cmd_rad_s = last_rate_cmd;
    STATUS.speed_cmd_rad_s = last_speed_cmd;
    STATUS.soft_upper_rad = upper_soft;
    STATUS.soft_lower_rad = lower_soft;
    STATUS.feedback_count = pitch_motor != NULL ? pitch_motor->rx_count : 0u;
    STATUS.velocity_rad_s = pitch_motor != NULL ? pitch_motor->measure.velocity : 0.0f;
    SCB_CleanDCache_by_Addr((uint32_t *)(void *)&sentry_pitch_status, sizeof(sentry_pitch_status));
}

void SentryPitchInit(SentryPitchRxIdTakenFn rx_id_taken)
{
    memset((void *)&sentry_pitch_status, 0, sizeof(sentry_pitch_status));
    soft_min_rad = PITCH_STOP_MIN + SENTRY_PITCH_DM_LIMIT_MARGIN_RAD;
    soft_max_rad = PITCH_STOP_MAX - SENTRY_PITCH_DM_LIMIT_MARGIN_RAD;

    /* Speed commands go out on 0x200 + ID; a DJI motor answering on that ID
     * on the same bus would collide with them. */
    if (rx_id_taken != NULL &&
        rx_id_taken(&SENTRY_PITCH_DM_CAN_BUS, DM_SPEED_CONTROL_CAN_OFFSET + SENTRY_PITCH_DM_MOTOR_ID))
    {
        state = SENTRY_PITCH_FAULT;
        fault = SENTRY_PITCH_FAULT_CAN_ID;
        LOGERROR("[pitch] CAN ID 0x%03lx is used by another motor; pitch disabled",
                 (unsigned long)(DM_SPEED_CONTROL_CAN_OFFSET + SENTRY_PITCH_DM_MOTOR_ID));
        Publish();
        return;
    }

    Motor_Init_Config_s config = {
        .can_init_config = {
            .can_handle = &SENTRY_PITCH_DM_CAN_BUS,
            .tx_id = SENTRY_PITCH_DM_MOTOR_ID,
            .rx_id = SENTRY_PITCH_DM_MASTER_ID,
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
    pitch_motor = DMMotorInit(&config);
    if (pitch_motor == NULL)
    {
        state = SENTRY_PITCH_FAULT;
        fault = SENTRY_PITCH_FAULT_REGISTER;
        LOGERROR("[pitch] DaMiao registration failed");
        Publish();
        return;
    }
    /* DMMotorInit enables the motor; keep it off until the operator arms it. */
    DMMotorSetControlMode(pitch_motor, DM_MOTOR_CONTROL_SPEED);
    Stop();
    state = SENTRY_PITCH_IDLE;
    LOGINFO("[pitch] DaMiao id=%u registered, soft limits %ld..%ld mrad",
            (unsigned int)SENTRY_PITCH_DM_MOTOR_ID, (long)lroundf(soft_min_rad * 1000.0f),
            (long)lroundf(soft_max_rad * 1000.0f));
    Publish();
}

void SentryPitchUpdate(uint32_t now_ms, float dt_s, uint8_t enabled, int16_t rate_mrad_s)
{
    if (pitch_motor == NULL)
        return;

    const uint8_t rising = enabled && !last_enabled;
    last_enabled = enabled;
    const float rate = enabled ? ClampF((float)rate_mrad_s * 0.001f, -SENTRY_PITCH_DM_MAX_RATE_RAD_S,
                                        SENTRY_PITCH_DM_MAX_RATE_RAD_S)
                               : 0.0f;
    last_rate_cmd = rate;
    const float position = pitch_motor->measure.position;

    switch ((SentryPitchState_e)state)
    {
    case SENTRY_PITCH_FAULT:
        /* An ID clash or failed registration never clears. Others clear when the
         * operator sends a new head command after the retry delay. */
        if (fault == SENTRY_PITCH_FAULT_CAN_ID || fault == SENTRY_PITCH_FAULT_REGISTER)
            break;
        if (!(rising && (int32_t)(now_ms - retry_after_ms) >= 0))
            break;
        __attribute__((fallthrough)); /* re-arm */
    case SENTRY_PITCH_IDLE:
        if (!enabled)
            break;
        state = SENTRY_PITCH_ARMING;
        fault = SENTRY_PITCH_FAULT_NONE;
        arm_start_ms = now_ms;
        arm_rx_count = pitch_motor->rx_count;
        ++STATUS.arm_count;
        DMMotorSetRef(pitch_motor, 0.0f);
        DMMotorEnable(pitch_motor);
        break;

    case SENTRY_PITCH_ARMING:
        if (!enabled && !SENTRY_PITCH_DM_HOLD_WITHOUT_COMMAND)
        {
            Stop();
            state = SENTRY_PITCH_IDLE;
            break;
        }
        DMMotorSetRef(pitch_motor, 0.0f);
        if (pitch_motor->rx_count - arm_rx_count >= SENTRY_PITCH_ARM_MIN_FEEDBACK &&
            DMMotorIsEnabled(pitch_motor))
        {
            if (!PositionPlausible(position))
            {
                Fail(SENTRY_PITCH_FAULT_OUT_OF_RANGE, now_ms);
                break;
            }
            target_rad = ClampF(position, soft_min_rad, soft_max_rad);
            state = SENTRY_PITCH_ACTIVE;
            LOGINFO("[pitch] active at %ld mrad", (long)lroundf(position * 1000.0f));
        }
        else if (now_ms - arm_start_ms > SENTRY_PITCH_ARM_TIMEOUT_MS)
        {
            Fail(SENTRY_PITCH_FAULT_NO_FEEDBACK, now_ms);
        }
        break;

    case SENTRY_PITCH_ACTIVE:
    {
        if (!DMMotorIsOnline(pitch_motor) || !DMMotorIsEnabled(pitch_motor))
        {
            Fail(SENTRY_PITCH_FAULT_LOST, now_ms);
            break;
        }
        if (!PositionPlausible(position))
        {
            Fail(SENTRY_PITCH_FAULT_OUT_OF_RANGE, now_ms);
            break;
        }
        if (!enabled && !SENTRY_PITCH_DM_HOLD_WITHOUT_COMMAND)
        {
            Stop();
            state = SENTRY_PITCH_IDLE;
            break;
        }

        const float clamped_dt = ClampF(dt_s, 0.0f, 0.05f);
        /* On EVERY transition away from vision tracking (idle OR manual takeover),
           re-anchor target_rad to current measured angle for bumpless gravity hold. */
        if (last_vision_active)
        {
            target_rad = ClampF(position, soft_min_rad, soft_max_rad);
            last_rate_cmd = 0.0f;
            last_vision_active = 0u;
        }
        const float prev_target = target_rad;
        const float step = SENTRY_PITCH_DM_UP_SIGN * rate * clamped_dt;
        target_rad = ClampF(target_rad + step, soft_min_rad, soft_max_rad);
        const float target_vel = (clamped_dt > 1e-4f) ? ((target_rad - prev_target) / clamped_dt) : 0.0f;

        float speed = ClampF(SENTRY_PITCH_DM_POSITION_KP * (target_rad - position) +
                                 SENTRY_PITCH_DM_VEL_FF * target_vel,
                             -SENTRY_PITCH_DM_MAX_SPEED_RAD_S, SENTRY_PITCH_DM_MAX_SPEED_RAD_S);
        /* Independent of the target: never push further out past a soft limit. */
        if ((position <= soft_min_rad && speed < 0.0f) || (position >= soft_max_rad && speed > 0.0f))
            speed = 0.0f;
        last_speed_cmd = speed;
        DMMotorSetRef(pitch_motor, speed);
        break;
    }

    case SENTRY_PITCH_OFF:
    default:
        break;
    }

    Publish();
}

void SentryPitchUpdateVision(uint32_t now_ms, float dt_s, uint8_t active,
                             float sp_pitch_rad, float sp_pitch_vel_rad_s)
{
    if (pitch_motor == NULL)
        return;

    const uint8_t rising = active && !last_enabled;
    const uint8_t falling = !active && last_enabled;
    last_enabled = active;
    last_vision_active = active;
    const float position = pitch_motor->measure.position;

    switch (state)
    {
    case SENTRY_PITCH_IDLE:
        if (!active)
            break;
        DMMotorEnable(pitch_motor);
        DMMotorSetRef(pitch_motor, 0.0f);
        last_speed_cmd = 0.0f;
        last_rate_cmd = 0.0f;
        arm_start_ms = now_ms;
        arm_rx_count = pitch_motor->rx_count;
        STATUS.arm_count += 1u;
        state = SENTRY_PITCH_ARMING;
        break;

    case SENTRY_PITCH_ARMING:
        if (!active)
        {
            Stop();
            state = SENTRY_PITCH_IDLE;
            break;
        }
        DMMotorEnable(pitch_motor);
        DMMotorSetRef(pitch_motor, 0.0f);
        if (DMMotorIsOnline(pitch_motor) && DMMotorIsEnabled(pitch_motor) &&
            (pitch_motor->rx_count - arm_rx_count) >= SENTRY_PITCH_ARM_MIN_FEEDBACK)
        {
            if (!PositionPlausible(position))
            {
                Fail(SENTRY_PITCH_FAULT_OUT_OF_RANGE, now_ms);
                break;
            }
            target_rad = ClampF(position, soft_min_rad, soft_max_rad);
            state = SENTRY_PITCH_ACTIVE;
            LOGINFO("[pitch] vision armed at %ld mrad (target %ld)",
                    (long)lroundf(position * 1000.0f), (long)lroundf(target_rad * 1000.0f));
        }
        else if ((now_ms - arm_start_ms) > SENTRY_PITCH_ARM_TIMEOUT_MS)
        {
            Fail(SENTRY_PITCH_FAULT_NO_FEEDBACK, now_ms);
        }
        break;

    case SENTRY_PITCH_FAULT:
        Stop();
        /* Permanent CAN-ID clash or registration fault can NEVER be cleared by vision! */
        if (fault == SENTRY_PITCH_FAULT_CAN_ID || fault == SENTRY_PITCH_FAULT_REGISTER)
            break;
        if (rising && (int32_t)(now_ms - retry_after_ms) >= 0)
        {
            DMMotorEnable(pitch_motor);
            DMMotorSetRef(pitch_motor, 0.0f);
            arm_start_ms = now_ms;
            arm_rx_count = pitch_motor->rx_count;
            STATUS.arm_count += 1u;
            fault = SENTRY_PITCH_FAULT_NONE;
            state = SENTRY_PITCH_ARMING;
        }
        break;

    case SENTRY_PITCH_ACTIVE:
    {
        if (!DMMotorIsOnline(pitch_motor) || !DMMotorIsEnabled(pitch_motor))
        {
            Fail(SENTRY_PITCH_FAULT_LOST, now_ms);
            break;
        }
        if (!PositionPlausible(position))
        {
            Fail(SENTRY_PITCH_FAULT_OUT_OF_RANGE, now_ms);
            break;
        }
        if (!active && !SENTRY_PITCH_DM_HOLD_WITHOUT_COMMAND)
        {
            Stop();
            state = SENTRY_PITCH_IDLE;
            break;
        }

        const float clamped_dt = ClampF(dt_s, 0.0f, 0.05f);
        if (falling)
        {
            target_rad = ClampF(position, soft_min_rad, soft_max_rad);
        }
        const float prev_target = target_rad;
        if (active && isfinite(sp_pitch_rad))
        {
            const float desired_dm = ClampF(
                SENTRY_PITCH_DM_ZERO_RAD + SENTRY_PITCH_DM_UP_SIGN * sp_pitch_rad,
                soft_min_rad, soft_max_rad);
            const float err_dm = desired_dm - target_rad;
            float v_ff_dm = isfinite(sp_pitch_vel_rad_s)
                                ? (SENTRY_PITCH_DM_UP_SIGN * sp_pitch_vel_rad_s)
                                : 0.0f;
            if ((desired_dm <= soft_min_rad && v_ff_dm < 0.0f) ||
                (desired_dm >= soft_max_rad && v_ff_dm > 0.0f))
                v_ff_dm = 0.0f;
            const float abs_p = fabsf(err_dm);
            const float kp_p = abs_p < 0.007f ? 22.0f * (0.25f + 0.75f * (abs_p / 0.007f)) : 22.0f;
            const float rate_dm = ClampF(kp_p * err_dm + v_ff_dm,
                                         -SENTRY_PITCH_DM_VISION_MAX_RATE_RAD_S,
                                         SENTRY_PITCH_DM_VISION_MAX_RATE_RAD_S);
            target_rad = ClampF(target_rad + rate_dm * clamped_dt, soft_min_rad, soft_max_rad);
        }
        const float target_vel = (clamped_dt > 1e-4f) ? ((target_rad - prev_target) / clamped_dt) : 0.0f;
        last_rate_cmd = SENTRY_PITCH_DM_UP_SIGN * target_vel;

        float speed = ClampF(SENTRY_PITCH_DM_POSITION_KP * (target_rad - position) +
                                 SENTRY_PITCH_DM_VEL_FF * target_vel,
                             -SENTRY_PITCH_DM_MAX_SPEED_RAD_S, SENTRY_PITCH_DM_MAX_SPEED_RAD_S);
        if ((position <= soft_min_rad && speed < 0.0f) || (position >= soft_max_rad && speed > 0.0f))
            speed = 0.0f;
        last_speed_cmd = speed;
        DMMotorSetRef(pitch_motor, speed);
        break;
    }

    case SENTRY_PITCH_OFF:
    default:
        break;
    }

    Publish();
}

uint8_t SentryPitchAvailable(void)
{
    return pitch_motor != NULL && state != SENTRY_PITCH_OFF && state != SENTRY_PITCH_FAULT;
}

uint8_t SentryPitchOnline(void)
{
    return pitch_motor != NULL && DMMotorIsOnline(pitch_motor);
}

uint8_t SentryPitchActive(void)
{
    return state == SENTRY_PITCH_ACTIVE;
}

/* Within SENTRY_PITCH_LIMIT_FLAG_RAD of a soft limit, or past it. */
static uint8_t AtLimit(uint8_t upper)
{
    if (pitch_motor == NULL || state != SENTRY_PITCH_ACTIVE)
        return 0u;
    /* Moving "up" changes the position in the direction of SENTRY_PITCH_DM_UP_SIGN. */
    const float outward = upper ? SENTRY_PITCH_DM_UP_SIGN : -SENTRY_PITCH_DM_UP_SIGN;
    const float edge = outward < 0.0f ? soft_min_rad : soft_max_rad;
    return (pitch_motor->measure.position - edge) * outward >= -SENTRY_PITCH_LIMIT_FLAG_RAD;
}

uint8_t SentryPitchAtUpperLimit(void) { return AtLimit(1u); }
uint8_t SentryPitchAtLowerLimit(void) { return AtLimit(0u); }

#else

void SentryPitchInit(SentryPitchRxIdTakenFn rx_id_taken) { (void)rx_id_taken; }
void SentryPitchUpdate(uint32_t now_ms, float dt_s, uint8_t enabled, int16_t rate_mrad_s)
{
    (void)now_ms; (void)dt_s; (void)enabled; (void)rate_mrad_s;
}
void SentryPitchUpdateVision(uint32_t now_ms, float dt_s, uint8_t active,
                             float sp_pitch_rad, float sp_pitch_vel_rad_s)
{
    (void)now_ms; (void)dt_s; (void)active; (void)sp_pitch_rad; (void)sp_pitch_vel_rad_s;
}
uint8_t SentryPitchAvailable(void) { return 0u; }
uint8_t SentryPitchOnline(void) { return 0u; }
uint8_t SentryPitchActive(void) { return 0u; }
uint8_t SentryPitchAtUpperLimit(void) { return 0u; }
uint8_t SentryPitchAtLowerLimit(void) { return 0u; }

#endif

void SentryPitchGetStatus(SentryPitchStatus_s *out)
{
    if (out == NULL)
        return;
    out->magic = STATUS.magic;
    out->state = STATUS.state;
    out->fault = STATUS.fault;
    out->at_upper_limit = STATUS.at_upper_limit;
    out->at_lower_limit = STATUS.at_lower_limit;
    out->position_rad = STATUS.position_rad;
    out->target_rad = STATUS.target_rad;
    out->rate_cmd_rad_s = STATUS.rate_cmd_rad_s;
    out->speed_cmd_rad_s = STATUS.speed_cmd_rad_s;
    out->soft_upper_rad = STATUS.soft_upper_rad;
    out->soft_lower_rad = STATUS.soft_lower_rad;
    out->feedback_count = STATUS.feedback_count;
    out->arm_count = STATUS.arm_count;
    out->velocity_rad_s = STATUS.velocity_rad_s;
}
