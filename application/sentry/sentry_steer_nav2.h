#ifndef SENTRY_STEER_NAV2_H
#define SENTRY_STEER_NAV2_H

#include "sentry_vision_protocol.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define SENTRY_STEER_NAV2_MOTOR_COUNT 4u
#define REFEREE_TELEMETRY_TYPE 0x84u
#define REFEREE_TELEMETRY_SIZE 29u

#define NAV2_COMMAND_ENABLE_FLAG 0x01u
#define NAV2_COMMAND_WORLD_FRAME_FLAG 0x02u
#define NAV2_COMMAND_POWER_BOOST_FLAG 0x04u
#define NAV2_COMMAND_SPIN_PRIORITY_FLAG 0x08u

/** Never spend buffer energy based on an offline or disabled command. */
static inline bool SentryBoostAllowed(uint8_t flags, bool referee_online)
{
    const uint8_t required = NAV2_COMMAND_ENABLE_FLAG | NAV2_COMMAND_POWER_BOOST_FLAG;
    return referee_online && (flags & required) == required;
}

typedef struct
{
    uint32_t start_ms, settle_ms;
    bool active, settling, disable_pending;
} SentryDriveBrake_s;

/** Every module must be near rest, including reverse-mounted drives. */
static inline bool SentryWheelsSettled(const int16_t rpm[SENTRY_STEER_NAV2_MOTOR_COUNT],
                                        int16_t threshold)
{
    for (unsigned i = 0; i < SENTRY_STEER_NAV2_MOTOR_COUNT; ++i)
        if (rpm[i] < -threshold || rpm[i] > threshold)
            return false;
    return true;
}

/** Called only on a healthy drivetrain. A lost enable latches the stop until
 * all wheels settle continuously or the brake safety deadline expires. */
static inline void SentryUpdateDriveBrake(SentryDriveBrake_s *brake, uint32_t now_ms,
                                          bool was_moving, bool enabled, bool settled,
                                          uint32_t settle_ms, uint32_t max_ms)
{
    if (was_moving)
        *brake = (SentryDriveBrake_s){.start_ms = now_ms, .active = true};
    if (!brake->active)
        return;
    brake->disable_pending |= !enabled;
    if (settled && !brake->settling)
        brake->settle_ms = now_ms;
    brake->settling = settled;
    if (now_ms - brake->start_ms >= max_ms ||
        (settled && now_ms - brake->settle_ms >= settle_ms))
        brake->active = false;
}

typedef struct
{
    float gyro[3];
    uint32_t changed_ms;
    bool seen;
} SentryGyroWatchdog_s;

/** A failed BMI088 read can leave the previous rate integrating into new yaw messages. */
static inline bool SentryGyroFresh(SentryGyroWatchdog_s *watch, const float gyro[3],
                                    uint32_t now_ms, uint32_t timeout_ms)
{
    if (!isfinite(gyro[0]) || !isfinite(gyro[1]) || !isfinite(gyro[2]))
        return false;
    if (!watch->seen || gyro[0] != watch->gyro[0] || gyro[1] != watch->gyro[1] ||
        gyro[2] != watch->gyro[2])
    {
        for (unsigned i = 0; i < 3; ++i)
            watch->gyro[i] = gyro[i];
        watch->changed_ms = now_ms;
        watch->seen = true;
    }
    return now_ms - watch->changed_ms <= timeout_ms;
}

typedef struct
{
    uint8_t referee_online, ins_online, power_limit_active, game_progress, robot_id;
    uint16_t stage_remain_time_s, current_hp, max_hp, chassis_power_limit_w, chassis_power_dw;
    uint8_t buffer_energy_j, hurt_event, hurt_counter;
    uint16_t barrel_heat, barrel_heat_limit;
    int16_t mcu_yaw_cdeg;
} SentryRefereeTelemetry_s;

/** Encode the fixed little-endian referee and INS payload including CCITT-FALSE CRC. */
static inline void SentryEncodeRefereeFrame(uint8_t frame[REFEREE_TELEMETRY_SIZE], uint16_t seq,
                                            const SentryRefereeTelemetry_s *data)
{
    frame[0] = 0xa5;
    frame[1] = 0x5a;
    frame[2] = 1;
    frame[3] = REFEREE_TELEMETRY_TYPE;
    SentryVisionWriteU16(frame + 4, seq);
    frame[6] = (data->referee_online ? 1u : 0u) | (data->ins_online ? 2u : 0u) |
               (data->power_limit_active ? 4u : 0u) | (data->robot_id >= 100 ? 8u : 0u) |
               (data->game_progress << 4);
    frame[7] = data->robot_id;
    SentryVisionWriteU16(frame + 8, data->stage_remain_time_s);
    SentryVisionWriteU16(frame + 10, data->current_hp);
    SentryVisionWriteU16(frame + 12, data->max_hp);
    SentryVisionWriteU16(frame + 14, data->chassis_power_limit_w);
    SentryVisionWriteU16(frame + 16, data->chassis_power_dw);
    frame[18] = data->buffer_energy_j;
    frame[19] = data->hurt_event;
    frame[20] = data->hurt_counter;
    SentryVisionWriteU16(frame + 21, data->barrel_heat);
    SentryVisionWriteU16(frame + 23, data->barrel_heat_limit);
    SentryVisionWriteU16(frame + 25, (uint16_t)data->mcu_yaw_cdeg);
    SentryVisionWriteU16(frame + 27, SentryNavCrc(frame, 27));
}

/**
 * @brief Runtime state of the USB Nav2 swerve controller.
 *
 * Command units follow the wire protocol: mm/s for translation and mrad/s
 * for yaw rate. Motor order is LF, RF, LR, RR.
 */
typedef struct
{
    int16_t command_vx_mm_s;
    int16_t command_vy_mm_s;
    int16_t command_wz_mrad_s;
    int16_t drive_target_rpm[SENTRY_STEER_NAV2_MOTOR_COUNT];
    uint16_t current_ecd[SENTRY_STEER_NAV2_MOTOR_COUNT];
    uint16_t target_ecd[SENTRY_STEER_NAV2_MOTOR_COUNT];
    int16_t error_ecd[SENTRY_STEER_NAV2_MOTOR_COUNT];
    uint8_t steer_online_bitmap;
    uint8_t drive_online_bitmap;
    uint8_t aligned_bitmap;
    uint8_t control_enabled;
} SentrySteerNav2State_s;

/**
 * @brief Snapshot published for the RTT dashboard.
 *
 * Motor order is LF, RF, LR, RR. Angles and angular speeds use degrees,
 * drive speeds use logical motor RPM, and current values use DJI raw units.
 */
typedef struct
{
    int16_t command_vx_mm_s;
    int16_t command_vy_mm_s;
    int16_t command_wz_mrad_s;
    float drive_target_rpm[SENTRY_STEER_NAV2_MOTOR_COUNT];
    float drive_actual_rpm[SENTRY_STEER_NAV2_MOTOR_COUNT];
    uint16_t steer_target_ecd[SENTRY_STEER_NAV2_MOTOR_COUNT];
    uint16_t steer_actual_ecd[SENTRY_STEER_NAV2_MOTOR_COUNT];
    int16_t steer_error_ecd[SENTRY_STEER_NAV2_MOTOR_COUNT];
    float steer_target_angle_deg[SENTRY_STEER_NAV2_MOTOR_COUNT];
    float steer_actual_angle_deg[SENTRY_STEER_NAV2_MOTOR_COUNT];
    float steer_target_speed_deg_s[SENTRY_STEER_NAV2_MOTOR_COUNT];
    float steer_actual_speed_deg_s[SENTRY_STEER_NAV2_MOTOR_COUNT];
    int16_t steer_output[SENTRY_STEER_NAV2_MOTOR_COUNT];
    int16_t steer_current[SENTRY_STEER_NAV2_MOTOR_COUNT];
    int16_t drive_output[SENTRY_STEER_NAV2_MOTOR_COUNT];
    int16_t drive_current[SENTRY_STEER_NAV2_MOTOR_COUNT];
    uint16_t drive_scale_permille;
    uint8_t steer_online_bitmap;
    uint8_t drive_online_bitmap;
    uint8_t aligned_bitmap;
    uint8_t flip_bitmap;
    uint8_t control_enabled;
    uint8_t command_fresh;
    float head_yaw_target_deg;
    float head_yaw_actual_deg;
    float head_yaw_target_speed_deg_s;
    float head_yaw_actual_speed_deg_s;
    uint16_t head_yaw_encoder_raw;
    uint8_t head_yaw_online;
    uint8_t head_yaw_active;
    uint8_t head_yaw_left_limit;
    uint8_t head_yaw_right_limit;
} SentrySteerNav2Telemetry_s;

extern volatile SentrySteerNav2State_s sentry_steer_nav2_state;

/** Register the four steering motors, four drive motors, and USB command link. */
void SentrySteerNav2Init(void);

/** Decode current motion command, apply swerve kinematics, and enforce safety. */
void SentrySteerNav2Task(void);

#endif // SENTRY_STEER_NAV2_H
