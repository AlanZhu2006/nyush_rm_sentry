#ifndef SENTRY_SWERVE_KINEMATICS_H
#define SENTRY_SWERVE_KINEMATICS_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { SENTRY_SWERVE_MODULE_COUNT = 4 };

typedef struct
{
    float vx_mm_s;
    float vy_mm_s;
} SentrySwerveWheelVelocity_s;

typedef struct
{
    float vx_mm_s;
    float vy_mm_s;
    float wz_rad_s;
} SentrySwerveTwist_s;

/** Rotate translation CCW, preserving the yaw rate. */
SentrySwerveTwist_s SentrySwerveRotate(SentrySwerveTwist_s twist, float angle_rad);

typedef struct
{
    float rpm_per_mm_s;
    float max_rpm;
    bool spin_priority;
    bool world_frame;
    float yaw_rad;
    float phase_lead_s;
} SentrySwerveLimits_s;

typedef struct
{
    SentrySwerveWheelVelocity_s wheels[SENTRY_SWERVE_MODULE_COUNT];
    float rpm[SENTRY_SWERVE_MODULE_COUNT];
    float spin_fraction[SENTRY_SWERVE_MODULE_COUNT];
} SentrySwerveTargets_s;

/** Saturated body-frame wheel vectors and unsigned drive RPM in encoder order.
 * Optional measured steering angles are CCW from +X. RPM includes cosine
 * attenuation after selecting the nearest reversible wheel direction. */
bool SentrySwerveInverseKinematics(SentrySwerveTwist_s command, const SentrySwerveLimits_s *limits,
                                  const float *steer_rad, SentrySwerveTargets_s *targets);

typedef struct
{
    float k0, k1, k2; /* W, W/(Nm)^2, W/(rad/s)^2 */
} SentrySwerveLosses_s;

typedef struct
{
    float torque_nm;
    float omega_rad_s;
} SentrySwerveMotor_s;

typedef struct
{
    SentrySwerveLosses_s steer_losses, drive_losses;
    SentrySwerveMotor_s steer[SENTRY_SWERVE_MODULE_COUNT];
    SentrySwerveMotor_s drive[SENTRY_SWERVE_MODULE_COUNT];
    float spin_fraction[SENTRY_SWERVE_MODULE_COUNT]; /* zero for balanced allocation */
    float limit_w;
    float buffer_j;
    bool boost; /* authorized only with fresh referee data */
} SentrySwervePowerRequest_s;

typedef struct
{
    float budget_w;
    float estimated_w;
    float steer_scale;
    float spin_scale;
    float alpha; /* common scale of the remaining drive demand */
    float drive_scale[SENTRY_SWERVE_MODULE_COUNT];
} SentrySwervePower_s;

/** Allocate signed shaft demands. Braking and a steering reserve take priority
 * even when estimated_w exceeds budget_w. Invalid inputs return false and stop. */
bool SentrySwerveAllocatePower(const SentrySwervePowerRequest_s *request, SentrySwervePower_s *power);

/**
 * Estimate body velocity from measured wheel velocities in LF, RF, LR, RR order.
 * Both use +X forward and +Y left. Positive yaw is counterclockwise.
 * Invalid input returns false and clears the output when provided.
 */
bool SentrySwerveForwardKinematics(const SentrySwerveWheelVelocity_s wheels[SENTRY_SWERVE_MODULE_COUNT],
                                  SentrySwerveTwist_s *body);

#ifdef __cplusplus
}
#endif

#endif
