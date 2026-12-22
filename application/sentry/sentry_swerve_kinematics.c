#include "sentry_swerve_kinematics.h"

#include <math.h>
#include <stddef.h>

static const float module_x_mm[SENTRY_SWERVE_MODULE_COUNT] = {150.0f, -150.0f, 150.0f, -150.0f};
static const float module_y_mm[SENTRY_SWERVE_MODULE_COUNT] = {-175.0f, -175.0f, 175.0f, 175.0f};

SentrySwerveTwist_s SentrySwerveRotate(SentrySwerveTwist_s twist, float angle_rad)
{
    const float c = cosf(angle_rad), s = sinf(angle_rad);
    return (SentrySwerveTwist_s){c * twist.vx_mm_s - s * twist.vy_mm_s,
                                 s * twist.vx_mm_s + c * twist.vy_mm_s, twist.wz_rad_s};
}

bool SentrySwerveForwardKinematics(const SentrySwerveWheelVelocity_s wheels[SENTRY_SWERVE_MODULE_COUNT],
                                  SentrySwerveTwist_s *body)
{
    if (body == NULL)
        return false;
    *body = (SentrySwerveTwist_s){0};
    if (wheels == NULL)
        return false;

    /* The module positions sum to zero, so the least-squares normal matrix is diagonal. */
    double sum_vx = 0.0;
    double sum_vy = 0.0;
    double moment = 0.0;
    double sum_radius_sq = 0.0;
    for (size_t i = 0; i < SENTRY_SWERVE_MODULE_COUNT; ++i)
    {
        const double vx = wheels[i].vx_mm_s;
        const double vy = wheels[i].vy_mm_s;
        if (!isfinite(vx) || !isfinite(vy))
            return false;
        const double x = module_x_mm[i];
        const double y = module_y_mm[i];
        sum_vx += vx;
        sum_vy += vy;
        moment += x * vy - y * vx;
        sum_radius_sq += x * x + y * y;
    }
    body->vx_mm_s = (float)(sum_vx / SENTRY_SWERVE_MODULE_COUNT);
    body->vy_mm_s = (float)(sum_vy / SENTRY_SWERVE_MODULE_COUNT);
    body->wz_rad_s = (float)(moment / sum_radius_sq);
    return true;
}

bool SentrySwerveInverseKinematics(SentrySwerveTwist_s command, const SentrySwerveLimits_s *limits,
                                  const float *steer_rad, SentrySwerveTargets_s *targets)
{
    if (!targets)
        return false;
    *targets = (SentrySwerveTargets_s){0};
    if (!limits || !isfinite(command.vx_mm_s) || !isfinite(command.vy_mm_s) ||
        !isfinite(command.wz_rad_s) || !isfinite(limits->max_rpm) || limits->max_rpm <= 0 ||
        !isfinite(limits->rpm_per_mm_s) || limits->rpm_per_mm_s <= 0)
        return false;

    float vx = command.vx_mm_s, vy = command.vy_mm_s, wz = command.wz_rad_s;
    if (limits->world_frame)
    {
        const float theta = limits->yaw_rad + wz * limits->phase_lead_s;
        if (!isfinite(theta))
            return false;
        command = SentrySwerveRotate(command, -theta);
        vx = command.vx_mm_s;
        vy = command.vy_mm_s;
    }

    /* All four lever arms have equal length. The largest cross term
       determines the tightest wheel-speed constraint for any positive scale. */
    const float speed_limit = limits->max_rpm / limits->rpm_per_mm_s;
    const float translation_sq = vx * vx + vy * vy;
    const float radius_sq = module_x_mm[0] * module_x_mm[0] + module_y_mm[0] * module_y_mm[0];
    const float spin_sq = wz * wz * radius_sq;
    float dot = 0.0f;
    for (size_t i = 0; i < SENTRY_SWERVE_MODULE_COUNT; ++i)
    {
        if (steer_rad && !isfinite(steer_rad[i]))
            return false;
        dot = fmaxf(dot, wz * (vy * module_x_mm[i] - vx * module_y_mm[i]));
    }
    const float peak_sq = translation_sq + 2.0f * dot + spin_sq;
    if (!isfinite(peak_sq) || !isfinite(speed_limit) || speed_limit <= 0)
        return false;
    if (peak_sq > speed_limit * speed_limit)
    {
        float scale;
        if (!limits->spin_priority)
        {
            scale = speed_limit / sqrtf(peak_sq);
            wz *= scale;
        }
        else if (spin_sq >= speed_limit * speed_limit)
        {
            wz *= speed_limit / sqrtf(spin_sq);
            scale = 0.0f;
        }
        else
        {
            const float room = speed_limit * speed_limit - spin_sq;
            scale = room / (dot + sqrtf(dot * dot + translation_sq * room));
        }
        vx *= scale;
        vy *= scale;
    }

    for (size_t i = 0; i < SENTRY_SWERVE_MODULE_COUNT; ++i)
    {
        const float sx = -wz * module_y_mm[i], sy = wz * module_x_mm[i];
        const float x = vx + sx, y = vy + sy;
        targets->wheels[i] = (SentrySwerveWheelVelocity_s){x, y};
        const float speed_sq = x * x + y * y;
        if (speed_sq == 0.0f)
            continue;
        const float speed = sqrtf(speed_sq);
        if (limits->spin_priority)
            targets->spin_fraction[i] = fminf(1.0f, fmaxf(0.0f, (sx * x + sy * y) / speed_sq));
        float alignment = 1.0f;
        if (steer_rad)
        {
            const float projection = x * cosf(steer_rad[i]) + y * sinf(steer_rad[i]);
            alignment = fminf(1.0f, fabsf(projection) / speed);
            /* Allow one rounding step at the inclusive 60 degree boundary. */
            if (alignment < 0.5f - 1.0e-7f)
                alignment = 0.0f;
        }
        targets->rpm[i] = alignment * fminf(speed * limits->rpm_per_mm_s, limits->max_rpm);
    }
    return true;
}

typedef struct
{
    double quadratic, linear;
} PowerTerms_s;

static bool ValidLosses(SentrySwerveLosses_s loss)
{
    return isfinite(loss.k0) && loss.k0 >= 0 && isfinite(loss.k1) && loss.k1 >= 0 &&
           isfinite(loss.k2) && loss.k2 >= 0;
}

/* Solve a*x^2 + b*x <= room for nonnegative motoring costs. */
static double AllocateTorque(PowerTerms_s terms, double *room)
{
    const double a = terms.quadratic, b = terms.linear;
    if (a + b <= *room)
    {
        *room -= a + b;
        return 1.0;
    }
    const double root = sqrt(b * b + 4.0 * a * *room);
    const double scale = root + b > 0 ? 2.0 * *room / (root + b) : 0.0;
    *room = 0;
    return scale;
}

bool SentrySwerveAllocatePower(const SentrySwervePowerRequest_s *r, SentrySwervePower_s *power)
{
    if (!power)
        return false;
    *power = (SentrySwervePower_s){0};
    if (!r || !ValidLosses(r->steer_losses) || !ValidLosses(r->drive_losses) ||
        !isfinite(r->limit_w) || r->limit_w < 0 || !isfinite(r->buffer_j) || r->buffer_j < 0)
        return false;

    const float limit = fminf(100.0f, r->limit_w);
    const float energy = fminf(60.0f, r->buffer_j);
    const float reserve = r->boost ? 25.0f : 40.0f;
    float budget = fmaxf(0.0f, limit - 1.5f * fmaxf(0.0f, reserve - energy));
    if (r->boost && limit > 0 && energy > reserve)
        budget += fminf(35.0f, 1.5f * (energy - reserve));
    if (energy < 15.0f)
        budget = fminf(budget, limit * 0.45f * (energy / 15.0f));

    PowerTerms_s steer = {0}, spin = {0}, drive = {0};
    double fixed = 0;
    bool braking[SENTRY_SWERVE_MODULE_COUNT];
    for (size_t i = 0; i < SENTRY_SWERVE_MODULE_COUNT; ++i)
    {
        const double st = r->steer[i].torque_nm, sw = r->steer[i].omega_rad_s;
        const double dt = r->drive[i].torque_nm, dw = r->drive[i].omega_rad_s;
        const double fraction = r->spin_fraction[i];
        if (!isfinite(st) || !isfinite(sw) || !isfinite(dt) || !isfinite(dw) ||
            !isfinite(fraction) || fraction < 0 || fraction > 1)
            return false;
        fixed += r->steer_losses.k0 + r->steer_losses.k2 * sw * sw +
                 r->drive_losses.k0 + r->drive_losses.k2 * dw * dw;
        steer.quadratic += r->steer_losses.k1 * st * st;
        steer.linear += fmax(0.0, st * sw);
        /* Never spend regeneration on another wheel. Charge the full copper
           loss of counter-torque before allocating any acceleration. */
        braking[i] = dt * dw < 0;
        if (braking[i])
        {
            fixed += r->drive_losses.k1 * dt * dt;
            continue;
        }
        const double yaw = dt * fraction, remaining = dt - yaw;
        spin.quadratic += r->drive_losses.k1 * yaw * yaw;
        spin.linear += yaw * dw;
        drive.quadratic += r->drive_losses.k1 * remaining * remaining;
        /* Cross term for (yaw + alpha * remaining)^2. */
        drive.linear += remaining * (dw + 2.0 * r->drive_losses.k1 * yaw);
    }

    power->budget_w = budget;
    double room = fmax(0.0, budget - fixed);
    const double steering = fmax(0.25, AllocateTorque(steer, &room));
    const double steer_w = steering * (steer.linear + steering * steer.quadratic);
    const double drive_room = room;
    const double yaw = steering == 1.0 && room > 0 ? AllocateTorque(spin, &room) : 0;
    const double alpha = yaw == 1.0 ? AllocateTorque(drive, &room) : 0;
    power->steer_scale = (float)steering;
    power->spin_scale = (float)yaw;
    power->alpha = (float)alpha;
    for (size_t i = 0; i < SENTRY_SWERVE_MODULE_COUNT; ++i)
        power->drive_scale[i] = braking[i] ? 1.0f :
            (float)(alpha + (yaw - alpha) * r->spin_fraction[i]);
    power->estimated_w = (float)(fixed + steer_w + drive_room - room);
    return true;
}
