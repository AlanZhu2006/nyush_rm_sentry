#include "sentry_swerve_kinematics.h"
#include "sentry_steer_nav2.h"
#include "../../application/robot_configs/robot_sentry_swerve.h"
#include "../../modules/general_def.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;
static unsigned failures;

static void Check(bool ok, const char *name)
{
    ++checks;
    if (!ok)
    {
        fprintf(stderr, "FAIL %s\n", name);
        ++failures;
    }
}

static bool Matches(SentrySwerveTwist_s actual, float vx, float vy, float wz)
{
    return fabsf(actual.vx_mm_s - vx) < 1e-3f &&
           fabsf(actual.vy_mm_s - vy) < 1e-3f &&
           fabsf(actual.wz_rad_s - wz) < 1e-3f;
}

static void TestWheelOdometry(void)
{
    SentrySwerveWheelVelocity_s wheels[SENTRY_SWERVE_MODULE_COUNT];
    const SentrySwerveWheelVelocity_s translations[] = {
        {0, 0}, {200, 0}, {-200, 0}, {0, 100}, {0, -100}, {120, -30}
    };
    SentrySwerveTwist_s body;
    for (size_t i = 0; i < sizeof(translations) / sizeof(translations[0]); ++i)
    {
        for (size_t j = 0; j < SENTRY_SWERVE_MODULE_COUNT; ++j)
            wheels[j] = translations[i];
        Check(SentrySwerveForwardKinematics(wheels, &body) &&
              Matches(body, translations[i].vx_mm_s, translations[i].vy_mm_s, 0),
              "uniform wheel measurements");
    }

    const SentrySwerveWheelVelocity_s arc[] = {
        {117.5f, -5}, {117.5f, -35}, {82.5f, -5}, {82.5f, -35}
    };
    Check(SentrySwerveForwardKinematics(arc, &body) && Matches(body, 100, -20, 0.1f),
          "measured arc in encoder order");
    for (size_t i = 0; i < SENTRY_SWERVE_MODULE_COUNT; ++i)
    {
        wheels[i].vx_mm_s = -arc[i].vx_mm_s;
        wheels[i].vy_mm_s = -arc[i].vy_mm_s;
    }
    Check(SentrySwerveForwardKinematics(wheels, &body) && Matches(body, -100, 20, -0.1f),
          "reverse traversal");
    wheels[3].vy_mm_s = NAN;
    Check(!SentrySwerveForwardKinematics(wheels, &body) && Matches(body, 0, 0, 0),
          "invalid last wheel clears previous estimate");
    wheels[0].vx_mm_s = INFINITY;
    Check(!SentrySwerveForwardKinematics(wheels, &body), "infinite wheel feedback");
    Check(!SentrySwerveForwardKinematics(NULL, &body) && Matches(body, 0, 0, 0),
          "missing measurements");
    Check(!SentrySwerveForwardKinematics(arc, NULL), "missing output");
}

static void TestInverse(void)
{
    const float pi = 3.14159265f;
    SentrySwerveLimits_s config = {.rpm_per_mm_s = 19 / (2 * pi), .max_rpm = 7500};
    SentrySwerveTargets_s targets;
    SentrySwerveTwist_s body;
    for (int x = -3; x <= 3; ++x)
        for (int y = -3; y <= 3; ++y)
            for (int z = -3; z <= 3; ++z)
            {
                SentrySwerveTwist_s cmd = {x * 350, y * 350, z};
                Check(SentrySwerveInverseKinematics(cmd, &config, NULL, &targets) &&
                      SentrySwerveForwardKinematics(targets.wheels, &body) &&
                      Matches(body, cmd.vx_mm_s, cmd.vy_mm_s, cmd.wz_rad_s), "IK to FK");
            }
    SentrySwerveTwist_s cmd = {0, 0, 2};
    Check(SentrySwerveInverseKinematics(cmd, &config, NULL, &targets) &&
          targets.wheels[0].vx_mm_s == 350 && targets.wheels[0].vy_mm_s == 300 &&
          targets.wheels[1].vx_mm_s == 350 && targets.wheels[1].vy_mm_s == -300 &&
          targets.wheels[2].vx_mm_s == -350 && targets.wheels[2].vy_mm_s == 300 &&
          targets.wheels[3].vx_mm_s == -350 && targets.wheels[3].vy_mm_s == -300,
          "pure spin physical geometry");

    cmd.vx_mm_s = 1000;
    config.world_frame = true;
    config.yaw_rad = pi / 2 - 0.02f;
    config.phase_lead_s = 0.01f;
    Check(SentrySwerveInverseKinematics(cmd, &config, NULL, &targets) &&
          SentrySwerveForwardKinematics(targets.wheels, &body) &&
          Matches(body, 0, -1000, 2), "world projection plus phase lead");
    const float angle = config.yaw_rad + cmd.wz_rad_s * config.phase_lead_s;
    const SentrySwerveTwist_s world = SentrySwerveRotate(body, angle);
    Check(Matches(world, 1000, 0, 2) && Matches(SentrySwerveRotate(world, -angle), 0, -1000, 2),
          "ramp survives both frame switches including phase lead");
    config.world_frame = false;
    cmd.wz_rad_s = 0;
    const float angles[] = {pi, -pi/3, pi/3 + 0.001f, pi/4};
    const float align[] = {1, 0.5f, 0, 0.70710678f};
    Check(SentrySwerveInverseKinematics(cmd, &config, angles, &targets), "misalignment input");
    for (int i = 0; i < 4; ++i)
        Check(fabsf(targets.rpm[i] - 1000 * config.rpm_per_mm_s * align[i]) < 0.001f,
              "reversible per-module cosine cutoff");

    for (int priority = 0; priority < 2; ++priority)
    {
        config.spin_priority = priority;
        cmd = (SentrySwerveTwist_s){2000, 0, 4};
        Check(SentrySwerveInverseKinematics(cmd, &config, NULL, &targets) &&
              SentrySwerveForwardKinematics(targets.wheels, &body), "combined saturation");
        Check(fabsf(targets.rpm[0] - 7500) < 0.002f, "tight wheel bound");
        Check(body.vx_mm_s < 2000 && body.vx_mm_s > 0 &&
              (priority ? fabsf(body.wz_rad_s - 4) < 1e-5f :
               fabsf(body.vx_mm_s - body.wz_rad_s * 500) < 0.001f), "yaw priority vs ICR");
    }
    cmd.wz_rad_s = -20;
    Check(SentrySwerveInverseKinematics(cmd, &config, NULL, &targets) &&
          SentrySwerveForwardKinematics(targets.wheels, &body) && body.vx_mm_s == 0 &&
          body.wz_rad_s < 0 && fabsf(targets.rpm[3] - 7500) < 0.002f, "spin alone exceeds cap");
    cmd.vy_mm_s = NAN;
    Check(!SentrySwerveInverseKinematics(cmd, &config, NULL, &targets) && targets.rpm[0] == 0,
          "nonfinite command rejected");
}

static double MotorPower(SentrySwerveMotor_s motor, SentrySwerveLosses_s loss, double scale)
{
    const double torque = motor.torque_nm * scale, omega = motor.omega_rad_s;
    return loss.k0 + fmax(0, torque * omega) + loss.k1 * torque * torque + loss.k2 * omega * omega;
}

static void TestBrakeAndSensors(void)
{
    const uint32_t settle = CHASSIS_STEER_NAV2_DRIVE_BRAKE_SETTLE_MS;
    const uint32_t ceiling = CHASSIS_STEER_NAV2_DRIVE_BRAKE_MAX_MS;
    const int16_t threshold = CHASSIS_STEER_NAV2_DRIVE_BRAKE_SETTLE_RPM;
    int16_t rpm[] = {100, -100, 0, -7200};
    Check(!SentryWheelsSettled(rpm, threshold), "one fast reverse wheel keeps brakes active");
    rpm[3] = 151;
    Check(!SentryWheelsSettled(rpm, threshold), "one fast forward wheel keeps brakes active");
    rpm[3] = 100;
    Check(SentryWheelsSettled(rpm, threshold), "all wheels within inclusive 100 RPM threshold");
    SentryDriveBrake_s brake = {0};
    SentryUpdateDriveBrake(&brake, 0, false, false, false, settle, ceiling);
    Check(!brake.active, "never energize at startup");
    SentryUpdateDriveBrake(&brake, 10, true, false, false, settle, ceiling);
    Check(brake.active && brake.disable_pending, "timeout arms brake before disable");
    SentryUpdateDriveBrake(&brake, 810, false, true, false, settle, ceiling);
    Check(brake.active && brake.disable_pending, "brief reconnect cannot interrupt braking");
    SentryUpdateDriveBrake(&brake, 820, false, true, true, settle, ceiling);
    SentryUpdateDriveBrake(&brake, 830, false, true, false, settle, ceiling);
    SentryUpdateDriveBrake(&brake, 860, false, true, true, settle, ceiling);
    Check(brake.active, "speed rebound resets settling interval");
    SentryUpdateDriveBrake(&brake, 860 + settle, false, true, true, settle, ceiling);
    Check(!brake.active && brake.disable_pending, "settled after timeout permits disable");
    SentryUpdateDriveBrake(&brake, UINT32_MAX - 9, true, true, false, settle, ceiling);
    SentryUpdateDriveBrake(&brake, 1489, false, true, false, settle, ceiling);
    Check(brake.active && !brake.disable_pending, "enabled zero holds through tick wrap");
    SentryUpdateDriveBrake(&brake, 1490, false, true, false, settle, ceiling);
    Check(!brake.active, "1500 ms safety ceiling");

    SentryGyroWatchdog_s watch = {0};
    float gyro[] = {0, 0, 1.5f};
    const uint32_t timeout = SENTRY_STEER_NAV2_INS_TIMEOUT_MS;
    Check(SentryGyroFresh(&watch, gyro, 0, timeout) && SentryGyroFresh(&watch, gyro, 5, timeout) &&
          !SentryGyroFresh(&watch, gyro, timeout + 1, timeout), "repeated nonzero gyro expires");
    gyro[0] = 0.001f;
    Check(SentryGyroFresh(&watch, gyro, timeout + 2, timeout), "gyro sample change recovers");
    gyro[1] = NAN;
    Check(!SentryGyroFresh(&watch, gyro, timeout + 3, timeout), "invalid gyro rejected");
}

static void TestSafetyReserve(void)
{
    SentrySwervePowerRequest_s r = {
        .steer_losses = SENTRY_STEER_LOSSES, .drive_losses = SENTRY_DRIVE_LOSSES,
        .limit_w = 100, .buffer_j = 60,
    };
    SentrySwervePower_s p;
    for (int i = 0; i < 4; ++i)
    {
        const float direction = i % 2 ? -1.0f : 1.0f;
        r.drive[i] = (SentrySwerveMotor_s){-direction * 12000 * SENTRY_DRIVE_NM_PER_UNIT,
                                           direction * 7500 * RPM_2_RAD_PER_SEC};
        r.steer[i] = (SentrySwerveMotor_s){0.5f, 2};
        r.spin_fraction[i] = i * 0.25f;
    }
    Check(SentrySwerveAllocatePower(&r, &p) && p.estimated_w > 100, "brake losses reported");
    for (int i = 0; i < 4; ++i)
        Check(p.drive_scale[i] == 1, "100 W cannot throttle either brake direction");
    r.limit_w = SENTRY_STEER_NAV2_OFFLINE_BUDGET_W;
    r.drive[1].torque_nm *= -1;
    Check(SentrySwerveAllocatePower(&r, &p) && p.budget_w == 40 && p.steer_scale >= 0.25f &&
          p.drive_scale[0] == 1 && p.drive_scale[1] == 0 && p.drive_scale[2] == 1 &&
          p.drive_scale[3] == 1, "offline overspend preserves steering and brakes only");
    for (int i = 0; i < 4; ++i)
    {
        r.drive[i].torque_nm = copysignf(0.1f, r.drive[i].omega_rad_s);
        r.spin_fraction[i] = 0;
    }
    Check(SentrySwerveAllocatePower(&r, &p) && p.alpha == 0 && p.steer_scale >= 0.25f &&
          p.estimated_w > 40, "drag alone exhausts offline budget");
    Check(!SentryBoostAllowed(5, false) && !SentryBoostAllowed(4, true) &&
          !SentryBoostAllowed(1, true), "boost requires fresh enabled referee command");
    r.limit_w = 100;
    Check(SentrySwerveAllocatePower(&r, &p) && p.budget_w == 100, "nominal drive budget");
    const float nominal = p.alpha;
    r.boost = SentryBoostAllowed(5, true);
    Check(SentrySwerveAllocatePower(&r, &p) && p.budget_w == 135 && p.alpha > nominal &&
          fabsf(p.estimated_w - 135) < 1e-4f, "35 W boost reaches drive motors");
    r.buffer_j = 26;
    Check(SentrySwerveAllocatePower(&r, &p) && p.budget_w == 101.5f, "boost tapers at reserve");
    r.buffer_j = 20;
    Check(SentrySwerveAllocatePower(&r, &p) && p.budget_w < 100 && p.alpha < nominal,
          "below nominal at 20 J");
}

static void TestPower(void)
{
    SentrySwervePowerRequest_s r = {
        .steer_losses = {0.5f, 2, 0.01f}, .drive_losses = {1, 3, 0.001f},
        .limit_w = 120, .buffer_j = 60,
    };
    SentrySwervePower_s p;
    for (int i = 0; i < 4; ++i)
    {
        r.steer[i] = (SentrySwerveMotor_s){0.5f, 2};
        r.drive[i] = (SentrySwerveMotor_s){2, 20};
    }
    Check(SentrySwerveAllocatePower(&r, &p) && p.budget_w == 100 && p.steer_scale == 1 &&
          p.alpha > 0 && p.alpha < 1 && p.drive_scale[2] == p.alpha, "steering before drives");
    Check(fabs(4 * (MotorPower(r.steer[0], r.steer_losses, 1) +
          MotorPower(r.drive[0], r.drive_losses, p.alpha)) - 100) < 1e-5, "exact root");
    r.buffer_j = 25;
    Check(SentrySwerveAllocatePower(&r, &p) && p.budget_w < 100, "reserve 40 J");
    r.boost = true;
    Check(SentrySwerveAllocatePower(&r, &p) && p.budget_w == 100, "boost reserve 25 J");
    r.buffer_j = 10;
    Check(SentrySwerveAllocatePower(&r, &p) && p.budget_w <= 30.01f, "hard throttle below 15 J");
    r.buffer_j = 0;
    Check(SentrySwerveAllocatePower(&r, &p) && !p.alpha && p.steer_scale == 0.25f,
          "idle infeasible keeps steering reserve");
    r.buffer_j = 60;
    r.steer[0].torque_nm = 10;
    Check(SentrySwerveAllocatePower(&r, &p) && p.steer_scale < 1 && p.alpha == 0,
          "steering alone exceeds limit");
    r.steer[0].torque_nm = 0.5f;
    r.spin_fraction[0] = 1;
    Check(SentrySwerveAllocatePower(&r, &p) && p.drive_scale[0] == 1 && p.drive_scale[1] < 1,
          "yaw first under power saturation");
    for (int sample = 0; sample < 500; ++sample)
    {
        r.limit_w = 50 + sample % 61;
        r.buffer_j = 20 + sample % 41;
        r.boost = sample % 2;
        for (int i = 0; i < 4; ++i)
        {
            r.drive[i].torque_nm = ((sample * (i + 1)) % 17 - 4) * 0.3f;
            r.drive[i].omega_rad_s = ((sample + 11 * i) % 40) - 10;
            r.spin_fraction[i] = (sample % 3 == 0) ? 0 : 0.25f * i;
        }
        Check(SentrySwerveAllocatePower(&r, &p), "feasible budget");
        double total = 0, minimum = 0;
        for (int i = 0; i < 4; ++i)
        {
            const bool braking = r.drive[i].torque_nm * r.drive[i].omega_rad_s < 0;
            minimum += MotorPower(r.steer[i], r.steer_losses, 0.25) +
                       MotorPower(r.drive[i], r.drive_losses, braking ? 1 : 0);
            Check(p.drive_scale[i] >= 0 && p.drive_scale[i] <= 1 &&
                  (!braking || p.drive_scale[i] == 1), "signed per-wheel allocation");
            total += MotorPower(r.steer[i], r.steer_losses, p.steer_scale) +
                     MotorPower(r.drive[i], r.drive_losses, p.drive_scale[i]);
        }
        const double extra = r.boost && r.buffer_j > 25 ? 35 : 0;
        Check(total <= fmax(minimum, p.budget_w) + 2e-5 && fabs(total - p.estimated_w) < 2e-5 &&
              p.budget_w <= fmin(100, r.limit_w) + extra && p.alpha >= 0 && p.alpha <= 1,
              "independent eight-motor electrical sum");
    }
    r.drive[2].omega_rad_s = INFINITY;
    Check(!SentrySwerveAllocatePower(&r, &p) && !p.alpha, "invalid speed stops outputs");
}

static void TestDiagnosticFrame(void)
{
    /* Independent CCITT-FALSE fixture. INS online, sequence 0x1234, yaw -12.34 degrees. */
    const uint8_t golden[29] = {
        0xa5, 0x5a, 1, 0x84, 0x34, 0x12, 2,
        [25] = 0x2e, [26] = 0xfb, [27] = 0x6b, [28] = 0xfe
    };
    uint8_t frame[sizeof(golden)];
    SentryRefereeTelemetry_s data = {.ins_online = 1, .mcu_yaw_cdeg = -1234};
    SentryEncodeRefereeFrame(frame, 0x1234, &data);
    Check(memcmp(frame, golden, sizeof(frame)) == 0, "29-byte diagnostic fixture");
    frame[25] ^= 1u;
    Check(SentryNavCrc(frame, 27) != 0xfe6bu, "corrupted yaw fails the golden CRC");
    const uint8_t full[] = {
        0xa5,0x5a,0x01,0x84,0x34,0x12,0x4f,0x6b,0x81,0x01,0x83,0x01,0x90,0x01,0x64,
        0x00,0x70,0x02,0x3a,0x42,0xff,0x29,0x01,0x90,0x01,0x2e,0xfb,0x11,0x52
    };
    data = (SentryRefereeTelemetry_s){1,1,1,4,107,385,387,400,100,624,58,0x42,255,297,400,-1234};
    SentryEncodeRefereeFrame(frame, 0x1234, &data);
    Check(memcmp(frame, full, sizeof(full)) == 0, "all 0x84 fields and independent CRC");
}

int main(void)
{
    TestWheelOdometry();
    TestInverse();
    TestBrakeAndSensors();
    TestSafetyReserve();
    TestPower();
    TestDiagnosticFrame();
    printf("%u/%u diagnostic checks passed\n", checks - failures, checks);
    return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
