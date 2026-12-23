#pragma once
#ifndef ROBOT_SENTRY_SWERVE_CONFIG_H
#define ROBOT_SENTRY_SWERVE_CONFIG_H

/* Reuse the existing sentry configuration and override only the standalone swerve-control settings. */
#include "robot_sentry.h"

#define SENTRY_STEER_KEYBOARD_TEST 0
#define SENTRY_STEER_NAV2_CONTROL 1
#define SENTRY_STEER_NAV2_INS_ENABLED 1
#define SENTRY_STEER_NAV2_REFEREE_ENABLED 1
#define SENTRY_STEER_NAV2_PHASE_LEAD_S 0.010f
#define SENTRY_STEER_NAV2_INS_TIMEOUT_MS 25u
#define SENTRY_STEER_NAV2_POWER_TIMEOUT_MS 300u
#define SENTRY_STEER_NAV2_OFFLINE_BUDGET_W 40.0f

// M3508 coefficients from the chassis model, converted from raw command and RPM.
#define SENTRY_DRIVE_NM_PER_UNIT (1.99688994e-6f / RPM_2_RAD_PER_SEC)
#define SENTRY_DRIVE_LOSSES {4.081f, 1.453e-7f / (SENTRY_DRIVE_NM_PER_UNIT * SENTRY_DRIVE_NM_PER_UNIT), \
                             1.23e-7f / (RPM_2_RAD_PER_SEC * RPM_2_RAD_PER_SEC)}
// Initial GM6020 command-to-torque and loss estimates. Fit against bus power before deployment.
#define SENTRY_STEER_NM_PER_UNIT 0.00012f
#define SENTRY_STEER_LOSSES {1.0f, 8.0f, 0.002f}

// Head yaw uses the GM6020 on FDCAN3 (motor ID 4).
#undef GIMBAL_YAW_MOTOR_ID
#define GIMBAL_YAW_MOTOR_ID 4
#define SENTRY_HEAD_YAW_CAN_BUS hfdcan3
#define SENTRY_HEAD_YAW_MOTOR_ID GIMBAL_YAW_MOTOR_ID
// Operator-confirmed right mechanical edge, captured 2026-10-28 while stopped.
// Logical +yaw means left; this mechanism's encoder increases toward right.
#define SENTRY_HEAD_YAW_COMMAND_SIGN (-1)
#define SENTRY_HEAD_YAW_MAX_RATE_MRAD_S 600.0f
#define SENTRY_HEAD_YAW_VISION_MAX_RATE_MRAD_S 2800.0f
#define SENTRY_HEAD_YAW_ACCEL_RAD_S2 6.0f
#define SENTRY_HEAD_YAW_BRAKE_RAD_S2 10.0f
#define SENTRY_HEAD_YAW_VISION_ACCEL_RAD_S2 35.0f
#define SENTRY_HEAD_YAW_VISION_BRAKE_RAD_S2 52.0f
#define SENTRY_HEAD_YAW_SPEED_FEEDFORWARD_GAIN 1.0f
#define SENTRY_HEAD_YAW_ANGLE_PID_KP 24.0f
#define SENTRY_HEAD_YAW_ANGLE_PID_MAX_OUT 360.0f
#define SENTRY_HEAD_YAW_ANGLE_DEADBAND_DEG 0.03f
// Identified on live hardware via 100 Hz RTT sweeps (v1..v4):
// - Breakaway friction is ~2500-3200 raw GM6020 voltage counts.
// - Structural torsional resonance sits at 28-39 Hz (ignites at speed Kp >= 75).
// - speed Kp=58 + 6 ms LPF keeps wide gain/phase margin against the 28-39 Hz
//   mode, while angle Kp=24 + Ki=260 + FF=1.0 deliver tight auto-aim tracking.
#define SENTRY_HEAD_YAW_SPEED_PID_KP 58.0f
#define SENTRY_HEAD_YAW_SPEED_PID_KI 260.0f
#define SENTRY_HEAD_YAW_SPEED_PID_INT_LIMIT 6000.0f
#define SENTRY_HEAD_YAW_SPEED_PID_MAX_OUT 16000.0f
#define SENTRY_HEAD_YAW_SPEED_PID_OUTPUT_LPF_RC 0.006f
#define SENTRY_HEAD_YAW_RIGHT_LIMIT_ECD 98u
// Operator-confirmed left/right mechanical edges, recaptured 2026-12-23 while stopped.
#define SENTRY_HEAD_YAW_LEFT_LIMIT_ECD 6351u
// A six-count release/backlash was observed after reset; keep a wider inward guard.
#define SENTRY_HEAD_YAW_RIGHT_GUARD_ECD 16u
#define SENTRY_HEAD_YAW_LEFT_GUARD_ECD 16u
// Account for observed five-count position tracking/release near a soft stop.
#define SENTRY_HEAD_YAW_LIMIT_TOLERANCE_ECD 8u
#define SENTRY_HEAD_YAW_LIMIT_BACKOFF_ECD 32u
#define SENTRY_HEAD_YAW_TRAVEL_ECD \
    ((SENTRY_HEAD_YAW_RIGHT_LIMIT_ECD + 8192u - SENTRY_HEAD_YAW_LEFT_LIMIT_ECD) % 8192u)
#define SENTRY_LOWER_YAW_MOTOR_ID 7u
#define SENTRY_LOWER_YAW_CAN_BUS hfdcan3
#define SENTRY_LOWER_YAW_MASTER_ID 0u
/* The DaMiao on CAN3 (ESC_ID 7, MST 0) is the PITCH, not a lower yaw (operator,
 * 2026-12-06). The lower-yaw spin path ran it in speed mode at 0.5 rad/s on the
 * USB head frame's spin flag, which drives the pitch past its stops. Keep it off
 * until the motor is configured as the pitch with travel limits. */
#define SENTRY_LOWER_YAW_DM_ENABLED 0
#define SENTRY_LOWER_YAW_SPIN_RAD_S 0.5f
#define SENTRY_LOWER_YAW_MOTOR_REVERSE MOTOR_DIRECTION_NORMAL
// Pitch wiring and travel have not been verified on this robot.
#define SENTRY_HEAD_PITCH_ENABLED 0
#define SENTRY_HEAD_PITCH_CAN_BUS hfdcan2
#define SENTRY_HEAD_PITCH_MOTOR_ID 7
// The physical span is 85.210 degrees (1939 ECD, wrapping across 0); both guards are applied in the controller.
#define SENTRY_HEAD_YAW_TRAVEL_DEG \
    ((float)SENTRY_HEAD_YAW_TRAVEL_ECD * (360.0f / 8192.0f))
#define SENTRY_HEAD_PITCH_TRAVEL_DEG 5.0f
#define SENTRY_HEAD_COMMAND_TIMEOUT_MS 300u
#define SENTRY_STEER_KEYBOARD_LOG_PERIOD_MS 500u

// Both motor types use the same split: IDs 1/4 on CAN1 and IDs 2/3 on CAN2.
#define CHASSIS_MOTOR_CAN_HANDLE(motor_id) \
    (((motor_id) == 2 || (motor_id) == 3) ? &hfdcan2 : &hfdcan1)

// Four-module swerve order: LF, RF, RB, LB.
#define CHASSIS_DRIVE_MOTOR_LF_ID 1
#define CHASSIS_DRIVE_MOTOR_RF_ID 2
#define CHASSIS_DRIVE_MOTOR_RB_ID 3
#define CHASSIS_DRIVE_MOTOR_LB_ID 4

#define CHASSIS_STEER_MOTOR_LF_ID 1
#define CHASSIS_STEER_MOTOR_RF_ID 2
#define CHASSIS_STEER_MOTOR_RB_ID 3
#define CHASSIS_STEER_MOTOR_LB_ID 4

// Measured mechanical zeros (GM6020 single-turn ECD, 0..8191).
// Recaptured 2026-09-20 17:20 after squaring the modules to vehicle-forward.
// The previous zeros were about 90 degrees off this heading.
// Left-front still needs physical verification after the reported -135-degree error.
#define CHASSIS_STEER_MOTOR_LF_ZERO_ECD 6141u
#define CHASSIS_STEER_MOTOR_RF_ZERO_ECD 6814u
#define CHASSIS_STEER_MOTOR_RB_ZERO_ECD 1358u
#define CHASSIS_STEER_MOTOR_LB_ZERO_ECD 4081u

// USB keyboard steering test settings. ID order is LF, RF, left-rear, right-rear.
#define CHASSIS_STEER_KEYBOARD_ONLINE_STABLE_MS 200u
#define CHASSIS_STEER_KEYBOARD_COMMAND_TIMEOUT_MS 500u
#define CHASSIS_STEER_KEYBOARD_TOLERANCE_ECD 64
#define CHASSIS_STEER_KEYBOARD_ANGLE_PID_KP 24.0f
#define CHASSIS_STEER_KEYBOARD_ANGLE_PID_KI 0.18f
#define CHASSIS_STEER_KEYBOARD_ANGLE_PID_KD 0.0f
#define CHASSIS_STEER_KEYBOARD_ANGLE_PID_DEADBAND 0.50f
#define CHASSIS_STEER_KEYBOARD_ANGLE_PID_INT_LIMIT 400.0f
#define CHASSIS_STEER_KEYBOARD_ANGLE_PID_OUTPUT_LPF_RC 0.010f
#define CHASSIS_STEER_KEYBOARD_MAX_SPEED_APS 1080.0f
#define CHASSIS_STEER_KEYBOARD_SPEED_PID_KP 100.0f
#define CHASSIS_STEER_KEYBOARD_SPEED_PID_KI 35.0f
#define CHASSIS_STEER_KEYBOARD_SPEED_PID_KD 0.0f
#define CHASSIS_STEER_KEYBOARD_SPEED_PID_DEADBAND 5.0f
#define CHASSIS_STEER_KEYBOARD_SPEED_PID_INT_LIMIT 2000.0f
#define CHASSIS_STEER_KEYBOARD_SPEED_PID_OUTPUT_LPF_RC 0.008f
#define CHASSIS_STEER_KEYBOARD_MAX_CURRENT 15000.0f
#define CHASSIS_STEER_KEYBOARD_LF_DIRECTION_SIGN 1
#define CHASSIS_STEER_KEYBOARD_RF_DIRECTION_SIGN 1
#define CHASSIS_STEER_KEYBOARD_LR_DIRECTION_SIGN 1
#define CHASSIS_STEER_KEYBOARD_RR_DIRECTION_SIGN 1
#define CHASSIS_STEER_KEYBOARD_DRIVE_TARGET_RPM 1000.0f

// Nav2 command and telemetry settings. ROS autonomous navigation remains
// limited separately; these limits also allow faster high-priority teleop.
#define CHASSIS_STEER_NAV2_COMMAND_TIMEOUT_MS 300u
#define CHASSIS_STEER_NAV2_TELEMETRY_PERIOD_MS 5u
#define CHASSIS_STEER_NAV2_TELEMETRY_TX_TIMEOUT_MS 250u
#define CHASSIS_STEER_NAV2_TELEMETRY_RECOVERY_LOG_PERIOD_MS 2000u
#define CHASSIS_STEER_NAV2_LOG_PERIOD_MS 500u
#define CHASSIS_STEER_NAV2_MAX_TRANSLATION_MM_S 2800.0f
#define CHASSIS_STEER_NAV2_MAX_ANGULAR_MRAD_S 8000.0f
#define CHASSIS_STEER_NAV2_MAX_DRIVE_RPM 7500.0f
#define CHASSIS_STEER_NAV2_MAX_TRANSLATION_ACCEL_MM_S2 6000.0f
#define CHASSIS_STEER_NAV2_MAX_ANGULAR_ACCEL_MRAD_S2 18000.0f
#define CHASSIS_STEER_NAV2_STOP_TRANSLATION_MM_S 5.0f
#define CHASSIS_STEER_NAV2_STOP_ANGULAR_MRAD_S 10.0f
#define CHASSIS_STEER_NAV2_DIRECTION_HOLD_MM_S 15.0f
// Steering loop tuned with inner-loop PI + 8 ms LPF to overcome floor scrub
// torque without crossing the Kp=70 +/-15000 limit cycle seen on 2026-08-12.
#define CHASSIS_STEER_NAV2_ANGLE_PID_KP 22.0f
#define CHASSIS_STEER_NAV2_ANGLE_PID_KI 0.0f
#define CHASSIS_STEER_NAV2_ANGLE_PID_KD 0.0f
#define CHASSIS_STEER_NAV2_ANGLE_PID_DEADBAND 0.20f
#define CHASSIS_STEER_NAV2_MAX_STEER_SPEED_APS 720.0f
#define CHASSIS_STEER_NAV2_SPEED_PID_KP 45.0f
#define CHASSIS_STEER_NAV2_SPEED_PID_KI 120.0f
#define CHASSIS_STEER_NAV2_SPEED_PID_KD 0.0f
#define CHASSIS_STEER_NAV2_SPEED_PID_INT_LIMIT 4500.0f
#define CHASSIS_STEER_NAV2_SPEED_PID_DEADBAND 0.0f
#define CHASSIS_STEER_NAV2_SPEED_PID_OUTPUT_LPF_RC 0.008f
// Preserve a lower current limit near the target, while allowing extra torque
// when a module is far from its requested direction (11.25..22.5 deg ramp).
#define CHASSIS_STEER_NAV2_MAX_STEER_CURRENT 8500.0f
#define CHASSIS_STEER_NAV2_BOOST_MAX_STEER_CURRENT 13000.0f
#define CHASSIS_STEER_NAV2_BOOST_START_ECD 256
#define CHASSIS_STEER_NAV2_BOOST_FULL_ECD 512

// Direct speed-PI loop to C620 FOC current command (no redundant software
// current P-loop, which previously attenuated steady torque by 60.6%).
// Live 100 Hz RTT sweep identified a ~42 Hz drive resonance at Kp=5.5 on
// lightly-loaded diagonal wheels; Kp=2.2 + Ki=16 gives >2x gain margin while
// eliminating wheel-to-wheel rolling-resistance droop.
#define CHASSIS_STEER_NAV2_DRIVE_SPEED_PID_KP 2.2f
#define CHASSIS_STEER_NAV2_DRIVE_SPEED_PID_KI 16.0f
#define CHASSIS_STEER_NAV2_DRIVE_SPEED_PID_KD 0.0f
#define CHASSIS_STEER_NAV2_DRIVE_SPEED_PID_INT_LIMIT 7000.0f
#define CHASSIS_STEER_NAV2_DRIVE_SPEED_PID_DEADBAND 18.0f
#define CHASSIS_STEER_NAV2_DRIVE_SPEED_PID_MAX_OUT 12000.0f
// Actively brake only after motion, then stop the drive motors so zero-speed
// feedback noise cannot excite a lifted wheel indefinitely.
#define CHASSIS_STEER_NAV2_DRIVE_BRAKE_MAX_MS 1500u
#define CHASSIS_STEER_NAV2_DRIVE_BRAKE_SETTLE_MS 30u
#define CHASSIS_STEER_NAV2_DRIVE_BRAKE_SETTLE_RPM 100

// Dashboard alignment threshold. Each drive uses its own 60 degree cosine gate.
#define CHASSIS_STEER_NAV2_DRIVE_FULL_ALIGNMENT_ECD 128
// Keep the selected 180-degree solution stable in a +/-2.8125 degree band.
#define CHASSIS_STEER_NAV2_FLIP_ENTER_ECD 2112
#define CHASSIS_STEER_NAV2_FLIP_EXIT_ECD 1984

#undef CHASSIS_MOTOR_LF_ID
#undef CHASSIS_MOTOR_RF_ID
#undef CHASSIS_MOTOR_RB_ID
#undef CHASSIS_MOTOR_LB_ID
#define CHASSIS_MOTOR_LF_ID CHASSIS_DRIVE_MOTOR_LF_ID
#define CHASSIS_MOTOR_RF_ID CHASSIS_DRIVE_MOTOR_RF_ID
#define CHASSIS_MOTOR_RB_ID CHASSIS_DRIVE_MOTOR_RB_ID
#define CHASSIS_MOTOR_LB_ID CHASSIS_DRIVE_MOTOR_LB_ID

// IDs 1 and 4 are mounted opposite to IDs 2 and 3 on the swerve modules.
#undef CHASSIS_MOTOR_LF_REVERSE
#undef CHASSIS_MOTOR_LB_REVERSE
#define CHASSIS_MOTOR_LF_REVERSE MOTOR_DIRECTION_REVERSE
#define CHASSIS_MOTOR_LB_REVERSE MOTOR_DIRECTION_REVERSE

#undef CHASSIS_SPEED_PID_KP
#undef CHASSIS_SPEED_PID_KI
#undef CHASSIS_SPEED_PID_KD
#undef CHASSIS_SPEED_PID_INT_LIMIT
#undef CHASSIS_SPEED_PID_MAX_OUT
#define CHASSIS_SPEED_PID_KP 12.0f
#define CHASSIS_SPEED_PID_KI 0.0f
#define CHASSIS_SPEED_PID_KD 0.0f
#define CHASSIS_SPEED_PID_INT_LIMIT 3000.0f
#define CHASSIS_SPEED_PID_MAX_OUT 12000.0f

#undef CHASSIS_CURRENT_PID_KP
#undef CHASSIS_CURRENT_PID_KI
#undef CHASSIS_CURRENT_PID_KD
#undef CHASSIS_CURRENT_PID_INT_LIMIT
#undef CHASSIS_CURRENT_PID_MAX_OUT
#define CHASSIS_CURRENT_PID_KP 0.65f
#define CHASSIS_CURRENT_PID_KI 0.0f
#define CHASSIS_CURRENT_PID_KD 0.0f
#define CHASSIS_CURRENT_PID_INT_LIMIT 3000.0f
#define CHASSIS_CURRENT_PID_MAX_OUT 15000.0f


/* ---- 2026-11-22: align the config with what was actually READ on the bus ----
 * Measured (J-Link dump of can_instance[] + daemon counters):
 *   CAN1: LF steer GM6020 id1, LF drive M3508 id1, LB steer GM6020 id4,
 *         LB drive M3508 id4
 *   CAN2: RF steer GM6020 id2, RF drive M3508 id2, RB steer GM6020 id3,
 *         RB drive M3508 id3
 *   CAN3: head yaw GM6020 id4 */

/* Damiao gimbal pitch switch for gimbal.c (not used by the nav2 firmware).
 * The real pitch is CAN3 ID 7: see SENTRY_PITCH_DM_* below. */
#undef  GIMBAL_PITCH_MOTOR_ID
#define GIMBAL_PITCH_MOTOR_ID 8
#undef  GIMBAL_PITCH_MOTOR_BACKEND
#define GIMBAL_PITCH_MOTOR_BACKEND GIMBAL_PITCH_MOTOR_BACKEND_DAMIAO
#undef  GIMBAL_PITCH_MOTOR_REVERSE
#define GIMBAL_PITCH_MOTOR_REVERSE MOTOR_DIRECTION_NORMAL
#define GIMBAL_PITCH_MOTOR_MASTER_ID 0u

#define SENTRY_DM_BUS_PROBE 0

/* ---- Pitch: DaMiao on CAN3 ----
 * Measured with scripts/diagnostics/axis_limit_probe.py watch --bus 3 --dm 7
 * (motor kept disabled). Positions are the DaMiao output-shaft position in rad.
 * The motor had just been spun ~3.4 turns, and a DaMiao's multi-turn count
 * can reset at power-up: re-check this value before relying on it. */
#define SENTRY_PITCH_DM_CAN_BUS hfdcan3
#define SENTRY_PITCH_DM_MOTOR_ID 7u
#define SENTRY_PITCH_DM_MASTER_ID 0u
#define SENTRY_PITCH_DM_UPPER_STOP_RAD (-0.980f) /* hand-pushed upper hard stop, 2026-12-23 */
#define SENTRY_PITCH_DM_LOWER_STOP_RAD (-0.224f) /* hand-pushed lower hard stop, 2026-12-23 */
/* Upward is decreasing position. Span 0.756 rad = 43.3 deg between the hard
 * stops; software limits must sit a margin inside both. */
/* Pitch control (application/sentry/sentry_pitch_dm.c): DaMiao speed mode with a
 * position loop here. The USB head frame's pitch rate (positive = up) moves a
 * target clamped to the hard stops minus the margin. */
#define SENTRY_PITCH_DM_ENABLED 1
#define SENTRY_PITCH_DM_UP_SIGN (-1.0f)              /* up = decreasing position */
#define SENTRY_PITCH_DM_LIMIT_MARGIN_RAD 0.05f       /* 2.9 deg inside each hard stop */
#define SENTRY_PITCH_DM_VALID_TOLERANCE_RAD 0.10f    /* outside stops+this = frame shifted: fault */
#define SENTRY_PITCH_DM_MAX_RATE_RAD_S 1.5f
#define SENTRY_PITCH_DM_POSITION_KP 14.0f            /* (rad/s) per rad of error */
#define SENTRY_PITCH_DM_VEL_FF 0.85f                 /* target-rate velocity feedforward */
#define SENTRY_PITCH_DM_MAX_SPEED_RAD_S 2.2f
#define SENTRY_PITCH_DM_ZERO_RAD (-0.50f)            /* horizontal zero matching camera/SP frame */
#define SENTRY_PITCH_DM_VISION_MAX_RATE_RAD_S 1.5f   /* direct SP vision pitch slew cap */
/* Keep holding the last target when head commands stop (gravity load). */
#define SENTRY_PITCH_DM_HOLD_WITHOUT_COMMAND 1

/* ---- Feed mechanism: indexer (拨盘, M2006) + two rollers (供弹口, M3508) ----
 * Driven by application/sentry/sentry_feed.c. There is no USB command yet; test
 * it over J-Link with scripts/diagnostics/feed_board_test.py.
 * All feed motors are on the CAN3 network together with the head yaw (GM6020
 * CAN ID 4, 0x208) and the DaMiao lower yaw (CAN ID 7): left roller CAN ID 1,
 * right roller CAN ID 3, indexer CAN ID 6. No ID clash on CAN3. Verified on the
 * robot 2026-12-06: 0 bus errors, all three motors track speed commands and
 * the indexer steps one piece per command. A clashing ID is refused at
 * registration (status registration=2) instead of hanging the DJI driver. */
#define SENTRY_FEED_ENABLED 1
#define SENTRY_FEED_INDEXER_CAN_BUS hfdcan3
#define SENTRY_FEED_ROLLER_CAN_BUS hfdcan3
#define SENTRY_FEED_INDEXER_ID 6
#define SENTRY_FEED_ROLLER_L_ID 1
#define SENTRY_FEED_ROLLER_R_ID 3
/* Checked on the robot: with both NORMAL the left roller spun the wrong way. */
#define SENTRY_FEED_ROLLER_L_REVERSE MOTOR_DIRECTION_REVERSE
#define SENTRY_FEED_ROLLER_R_REVERSE MOTOR_DIRECTION_NORMAL
/* Wide tunable firing envelope:
 * - Rollers (2x M3508/C620): up to 9000 RPM rotor, 15000 (~18.3 A) max output.
 * - Indexer (M2006/C610, 36:1, 10 pieces/rev): up to 180 output RPM (30 Hz), 8000 (8 A). */
#define SENTRY_FEED_ROLLER_MAX_RPM 9000.0f
#define SENTRY_FEED_ROLLER_MAX_OUT 15000.0f
#define SENTRY_FEED_ROLLER_SPEED_KP 5.0f
#define SENTRY_FEED_ROLLER_SPEED_KI 25.0f
#define SENTRY_FEED_INDEXER_MAX_RPM 180.0f
#define SENTRY_FEED_INDEXER_MAX_OUT 8000.0f

#endif // ROBOT_SENTRY_SWERVE_CONFIG_H
