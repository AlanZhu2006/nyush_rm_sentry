#!/usr/bin/env python3
"""Host tests for application/sentry/sentry_feed.c (no board needed).

The real sentry_feed.c is compiled with the host C compiler against minimal
stubs of the DJI driver, PID, daemon and CMSIS cache calls, then exercised
through ctypes: registration and ID-conflict refusal, heartbeat timeout,
clamping, indexer speed/step modes, stall latch, and direction flags.
"""
from __future__ import annotations

import ctypes
import math
import shutil
import subprocess
import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
SOURCE = REPO / "application" / "sentry" / "sentry_feed.c"
HEADER_DIR = REPO / "application" / "sentry"

STUBS = {
    "robot_def.h": """
        #pragma once
        #define ROBOT_TYPE_sentry_swerve 1
        #define SENTRY_STEER_NAV2_CONTROL 1
        #define SENTRY_FEED_ENABLED 1
        #define SENTRY_FEED_INDEXER_CAN_BUS hfdcan2
        #define SENTRY_FEED_ROLLER_CAN_BUS hfdcan2
        #define SENTRY_FEED_INDEXER_ID 3
        #define SENTRY_FEED_ROLLER_L_ID 1
        #define SENTRY_FEED_ROLLER_R_ID 2
        #define FEED_INDEXER_REVERSE MOTOR_DIRECTION_NORMAL
        #define FEED_ROLLER_L_REVERSE MOTOR_DIRECTION_NORMAL
        #define FEED_ROLLER_R_REVERSE MOTOR_DIRECTION_REVERSE
        #define REDUCTION_RATIO_INDEXER 36.0f
        #define ONE_PIECE_DELTA_ANGLE 36
        #include "dji_motor.h"
    """,
    "fdcan.h": """
        #pragma once
        typedef struct { int index; } FDCAN_HandleTypeDef;
        extern FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
    """,
    "stm32h7xx.h": """
        #pragma once
        #include <stdint.h>
        void SCB_InvalidateDCache_by_Addr(void *addr, int32_t size);
        void SCB_CleanDCache_by_Addr(void *addr, int32_t size);
    """,
    "bsp_log.h": """
        #pragma once
        #define LOGINFO(...) ((void)0)
        #define LOGWARNING(...) ((void)0)
        #define LOGERROR(...) ((void)0)
    """,
    "general_def.h": "#pragma once\n#define RPM_2_ANGLE_PER_SEC 6.0f\n",
    "daemon.h": """
        #pragma once
        #include <stdint.h>
        typedef struct { uint8_t online; } DaemonInstance;
        uint8_t DaemonIsOnline(DaemonInstance *d);
    """,
    "controller.h": """
        #pragma once
        #include <stdint.h>
        typedef enum { PID_Integral_Limit = 1 } PID_Improvement_e;
        typedef struct {
            float Kp, Ki, Kd, MaxOut, DeadBand; PID_Improvement_e Improve; float IntegralLimit;
            float CoefA, CoefB, Output_LPF_RC, Derivative_LPF_RC; float Iout; int resets;
        } PIDInstance;
        typedef struct {
            float Kp, Ki, Kd, MaxOut, DeadBand; PID_Improvement_e Improve; float IntegralLimit;
            float CoefA, CoefB, Output_LPF_RC, Derivative_LPF_RC;
        } PID_Init_Config_s;
        void PIDInit(PIDInstance *pid, PID_Init_Config_s *config);
    """,
    "dji_motor.h": """
        #pragma once
        #include <stdint.h>
        #include "fdcan.h"
        #include "controller.h"
        #include "daemon.h"
        typedef enum { OPEN_LOOP = 0, CURRENT_LOOP = 1, SPEED_LOOP = 2, ANGLE_LOOP = 4 } Closeloop_Type_e;
        typedef enum { MOTOR_FEED = 0, OTHER_FEED } Feedback_Source_e;
        typedef enum { MOTOR_DIRECTION_NORMAL = 0, MOTOR_DIRECTION_REVERSE = 1 } Motor_Reverse_Flag_e;
        typedef enum { FEEDBACK_DIRECTION_NORMAL = 0, FEEDBACK_DIRECTION_REVERSE = 1 } Feedback_Reverse_Flag_e;
        typedef enum { MOTOR_STOP = 0, MOTOR_ENALBED = 1 } Motor_Working_Type_e;
        typedef enum { MOTOR_TYPE_NONE = 0, GM6020, M3508, M2006 } Motor_Type_e;
        typedef struct { FDCAN_HandleTypeDef *can_handle; uint32_t tx_id; uint32_t rx_id; } CAN_Init_Config_s;
        typedef struct { FDCAN_HandleTypeDef *can_handle; uint32_t rx_id; uint8_t rx_len; } CANInstance;
        typedef struct {
            Closeloop_Type_e outer_loop_type, close_loop_type;
            Feedback_Source_e angle_feedback_source, speed_feedback_source;
            Motor_Reverse_Flag_e motor_reverse_flag; Feedback_Reverse_Flag_e feedback_reverse_flag;
        } Motor_Control_Setting_s;
        typedef struct { PID_Init_Config_s current_PID, speed_PID, angle_PID; } Motor_Controller_Init_s;
        typedef struct {
            CAN_Init_Config_s can_init_config; Motor_Controller_Init_s controller_param_init_config;
            Motor_Control_Setting_s controller_setting_init_config; Motor_Type_e motor_type;
        } Motor_Init_Config_s;
        typedef struct { PIDInstance current_PID, speed_PID, angle_PID; float pid_ref, pre_current_ref; } Motor_Controller_s;
        typedef struct { uint16_t ecd; float speed_aps; int16_t real_current; uint8_t temperature; float total_angle; } DJI_Motor_Measure_s;
        typedef struct {
            DJI_Motor_Measure_s measure; Motor_Control_Setting_s motor_settings; Motor_Controller_s motor_controller;
            CANInstance *motor_can_instance; Motor_Type_e motor_type; uint32_t feed_cnt;
            Motor_Working_Type_e stop_flag; DaemonInstance *daemon;
        } DJIMotorInstance;
        DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config);
        void DJIMotorSetRef(DJIMotorInstance *motor, float ref);
        void DJIMotorStop(DJIMotorInstance *motor);
        void DJIMotorEnable(DJIMotorInstance *motor);
        void DJIMotorOuterLoop(DJIMotorInstance *motor, Closeloop_Type_e outer_loop);
    """,
}

HARNESS = r"""
#include <stdlib.h>
#include <string.h>
#include "robot_def.h"
#include "sentry_feed.h"

/* Defined in sentry_feed.c as cache-line padded unions; the struct sits at offset 0. */
extern volatile SentryFeedCommand_s sentry_feed_cmd;
extern volatile SentryFeedStatus_s sentry_feed_status;

FDCAN_HandleTypeDef hfdcan1 = {1}, hfdcan2 = {2}, hfdcan3 = {3};
static DJIMotorInstance motors[8];
static CANInstance cans[8];
static DaemonInstance daemons[8];
static int motor_count;
static uint32_t taken_rx_id;
int init_calls;

void SCB_InvalidateDCache_by_Addr(void *addr, int32_t size) { (void)addr; (void)size; }
void SCB_CleanDCache_by_Addr(void *addr, int32_t size) { (void)addr; (void)size; }
uint8_t DaemonIsOnline(DaemonInstance *d) { return d->online; }
void PIDInit(PIDInstance *pid, PID_Init_Config_s *c)
{
    int r = pid->resets;
    memset(pid, 0, sizeof(*pid));
    pid->Kp = c->Kp; pid->Ki = c->Ki; pid->MaxOut = c->MaxOut; pid->IntegralLimit = c->IntegralLimit;
    pid->resets = r + 1;
}
DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *c)
{
    DJIMotorInstance *m = &motors[motor_count];
    memset(m, 0, sizeof(*m));
    init_calls++;
    m->motor_type = c->motor_type;
    m->motor_settings = c->controller_setting_init_config;
    PIDInit(&m->motor_controller.speed_PID, &c->controller_param_init_config.speed_PID);
    PIDInit(&m->motor_controller.angle_PID, &c->controller_param_init_config.angle_PID);
    cans[motor_count].can_handle = c->can_init_config.can_handle;
    cans[motor_count].rx_id = 0x200u + c->can_init_config.tx_id;
    cans[motor_count].rx_len = 8;
    m->motor_can_instance = &cans[motor_count];
    m->daemon = &daemons[motor_count];
    daemons[motor_count].online = 1;
    m->stop_flag = MOTOR_ENALBED; /* the real driver enables on init */
    motor_count++;
    return m;
}
void DJIMotorSetRef(DJIMotorInstance *m, float ref) { m->motor_controller.pid_ref = ref; }
void DJIMotorStop(DJIMotorInstance *m) { m->stop_flag = MOTOR_STOP; }
void DJIMotorEnable(DJIMotorInstance *m) { m->stop_flag = MOTOR_ENALBED; }
void DJIMotorOuterLoop(DJIMotorInstance *m, Closeloop_Type_e l) { m->motor_settings.outer_loop_type = l; }

static uint8_t Taken(const FDCAN_HandleTypeDef *bus, uint32_t rx_id) { return bus == &hfdcan2 && rx_id == taken_rx_id; }

void h_init(uint32_t taken) { memset(motors, 0, sizeof motors); motor_count = 0; init_calls = 0; taken_rx_id = taken; SentryFeedInit(Taken); }
void h_task(uint32_t now) { SentryFeedTask(now); }
int h_motor_count(void) { return motor_count; }
float h_ref(int i) { return motors[i].motor_controller.pid_ref; }
int h_enabled(int i) { return motors[i].stop_flag == MOTOR_ENALBED; }
int h_outer(int i) { return motors[i].motor_settings.outer_loop_type; }
int h_rx(int i) { return (int)motors[i].motor_can_instance->rx_id; }
int h_bus(int i) { return motors[i].motor_can_instance->can_handle->index; }
int h_type(int i) { return motors[i].motor_type; }
void h_measure(int i, float speed_aps, float total_angle) { motors[i].measure.speed_aps = speed_aps; motors[i].measure.total_angle = total_angle; motors[i].feed_cnt++; }
void h_pre_current(int i, float v) { motors[i].motor_controller.pre_current_ref = v; }
void h_cmd(uint32_t magic, uint32_t hb, int mode, int step, int rollers, float irpm, float rrpm)
{
    SentryFeedCommand_s *c = (SentryFeedCommand_s *)&sentry_feed_cmd;
    c->magic = magic; c->heartbeat = hb; c->indexer_mode = (uint8_t)mode; c->step_request = (uint8_t)step;
    c->rollers_on = (uint8_t)rollers; c->indexer_rpm = irpm; c->roller_rpm = rrpm;
}
int h_status_u32(int field) { const SentryFeedStatus_s *s = (const SentryFeedStatus_s *)&sentry_feed_status; const uint32_t *p = &s->magic; return (int)p[field]; }
int h_reg(int slot) { return ((const SentryFeedStatus_s *)&sentry_feed_status)->motor[slot].registration; }
float h_status_rpm(int slot) { return ((const SentryFeedStatus_s *)&sentry_feed_status)->motor[slot].rpm; }
"""
# h_status_u32 field index: 0 magic, 1 build_enabled, 2 command_active, 3 heartbeat_seen, 4 steps_done, 5 indexer_stalled

MAGIC = 0x46454544
IDX, RL, RR = 0, 1, 2           # status slots
M_IDX, M_RL, M_RR = 0, 1, 2     # registration order in the harness


class FeedControlTest(unittest.TestCase):
    lib = None
    tmp = None

    @classmethod
    def setUpClass(cls):
        compiler = shutil.which("cc") or shutil.which("gcc")
        if compiler is None:
            raise unittest.SkipTest("no host C compiler")
        cls.tmp = tempfile.TemporaryDirectory(prefix="feed-check-")
        d = Path(cls.tmp.name)
        (d / "stubs").mkdir()
        for name, body in STUBS.items():
            (d / "stubs" / name).write_text(textwrap.dedent(body))
        (d / "harness.c").write_text(HARNESS)
        lib = d / "libfeed.so"
        result = subprocess.run(
            [compiler, "-std=c11", "-shared", "-fPIC", "-Wall", "-Wextra", "-Werror",
             "-Wno-unused-parameter", f"-I{d / 'stubs'}", f"-I{HEADER_DIR}",
             str(SOURCE), str(d / "harness.c"), "-lm", "-o", str(lib)],
            capture_output=True, text=True)
        if result.returncode != 0:
            raise RuntimeError(result.stderr)
        cls.lib = ctypes.CDLL(str(lib))
        L = cls.lib
        L.h_ref.restype = ctypes.c_float
        L.h_status_rpm.restype = ctypes.c_float
        L.h_measure.argtypes = [ctypes.c_int, ctypes.c_float, ctypes.c_float]
        L.h_pre_current.argtypes = [ctypes.c_int, ctypes.c_float]
        L.h_cmd.argtypes = [ctypes.c_uint32, ctypes.c_uint32, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                            ctypes.c_float, ctypes.c_float]
        L.h_init.argtypes = [ctypes.c_uint32]
        L.h_task.argtypes = [ctypes.c_uint32]

    @classmethod
    def tearDownClass(cls):
        if cls.tmp:
            cls.tmp.cleanup()

    def setUp(self):
        self.L = self.lib
        self.L.h_cmd(0, 0, 0, 0, 0, 0.0, 0.0)
        self.L.h_init(0)
        self.now = 1000
        self.hb = 0
        self.tick(0)   # drop any state from the previous test (magic=0 -> stop)

    def tick(self, ms=5):
        self.now += ms
        self.L.h_task(self.now)

    def command(self, mode=0, step=0, rollers=0, irpm=0.0, rrpm=0.0, beats=2):
        for _ in range(beats):
            self.hb += 1
            self.L.h_cmd(MAGIC, self.hb, mode, step, rollers, irpm, rrpm)
            self.tick()

    def status(self, field):
        return self.L.h_status_u32(field)

    # --- registration -----------------------------------------------------
    def test_registers_three_motors_with_expected_ids_and_types(self):
        self.assertEqual(self.L.h_motor_count(), 3)
        self.assertEqual([self.L.h_rx(i) for i in range(3)], [0x203, 0x201, 0x202])
        self.assertEqual([self.L.h_bus(i) for i in range(3)], [2, 2, 2])
        self.assertEqual([self.L.h_type(i) for i in range(3)], [3, 2, 2])  # M2006, M3508, M3508
        self.assertEqual([self.L.h_reg(i) for i in range(3)], [1, 1, 1])
        self.assertEqual(self.status(0), MAGIC)
        self.assertEqual(self.status(1), 1)

    def test_registration_leaves_motors_stopped(self):
        for i in range(3):
            self.assertFalse(self.L.h_enabled(i))

    def test_id_conflict_is_refused_instead_of_registered(self):
        self.L.h_init(0x202)  # roller R clashes, e.g. with the RF drive motor on CAN2
        self.assertEqual(self.L.h_motor_count(), 2)
        self.assertEqual(self.L.h_reg(RR), 2)
        self.assertEqual(self.L.h_reg(IDX), 1)
        self.assertEqual(self.L.h_reg(RL), 1)

    # --- heartbeat / safety -------------------------------------------------
    def test_no_magic_means_no_output(self):
        self.L.h_cmd(0, 5, 1, 0, 1, 10.0, 1000.0)
        for _ in range(10):
            self.tick()
        for i in range(3):
            self.assertFalse(self.L.h_enabled(i))
        self.assertEqual(self.status(2), 0)

    def test_first_heartbeat_only_arms(self):
        self.L.h_cmd(MAGIC, 7, 0, 0, 1, 0.0, 1000.0)
        self.tick()
        self.assertFalse(self.L.h_enabled(M_RL))
        self.L.h_cmd(MAGIC, 8, 0, 0, 1, 0.0, 1000.0)
        self.tick()
        self.assertTrue(self.L.h_enabled(M_RL))

    def test_stale_heartbeat_stops_everything(self):
        self.command(mode=1, rollers=1, irpm=10.0, rrpm=1000.0)
        self.assertTrue(self.L.h_enabled(M_RL) and self.L.h_enabled(M_IDX))
        self.tick(250)
        self.assertTrue(self.L.h_enabled(M_RL), "still fresh inside the 300 ms window")
        self.tick(100)
        for i in range(3):
            self.assertFalse(self.L.h_enabled(i))
            self.assertEqual(self.L.h_ref(i), 0.0)
        self.assertEqual(self.status(2), 0)

    def test_clearing_magic_stops_immediately(self):
        self.command(rollers=1, rrpm=1000.0)
        self.L.h_cmd(0, self.hb + 1, 0, 0, 1, 0.0, 1000.0)
        self.tick()
        self.assertFalse(self.L.h_enabled(M_RL))

    # --- rollers ----------------------------------------------------------------
    def test_rollers_speed_reference_in_rotor_deg_per_s(self):
        self.command(rollers=1, rrpm=1500.0)
        self.assertAlmostEqual(self.L.h_ref(M_RL), 1500.0 * 6.0)
        self.assertAlmostEqual(self.L.h_ref(M_RR), 1500.0 * 6.0)
        self.assertFalse(self.L.h_enabled(M_IDX), "indexer untouched when only rollers run")

    def test_roller_speed_is_clamped(self):
        self.command(rollers=1, rrpm=10000.0)
        self.assertAlmostEqual(self.L.h_ref(M_RL), 4000.0 * 6.0)
        self.command(rollers=1, rrpm=-10000.0)
        self.assertAlmostEqual(self.L.h_ref(M_RL), -4000.0 * 6.0)

    def test_nan_speed_becomes_zero(self):
        self.command(rollers=1, rrpm=math.nan, mode=1, irpm=math.nan)
        self.assertEqual(self.L.h_ref(M_RL), 0.0)
        self.assertEqual(self.L.h_ref(M_IDX), 0.0)

    def test_rollers_off_stops_rollers(self):
        self.command(rollers=1, rrpm=1000.0)
        self.command(rollers=0, rrpm=1000.0)
        self.assertFalse(self.L.h_enabled(M_RL))
        self.assertFalse(self.L.h_enabled(M_RR))

    def test_status_rpm_follows_direction_flag(self):
        # roller R is configured REVERSE: raw +600 deg/s (100 rpm) reads as -100 logical rpm
        self.L.h_measure(M_RR, 600.0, 0.0)
        self.L.h_measure(M_RL, 600.0, 0.0)
        self.tick()
        self.assertAlmostEqual(self.L.h_status_rpm(RL), 100.0)
        self.assertAlmostEqual(self.L.h_status_rpm(RR), -100.0)

    # --- indexer ------------------------------------------------------------------
    def test_indexer_speed_mode(self):
        self.command(mode=1, irpm=20.0)
        self.assertTrue(self.L.h_enabled(M_IDX))
        self.assertEqual(self.L.h_outer(M_IDX), 2)  # SPEED_LOOP
        self.assertAlmostEqual(self.L.h_ref(M_IDX), 20.0 * 36.0 * 6.0)

    def test_indexer_speed_is_clamped(self):
        self.command(mode=1, irpm=500.0)
        self.assertAlmostEqual(self.L.h_ref(M_IDX), 60.0 * 36.0 * 6.0)

    def test_indexer_step_mode_holds_then_advances_one_piece(self):
        self.L.h_measure(M_IDX, 0.0, 1000.0)
        self.command(mode=2, step=4)
        self.assertEqual(self.L.h_outer(M_IDX), 4)  # ANGLE_LOOP
        self.assertAlmostEqual(self.L.h_ref(M_IDX), 1000.0, msg="holds where it was on entry")
        self.command(mode=2, step=5)
        self.assertAlmostEqual(self.L.h_ref(M_IDX), 1000.0 + 36.0 * 36.0)
        self.command(mode=2, step=6)
        self.assertAlmostEqual(self.L.h_ref(M_IDX), 1000.0 + 2 * 36.0 * 36.0)
        self.assertEqual(self.status(4), 2)
        self.command(mode=2, step=6, beats=5)
        self.assertEqual(self.status(4), 2, "no extra step without a new request")

    def test_indexer_stall_latches_until_stop(self):
        self.command(mode=1, irpm=20.0)
        self.L.h_measure(M_IDX, 0.0, 0.0)
        self.L.h_pre_current(M_IDX, 5000.0)      # saturated, rotor not turning
        for _ in range(100):                     # 500 ms > 400 ms stall window
            self.command(mode=1, irpm=20.0, beats=1)
            if not self.L.h_enabled(M_IDX):
                break
            self.L.h_pre_current(M_IDX, 5000.0)
        self.assertFalse(self.L.h_enabled(M_IDX))
        self.assertEqual(self.status(5), 1)
        self.command(mode=1, irpm=20.0, beats=5)
        self.assertFalse(self.L.h_enabled(M_IDX), "host keeps asking but the latch holds")
        self.command(mode=0)
        self.assertEqual(self.status(5), 0)
        self.command(mode=1, irpm=20.0)
        self.assertTrue(self.L.h_enabled(M_IDX))

    def test_turning_indexer_is_not_a_stall(self):
        self.command(mode=1, irpm=20.0)
        for _ in range(100):
            self.L.h_measure(M_IDX, 4320.0, 0.0)  # 720 rpm rotor
            self.L.h_pre_current(M_IDX, 5000.0)
            self.command(mode=1, irpm=20.0, beats=1)
        self.assertTrue(self.L.h_enabled(M_IDX))
        self.assertEqual(self.status(5), 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
