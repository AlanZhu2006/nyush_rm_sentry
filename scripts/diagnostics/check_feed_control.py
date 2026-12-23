#!/usr/bin/env python3
"""Host tests & 1 kHz closed-loop physics digital twin for application/sentry/sentry_feed.c.

Compiles the real sentry_feed.c with the host C compiler (-Wall -Wextra -Werror)
against stubs that implement the real DJI motor dispatch order:
  DJIMotorComputePreCurrentRef() -> SentryFeedMotorTick(now_ms) -> ComposeCurrentCommand()
and validates:
  - 112-byte J-Link ABI & negative builds (SENTRY_FEED_ENABLED=0, non-Nav2)
  - Registration, ID conflicts, lease wraparound (UINT32_MAX), explicit source handover
  - 1 kHz command timeout enforcement when SentryFeedTask stalls
  - Roller-ready 80%/65% hysteresis, 60 ms qualification, J-Link-only bench bypass
  - Dual-roller simultaneous dip shot diagnostic (rejects single-roller dip)
  - Offline / PMM-off step discard & total_angle jump immunity
  - 1 kHz physics twin (M2006 + 36:1 backlash + elastic/deadlock/slip jam walls)
    across BOTH MOTOR_DIRECTION_NORMAL and MOTOR_DIRECTION_REVERSE polarities:
      * Zero false triggers during startup, steady feed, reverse, and hold
      * Dynamic jam -> L1 micro-backoff -> clear -> clean-progress escalation reset
      * Intermittent half-jam slip detection via leaky integrator
      * Compliant reverse bounce when backoff itself jams
      * L1 -> L2 -> L2 -> L3 hard-jam escalation + cooldown explicit ack
      * STEP mode jam recovery preserving piece count & 2-piece lead cap
      * Local delay-compensated barrel heat governor & mid-match referee dropout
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


def make_stubs(indexer_reverse: str = "MOTOR_DIRECTION_NORMAL",
               feed_enabled: int = 1,
               nav2_control: int = 1) -> dict[str, str]:
    return {
        "robot_def.h": f"""
            #pragma once
            #define ROBOT_TYPE_sentry_swerve 1
            #define SENTRY_STEER_NAV2_CONTROL {nav2_control}
            #define SENTRY_FEED_ENABLED {feed_enabled}
            #define SENTRY_FEED_INDEXER_CAN_BUS hfdcan3
            #define SENTRY_FEED_ROLLER_CAN_BUS hfdcan3
            #define SENTRY_FEED_INDEXER_ID 6
            #define SENTRY_FEED_ROLLER_L_ID 1
            #define SENTRY_FEED_ROLLER_R_ID 3
            #define FEED_INDEXER_REVERSE {indexer_reverse}
            #define FEED_ROLLER_L_REVERSE MOTOR_DIRECTION_REVERSE
            #define FEED_ROLLER_R_REVERSE MOTOR_DIRECTION_NORMAL
            #define REDUCTION_RATIO_INDEXER 36.0f
            #define ONE_PIECE_DELTA_ANGLE 36
            #include "dji_motor.h"
        """,
        "FreeRTOS.h": "#pragma once\n",
        "task.h": """
            #pragma once
            extern int g_crit_depth;
            #define taskENTER_CRITICAL() do { g_crit_depth++; } while (0)
            #define taskEXIT_CRITICAL() do { g_crit_depth--; } while (0)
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
                float Kp, Ki, Kd, MaxOut, DeadBand;
                PID_Improvement_e Improve;
                float IntegralLimit;
                float CoefA, CoefB, Output_LPF_RC, Derivative_LPF_RC;
                float Measure, Last_Measure, Err, Last_Err, Last_ITerm;
                float Pout, Iout, Dout, ITerm;
                float Output, Last_Output, Last_Dout;
                float Ref;
                int resets;
            } PIDInstance;
            typedef struct {
                float Kp, Ki, Kd, MaxOut, DeadBand;
                PID_Improvement_e Improve;
                float IntegralLimit;
                float CoefA, CoefB, Output_LPF_RC, Derivative_LPF_RC;
            } PID_Init_Config_s;
            void PIDInit(PIDInstance *pid, PID_Init_Config_s *config);
            float PIDCalculate(PIDInstance *pid, float measure, float ref);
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
                volatile uint32_t rx_seq;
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
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "robot_def.h"
#include "sentry_feed.h"

extern volatile SentryFeedCommand_s sentry_feed_cmd;
extern volatile SentryFeedStatus_s sentry_feed_status;
extern volatile SentryFeedDiag_s sentry_feed_diag;

int g_crit_depth = 0;
FDCAN_HandleTypeDef hfdcan1 = {1}, hfdcan2 = {2}, hfdcan3 = {3};
static DJIMotorInstance motors[8];
static CANInstance cans[8];
static DaemonInstance daemons[8];
static int16_t last_tx_cmd[8];
static int motor_count;
static uint32_t taken_rx_id;
static int sim_pid_enabled = 1;

void SCB_InvalidateDCache_by_Addr(void *addr, int32_t size) { (void)addr; (void)size; }
void SCB_CleanDCache_by_Addr(void *addr, int32_t size) { (void)addr; (void)size; }
uint8_t DaemonIsOnline(DaemonInstance *d) { return d->online; }

void PIDInit(PIDInstance *pid, PID_Init_Config_s *c)
{
    int r = pid->resets;
    memset(pid, 0, sizeof(*pid));
    pid->Kp = c->Kp; pid->Ki = c->Ki; pid->Kd = c->Kd;
    pid->MaxOut = c->MaxOut; pid->DeadBand = c->DeadBand;
    pid->Improve = c->Improve; pid->IntegralLimit = c->IntegralLimit;
    pid->resets = r + 1;
}

float PIDCalculate(PIDInstance *pid, float measure, float ref)
{
    const float dt = 0.001f;
    if (!isfinite(measure) || !isfinite(ref))
    {
        pid->Output = 0.0f;
        pid->ITerm = 0.0f;
        return 0.0f;
    }
    pid->Measure = measure;
    pid->Ref = ref;
    pid->Err = ref - measure;
    if (fabsf(pid->Err) > pid->DeadBand)
    {
        pid->Pout = pid->Kp * pid->Err;
        pid->ITerm = pid->Ki * pid->Err * dt;
        pid->Dout = pid->Kd * (pid->Err - pid->Last_Err) / dt;
        if (pid->Improve & PID_Integral_Limit)
        {
            float temp_out = pid->Pout + pid->Iout + pid->Dout;
            float temp_i = pid->Iout + pid->ITerm;
            if (fabsf(temp_out) > pid->MaxOut && pid->Err * pid->Iout > 0.0f)
                pid->ITerm = 0.0f;
            if (temp_i > pid->IntegralLimit) { pid->ITerm = 0.0f; pid->Iout = pid->IntegralLimit; }
            if (temp_i < -pid->IntegralLimit) { pid->ITerm = 0.0f; pid->Iout = -pid->IntegralLimit; }
        }
        pid->Iout += pid->ITerm;
        pid->Output = pid->Pout + pid->Iout + pid->Dout;
        if (pid->Output > pid->MaxOut) pid->Output = pid->MaxOut;
        if (pid->Output < -pid->MaxOut) pid->Output = -pid->MaxOut;
    }
    else
    {
        pid->Pout = 0.0f;
        pid->ITerm = 0.0f;
        pid->Dout = 0.0f;
        pid->Output = pid->Iout;
    }
    pid->Last_Measure = pid->Measure;
    pid->Last_Output = pid->Output;
    pid->Last_Err = pid->Err;
    return pid->Output;
}

DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *c)
{
    DJIMotorInstance *m = &motors[motor_count];
    memset(m, 0, sizeof(*m));
    m->motor_type = c->motor_type;
    m->motor_settings = c->controller_setting_init_config;
    PIDInit(&m->motor_controller.angle_PID, &c->controller_param_init_config.angle_PID);
    PIDInit(&m->motor_controller.speed_PID, &c->controller_param_init_config.speed_PID);
    PIDInit(&m->motor_controller.current_PID, &c->controller_param_init_config.current_PID);
    cans[motor_count].can_handle = c->can_init_config.can_handle;
    cans[motor_count].rx_id = 0x200u + c->can_init_config.tx_id;
    cans[motor_count].rx_len = 8;
    m->motor_can_instance = &cans[motor_count];
    m->daemon = &daemons[motor_count];
    daemons[motor_count].online = 1;
    m->stop_flag = MOTOR_ENALBED;
    motor_count++;
    return m;
}
void DJIMotorSetRef(DJIMotorInstance *m, float ref) { m->motor_controller.pid_ref = ref; }
void DJIMotorStop(DJIMotorInstance *m) { m->stop_flag = MOTOR_STOP; }
void DJIMotorEnable(DJIMotorInstance *m) { m->stop_flag = MOTOR_ENALBED; }
void DJIMotorOuterLoop(DJIMotorInstance *m, Closeloop_Type_e l) { m->motor_settings.outer_loop_type = l; }

static void DispatchComputePreCurrent(DJIMotorInstance *m)
{
    float ref = m->motor_controller.pid_ref;
    if (m->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
        ref *= -1.0f;
    if ((m->motor_settings.close_loop_type & ANGLE_LOOP) &&
        m->motor_settings.outer_loop_type == ANGLE_LOOP)
    {
        ref = PIDCalculate(&m->motor_controller.angle_PID, m->measure.total_angle, ref);
    }
    if ((m->motor_settings.close_loop_type & SPEED_LOOP) &&
        (m->motor_settings.outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
    {
        ref = PIDCalculate(&m->motor_controller.speed_PID, m->measure.speed_aps, ref);
    }
    m->motor_controller.pre_current_ref = ref;
}

static uint8_t Taken(const FDCAN_HandleTypeDef *bus, uint32_t rx_id)
{
    return bus == &hfdcan3 && rx_id == taken_rx_id;
}

void h_init(uint32_t taken)
{
    memset(motors, 0, sizeof motors);
    memset(last_tx_cmd, 0, sizeof last_tx_cmd);
    motor_count = 0;
    taken_rx_id = taken;
    g_crit_depth = 0;
    sim_pid_enabled = 1;
    SentryFeedInit(Taken);
}
void h_set_sim_pid(int en) { sim_pid_enabled = en; }
void h_motor_step_1ms(uint32_t now_ms)
{
    if (sim_pid_enabled)
    {
        for (int i = 0; i < motor_count; ++i)
            DispatchComputePreCurrent(&motors[i]);
    }
    SentryFeedMotorTick(now_ms);
    for (int i = 0; i < motor_count; ++i)
    {
        last_tx_cmd[i] = (motors[i].stop_flag == MOTOR_ENALBED)
                             ? (int16_t)motors[i].motor_controller.pre_current_ref
                             : 0;
    }
}
void h_task(uint32_t now_ms) { SentryFeedTask(now_ms); }
int h_crit_depth(void) { return g_crit_depth; }
int h_motor_count(void) { return motor_count; }
float h_ref(int i) { return motors[i].motor_controller.pid_ref; }
float h_speed_max_out(int i) { return motors[i].motor_controller.speed_PID.MaxOut; }
float h_speed_int_lim(int i) { return motors[i].motor_controller.speed_PID.IntegralLimit; }
int h_enabled(int i) { return motors[i].stop_flag == MOTOR_ENALBED; }
int h_outer(int i) { return motors[i].motor_settings.outer_loop_type; }
int h_rx(int i) { return (int)motors[i].motor_can_instance->rx_id; }
int h_bus(int i) { return motors[i].motor_can_instance->can_handle->index; }
int h_type(int i) { return motors[i].motor_type; }
int h_tx_cmd(int i) { return (int)last_tx_cmd[i]; }
void h_set_online(int i, int on) { daemons[i].online = (uint8_t)(on ? 1 : 0); }
void h_measure(int i, float speed_aps, float total_angle, int current, int advance_rx)
{
    motors[i].measure.speed_aps = speed_aps;
    motors[i].measure.total_angle = total_angle;
    motors[i].measure.real_current = (int16_t)current;
    motors[i].feed_cnt++;
    if (advance_rx)
        motors[i].rx_seq++;
}
void h_bump_rx(int i) { motors[i].rx_seq++; }
void h_usb_isr_disable(void) { SentryFeedNotifyUsbDisableFromIsr(); }
void h_pre_current(int i, float v) { motors[i].motor_controller.pre_current_ref = v; }
void h_cmd(uint32_t magic, uint32_t hb, int mode, int step, int rollers, int clear_fault, float irpm, float rrpm)
{
    SentryFeedCommand_s *c = (SentryFeedCommand_s *)&sentry_feed_cmd;
    c->magic = magic; c->heartbeat = hb; c->indexer_mode = (uint8_t)mode;
    c->step_request = (uint8_t)step; c->rollers_on = (uint8_t)rollers;
    c->reserved = (uint8_t)(clear_fault ? 1u : 0u);
    c->indexer_rpm = irpm; c->roller_rpm = rrpm;
}
void h_usb_cmd(uint32_t rx_ms, int enabled, int mode, int step, int rollers, int clear_fault,
               int disable_seen, float irpm, float rrpm)
{
    SentryFeedSetUsbCommandEx(rx_ms, (uint8_t)enabled, (uint8_t)mode, (uint8_t)step,
                              (uint8_t)rollers, (uint8_t)clear_fault, (uint8_t)disable_seen,
                              irpm, rrpm);
}
void h_referee_ex(uint32_t now_ms, int online, int state_online, int match_active, int pmm_on,
                  int pwr_cnt, int shot_cnt, int heat, int limit, int cooling, float speed)
{
    SentryFeedReferee_s r = {
        .referee_online = (uint8_t)online,
        .state_online = (uint8_t)state_online,
        .match_active = (uint8_t)match_active,
        .pmm_feed_power_on = (uint8_t)pmm_on,
        .power_counter = (uint8_t)pwr_cnt,
        .shot_counter = (uint8_t)shot_cnt,
        .barrel_heat = (uint16_t)heat,
        .barrel_heat_limit = (uint16_t)limit,
        .cooling_value = (uint16_t)cooling,
        .bullet_speed = speed,
    };
    SentryFeedSetReferee(now_ms, &r);
}
void h_referee(uint32_t now_ms, int online, int match_active, int pmm_on, int pwr_cnt, int shot_cnt,
               int heat, int limit, int cooling, float speed)
{
    h_referee_ex(now_ms, online, online, match_active, pmm_on, pwr_cnt, shot_cnt, heat, limit, cooling, speed);
}
uint32_t h_runtime_status(void)
{
    uint8_t flags = 0, rpm25 = 0; uint16_t steps = 0;
    SentryFeedGetRuntimeStatus(&flags, &steps, &rpm25);
    return (uint32_t)flags | ((uint32_t)steps << 8) | ((uint32_t)rpm25 << 24);
}
int h_status_u32(int field) { const uint32_t *p = &((const SentryFeedStatus_s *)&sentry_feed_status)->magic; return (int)p[field]; }
int h_reg(int slot) { return ((const SentryFeedStatus_s *)&sentry_feed_status)->motor[slot].registration; }
float h_status_rpm(int slot) { return ((const SentryFeedStatus_s *)&sentry_feed_status)->motor[slot].rpm; }
int h_status_cur(int slot) { return ((const SentryFeedStatus_s *)&sentry_feed_status)->motor[slot].current; }
float h_status_out(int slot) { return ((const SentryFeedStatus_s *)&sentry_feed_status)->motor[slot].output; }
uint32_t h_diag_u32(int idx)
{
    const SentryFeedDiag_s *d = (const SentryFeedDiag_s *)&sentry_feed_diag;
    switch (idx) {
        case 0: return d->magic;
        case 1: return d->version;
        case 2: return d->unjam_state;
        case 3: return d->unjam_level;
        case 4: return d->unjam_attempts;
        case 5: return d->inhibit_flags;
        case 6: return d->rollers_ready;
        case 7: return d->command_source;
        case 8: return d->pmm_latched_off;
        case 9: return d->total_unjams;
        case 10: return d->roller_shots_detected;
        case 11: return d->high_water_shots;
        case 12: return d->ref_shots_seen;
        default: return 0u;
    }
}
float h_diag_f(int idx)
{
    const SentryFeedDiag_s *d = (const SentryFeedDiag_s *)&sentry_feed_diag;
    switch (idx) {
        case 0: return d->indexer_logical_rpm;
        case 1: return d->indexer_logical_current;
        case 2: return d->indexer_logical_output;
        case 3: return d->dob_load;
        case 4: return d->dob_spike;
        case 5: return d->jam_energy;
        case 6: return d->rev_jam_energy;
        case 7: return d->est_heat;
        case 8: return d->heat_limit;
        default: return 0.0f;
    }
}
int h_sizeof_cmd(void) { return (int)sizeof(SentryFeedCommand_s); }
int h_sizeof_motor(void) { return (int)sizeof(SentryFeedMotorStatus_s); }
int h_sizeof_status(void) { return (int)sizeof(SentryFeedStatus_s); }
int h_sizeof_diag(void) { return (int)sizeof(SentryFeedDiag_s); }
"""

MAGIC = 0x46454544
DIAG_MAGIC = 0x46444947
IDX, RL, RR = 0, 1, 2
M_IDX, M_RL, M_RR = 0, 1, 2
PIECE_ROTOR_DEG = 36.0 * 36.0  # 1296 deg


def build_shared_lib(tmp: Path, tag: str, indexer_reverse: str = "MOTOR_DIRECTION_NORMAL") -> ctypes.CDLL:
    compiler = shutil.which("cc") or shutil.which("gcc")
    if compiler is None:
        raise unittest.SkipTest("no host C compiler")
    d = tmp / tag
    (d / "stubs").mkdir(parents=True)
    for name, body in make_stubs(indexer_reverse=indexer_reverse).items():
        (d / "stubs" / name).write_text(textwrap.dedent(body))
    (d / "harness.c").write_text(HARNESS)
    lib_path = d / f"libfeed_{tag}.so"
    result = subprocess.run(
        [compiler, "-std=c11", "-shared", "-fPIC", "-Wall", "-Wextra", "-Werror",
         "-Wno-unused-parameter", f"-I{d / 'stubs'}", f"-I{HEADER_DIR}",
         str(SOURCE), str(d / "harness.c"), "-lm", "-o", str(lib_path)],
        capture_output=True, text=True)
    if result.returncode != 0:
        raise RuntimeError(f"compile {tag} failed:\n{result.stderr}")
    L = ctypes.CDLL(str(lib_path))
    L.h_ref.restype = ctypes.c_float
    L.h_speed_max_out.restype = ctypes.c_float
    L.h_speed_int_lim.restype = ctypes.c_float
    L.h_status_rpm.restype = ctypes.c_float
    L.h_status_out.restype = ctypes.c_float
    L.h_diag_f.restype = ctypes.c_float
    L.h_diag_u32.restype = ctypes.c_uint32
    L.h_runtime_status.restype = ctypes.c_uint32
    L.h_init.argtypes = [ctypes.c_uint32]
    L.h_motor_step_1ms.argtypes = [ctypes.c_uint32]
    L.h_task.argtypes = [ctypes.c_uint32]
    L.h_measure.argtypes = [ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_int, ctypes.c_int]
    L.h_bump_rx.argtypes = [ctypes.c_int]
    L.h_pre_current.argtypes = [ctypes.c_int, ctypes.c_float]
    L.h_cmd.argtypes = [ctypes.c_uint32, ctypes.c_uint32, ctypes.c_int, ctypes.c_int,
                        ctypes.c_int, ctypes.c_int, ctypes.c_float, ctypes.c_float]
    L.h_usb_cmd.argtypes = [ctypes.c_uint32, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                            ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_float, ctypes.c_float]
    L.h_referee.argtypes = [ctypes.c_uint32, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                            ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                            ctypes.c_int, ctypes.c_float]
    L.h_referee_ex.argtypes = [ctypes.c_uint32, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                               ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                               ctypes.c_int, ctypes.c_int, ctypes.c_float]
    return L


class IndexerPlant:
    """1 kHz physical model of M2006 + 36:1 backlash + configurable jam walls."""

    def __init__(self, reverse: bool = False):
        self.sign = -1.0 if reverse else 1.0
        self.angle_deg = 0.0          # logical rotor angle (deg)
        self.omega_dps = 0.0          # logical rotor speed (deg/s)
        self.current_raw = 0.0        # logical current (raw C610 units)
        self.meas_spd = 0.0           # filtered speed_aps (EMA 0.85)
        self.meas_cur = 0.0           # filtered current (EMA 0.90)
        self.wall_deg: float | None = None
        self.wall_clears_below: float | None = None
        self.wall_hit = False
        self.rev_wall_deg: float | None = None
        self.slip_period_ms = 0
        self.t_ms = 0
        # M2006 rough rotor inertia in raw / (deg/s^2): 1000 raw -> ~45000 deg/s^2
        self.inv_j = 45.0
        self.viscous = 0.045
        self.coulomb = 220.0

    def step(self, phys_cmd: int) -> tuple[float, float, int]:
        self.t_ms += 1
        dt = 0.001
        cmd_logical = self.sign * float(phys_cmd)
        # C610 inner FOC current tracking (~2 ms time constant), clamped ±10000
        self.current_raw += 0.45 * (max(-10000.0, min(10000.0, cmd_logical)) - self.current_raw)

        # Normal tooth-passing bump every 1296 deg (~900 raw for ~80 deg window)
        phase = self.angle_deg % PIECE_ROTOR_DEG
        load = 900.0 if 500.0 <= phase <= 620.0 else 0.0

        # Viscous + Coulomb friction
        if abs(self.omega_dps) > 30.0:
            load += self.viscous * self.omega_dps + math.copysign(self.coulomb, self.omega_dps)

        # Clearable forward jam wall (models BB wedging; unlocks once hit and then backed off!)
        if self.wall_deg is not None and self.wall_hit and self.wall_clears_below is not None:
            if self.angle_deg <= self.wall_clears_below:
                self.wall_deg = None
                self.wall_clears_below = None
                self.wall_hit = False

        blocked_fwd = False
        if self.wall_deg is not None and self.angle_deg >= self.wall_deg:
            self.wall_hit = True
            # Optional intermittent slip: every slip_period_ms let it slip slightly for 4 ms
            slipping = (self.slip_period_ms > 0 and (self.t_ms % self.slip_period_ms) < 4)
            if slipping:
                self.wall_deg += 4.0  # tiny slip, still jammed
                load += 4200.0
            else:
                blocked_fwd = True
                if self.omega_dps > 0.0:
                    self.omega_dps = 0.0
                self.angle_deg = self.wall_deg

        blocked_rev = False
        if self.rev_wall_deg is not None and self.angle_deg <= self.rev_wall_deg:
            blocked_rev = True
            if self.omega_dps < 0.0:
                self.omega_dps = 0.0
            self.angle_deg = self.rev_wall_deg

        net = self.current_raw - load
        if blocked_fwd and net > 0.0:
            net = 0.0
        if blocked_rev and net < 0.0:
            net = 0.0

        self.omega_dps += net * self.inv_j * dt
        if blocked_fwd and self.omega_dps > 0.0:
            self.omega_dps = 0.0
        if blocked_rev and self.omega_dps < 0.0:
            self.omega_dps = 0.0
        self.angle_deg += self.omega_dps * dt

        # Convert back to physical ESC polarity and apply DJI decode EMA + int16 truncation
        phys_spd = self.sign * self.omega_dps
        phys_ang = self.sign * self.angle_deg
        phys_cur = self.sign * self.current_raw
        self.meas_spd = 0.15 * self.meas_spd + 0.85 * phys_spd
        self.meas_cur = 0.10 * self.meas_cur + 0.90 * phys_cur
        return self.meas_spd, phys_ang, int(self.meas_cur)


class FeedControlTest(unittest.TestCase):
    tmp = None
    lib_norm = None
    lib_rev = None

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix="feed-check-")
        d = Path(cls.tmp.name)
        cls.lib_norm = build_shared_lib(d, "normal", "MOTOR_DIRECTION_NORMAL")
        cls.lib_rev = build_shared_lib(d, "reverse", "MOTOR_DIRECTION_REVERSE")

    @classmethod
    def tearDownClass(cls):
        if cls.tmp:
            cls.tmp.cleanup()

    def setUp(self):
        self.L = self.lib_norm
        self._reset(self.L)

    def _reset(self, L):
        L.h_cmd(0, 0, 0, 0, 0, 0, 0.0, 0.0)
        L.h_init(0)
        self.now = 1000
        self.hb = 0
        # Seed initial CAN RX frames for all 3 motors so rx_seq >= 1
        for i in range(3):
            L.h_measure(i, 0.0, 0.0, 0, 1)
        self.step_ms(5, L=L)

    def step_ms(self, total_ms: int = 5, *, L=None, run_task: bool = True, refresh_rx: bool = True):
        L = L or self.L
        for _ in range(total_ms):
            self.now = (self.now + 1) & 0xFFFFFFFF
            if refresh_rx:
                for i in range(3):
                    L.h_bump_rx(i)
            if run_task and (self.now % 5 == 0):
                L.h_task(self.now)
            L.h_motor_step_1ms(self.now)
        if run_task:
            L.h_task(self.now)

    def jlink_cmd(self, mode=0, step=0, rollers=0, clear_fault=0, irpm=0.0, rrpm=0.0, beats=2, L=None):
        L = L or self.L
        for _ in range(beats):
            self.hb += 1
            L.h_cmd(MAGIC, self.hb, mode, step, rollers, clear_fault, irpm, rrpm)
            self.step_ms(5, L=L)

    def spin_up_rollers(self, rpm: float = 1500.0, hold_ms: int = 80, L=None):
        L = L or self.L
        # ROLLER_L is REVERSE, ROLLER_R is NORMAL
        for _ in range(hold_ms):
            self.now = (self.now + 1) & 0xFFFFFFFF
            L.h_measure(M_RL, -rpm * 6.0, 0.0, -400, 1)
            L.h_measure(M_RR, rpm * 6.0, 0.0, 400, 1)
            L.h_measure(M_IDX, 0.0, 0.0, 0, 1)
            if self.now % 5 == 0:
                L.h_task(self.now)
            L.h_motor_step_1ms(self.now)
        L.h_task(self.now)

    # --- 1. ABI & Negative Builds -------------------------------------------
    def test_abi_sizes_and_negative_builds(self):
        self.assertEqual(self.L.h_sizeof_cmd(), 20)
        self.assertEqual(self.L.h_sizeof_motor(), 28)
        self.assertEqual(self.L.h_sizeof_status(), 112)
        self.assertEqual(self.L.h_sizeof_diag(), 76)
        self.assertEqual(self.L.h_diag_u32(0), DIAG_MAGIC)
        self.assertEqual(self.L.h_diag_u32(1), 1)
        self.assertEqual(self.L.h_crit_depth(), 0)

        compiler = shutil.which("cc") or shutil.which("gcc")
        for tag, fe, nav2 in (("disabled", 0, 1), ("non_nav2", 1, 0)):
            d = Path(self.tmp.name) / f"neg_{tag}"
            (d / "stubs").mkdir(parents=True)
            for name, body in make_stubs(feed_enabled=fe, nav2_control=nav2).items():
                (d / "stubs" / name).write_text(textwrap.dedent(body))
            driver = d / "main.c"
            driver.write_text(textwrap.dedent("""
                #include "sentry_feed.h"
                int g_crit_depth = 0;
                FDCAN_HandleTypeDef hfdcan1 = {1}, hfdcan2 = {2}, hfdcan3 = {3};
                void SCB_InvalidateDCache_by_Addr(void *a, int32_t s) { (void)a; (void)s; }
                void SCB_CleanDCache_by_Addr(void *a, int32_t s) { (void)a; (void)s; }
                int main(void) {
                    uint8_t f = 0xAA, r = 0xBB; uint16_t st = 0xCCDD;
                    SentryFeedReferee_s ref = {0};
                    SentryFeedInit(0);
                    SentryFeedSetUsbCommand(0, 1, 1, 0, 1, 10.0f, 1000.0f);
                    SentryFeedSetUsbCommandEx(0, 1, 1, 0, 1, 0, 0, 10.0f, 1000.0f);
                    SentryFeedNotifyUsbDisableFromIsr();
                    SentryFeedSetReferee(0, &ref);
                    SentryFeedMotorTick(1);
                    SentryFeedTask(5);
                    if (SentryFeedUsesRxId(&hfdcan3, 0x206) != 0) return 1;
                    if (SentryFeedOnlineBitmap() != 0) return 2;
                    SentryFeedGetRuntimeStatus(&f, &st, &r);
                    if (f != 0 || st != 0 || r != 0) return 3;
                    return 0;
                }
            """))
            out = d / "test_bin"
            res = subprocess.run(
                [compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
                 "-Wno-unused-parameter", f"-I{d / 'stubs'}", f"-I{HEADER_DIR}",
                 str(SOURCE), str(driver), "-lm", "-o", str(out)],
                capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, f"negative build {tag} failed:\n{res.stderr}")
            run = subprocess.run([str(out)], capture_output=True, text=True)
            self.assertEqual(run.returncode, 0, f"negative binary {tag} returned non-zero")

    # --- 2. Registration & Conflicts ----------------------------------------
    def test_registration_and_id_conflict(self):
        self.assertEqual(self.L.h_motor_count(), 3)
        self.assertEqual([self.L.h_rx(i) for i in range(3)], [0x206, 0x201, 0x203])
        self.assertEqual([self.L.h_bus(i) for i in range(3)], [3, 3, 3])
        self.assertEqual([self.L.h_type(i) for i in range(3)], [3, 2, 2])
        self.assertEqual([self.L.h_reg(i) for i in range(3)], [1, 1, 1])
        for i in range(3):
            self.assertFalse(self.L.h_enabled(i))

        self.L.h_init(0x203)  # roller R clash
        self.assertEqual(self.L.h_motor_count(), 2)
        self.assertEqual(self.L.h_reg(RR), 2)
        self.assertEqual(self.L.h_reg(IDX), 1)
        self.assertEqual(self.L.h_reg(RL), 1)

    # --- 3. Lease, Wraparound, Handover & 1 kHz Timeout Enforcement (B5) ----
    def test_lease_boundaries_wraparound_and_1khz_timeout(self):
        # Start near UINT32_MAX to exercise wraparound
        self.now = 0xFFFFFF90
        self.L.h_usb_cmd(self.now, 1, 0, 0, 1, 0, 0, 0.0, 1500.0)
        self.step_ms(5, run_task=False)  # ROBOTTASK NOT called!
        self.assertTrue(self.L.h_enabled(M_RL))

        # Age = 299 ms -> still active across wraparound
        self.step_ms(294, run_task=False)
        self.assertTrue(self.L.h_enabled(M_RL), "active at 299 ms across UINT32_MAX")
        # Age = 300 ms -> exact boundary accepted
        self.step_ms(1, run_task=False)
        self.assertTrue(self.L.h_enabled(M_RL), "active at exact 300 ms")
        # Age = 301 ms -> expired inside 1 kHz hook even with ROBOTTASK stalled (B5)!
        self.step_ms(1, run_task=False)
        self.assertFalse(self.L.h_enabled(M_RL), "stopped at 301 ms in 1 kHz hook")
        self.assertEqual(self.L.h_tx_cmd(M_RL), 0)

    def test_jlink_session_reset_and_explicit_handover(self):
        # First J-Link session activates on 2nd heartbeat
        self.L.h_cmd(MAGIC, 7, 0, 0, 1, 0, 0.0, 1500.0)
        self.step_ms(5)
        self.assertFalse(self.L.h_enabled(M_RL), "first heartbeat only arms")
        self.L.h_cmd(MAGIC, 8, 0, 0, 1, 0, 0.0, 1500.0)
        self.step_ms(5)
        self.assertTrue(self.L.h_enabled(M_RL))

        # Pre-existing USB command sits underneath
        self.L.h_usb_cmd(self.now, 1, 0, 0, 1, 0, 0, 0.0, 2000.0)
        self.step_ms(5)
        self.assertAlmostEqual(self.L.h_ref(M_RL), 1500.0 * 6.0, msg="J-Link overrides USB")

        # Release J-Link (magic=0): must NOT silently revive the sitting USB command!
        self.L.h_cmd(0, 8, 0, 0, 0, 0, 0.0, 0.0)
        self.step_ms(5)
        self.assertFalse(self.L.h_enabled(M_RL), "releasing J-Link must not revive stale USB")

        # Starting a SECOND J-Link session with an unchanged heartbeat must NOT activate!
        self.L.h_cmd(MAGIC, 99, 0, 0, 1, 0, 0.0, 1500.0)
        self.step_ms(20)
        self.assertFalse(self.L.h_enabled(M_RL), "unchanged first hb of new session must not activate")
        self.L.h_cmd(MAGIC, 100, 0, 0, 1, 0, 0.0, 1500.0)
        self.step_ms(5)
        self.assertTrue(self.L.h_enabled(M_RL))

    def test_sticky_usb_disable_dominates_rapid_enable(self):
        self.L.h_usb_cmd(self.now, 1, 0, 0, 1, 0, 0, 0.0, 1500.0)
        self.step_ms(5)
        self.assertTrue(self.L.h_enabled(M_RL))
        # Simulate ISR seeing a disable frame overwritten by an enable before ROBOTTASK ran
        self.L.h_usb_cmd(self.now, 1, 0, 0, 1, 0, 1, 0.0, 1500.0)
        self.step_ms(5)
        self.assertFalse(self.L.h_enabled(M_RL), "sticky disable must dominate")
        # A genuinely newer enabled packet re-enables cleanly
        self.L.h_usb_cmd(self.now, 1, 0, 0, 1, 0, 0, 0.0, 1500.0)
        self.step_ms(5)
        self.assertTrue(self.L.h_enabled(M_RL))

    # --- 4. Roller-Ready Interlock (80%/65% hysteresis, 60 ms, J-Link bypass) -
    def test_roller_interlock_hysteresis_and_usb_gate(self):
        # USB forward feed with rollers_on=0 MUST be inhibited (no cold-roller bypass on USB)
        self.L.h_usb_cmd(self.now, 1, 1, 0, 0, 0, 0, 20.0, 0.0)
        self.step_ms(10)
        self.assertFalse(self.L.h_enabled(M_IDX))
        self.assertTrue(self.L.h_diag_u32(5) & 0x04)  # INHIBIT_ROLLERS
        self.assertTrue((self.L.h_runtime_status() & 0x40) != 0)  # 0x83 bit 6 inhibited

        # USB rollers_on=1 with roller_rpm=0 must NOT pass ready check
        self.L.h_usb_cmd(self.now, 1, 1, 0, 1, 0, 0, 20.0, 0.0)
        self.step_ms(80)
        self.assertFalse(self.L.h_enabled(M_IDX))
        self.assertEqual(self.L.h_diag_u32(6), 0)

        # USB rollers_on=1 at 1500 rpm: rollers at 0 rpm -> still inhibited
        self.L.h_usb_cmd(self.now, 1, 1, 0, 1, 0, 0, 20.0, 1500.0)
        self.step_ms(30)
        self.assertFalse(self.L.h_enabled(M_IDX))

        # Wrong-sign roller feedback (-1500 instead of +1500) -> NOT ready
        for _ in range(80):
            self.now += 1
            self.L.h_measure(M_RL, +1500.0 * 6.0, 0.0, 0, 1)  # inverted logical
            self.L.h_measure(M_RR, -1500.0 * 6.0, 0.0, 0, 1)
            self.L.h_motor_step_1ms(self.now)
        self.assertEqual(self.L.h_diag_u32(6), 0)

        # Spin both rollers to >= 80% (1250 rpm) for 60 ms -> ready!
        self.L.h_usb_cmd(self.now, 1, 1, 0, 1, 0, 0, 20.0, 1500.0)
        self.spin_up_rollers(1250.0, 70)
        self.assertEqual(self.L.h_diag_u32(6), 1)
        self.assertTrue(self.L.h_enabled(M_IDX))
        self.assertEqual(self.L.h_outer(M_IDX), 2)
        self.assertAlmostEqual(self.L.h_ref(M_IDX), 20.0 * 36.0 * 6.0)
        self.assertEqual(self.L.h_runtime_status() & 0x40, 0)

        # Hysteresis: dip to 70% (1050 rpm, between 65% and 80%) -> stays ready!
        self.L.h_usb_cmd(self.now, 1, 1, 0, 1, 0, 0, 20.0, 1500.0)
        self.spin_up_rollers(1050.0, 20)
        self.assertEqual(self.L.h_diag_u32(6), 1)

        # Dip below 65% (900 rpm) -> drops out immediately and inhibits indexer!
        self.L.h_usb_cmd(self.now, 1, 1, 0, 1, 0, 0, 20.0, 1500.0)
        self.spin_up_rollers(900.0, 5)
        self.assertEqual(self.L.h_diag_u32(6), 0)
        self.assertFalse(self.L.h_enabled(M_IDX))

    def test_jlink_bench_bypass_and_status_signs(self):
        # J-Link with rollers_on=0 bypasses roller interlock for bench testing
        self.jlink_cmd(mode=1, rollers=0, irpm=20.0)
        self.assertTrue(self.L.h_enabled(M_IDX))
        self.assertAlmostEqual(self.L.h_ref(M_IDX), 20.0 * 36.0 * 6.0)

        # Reverse roller L: logical rpm follows sign, raw current preserves 112B ABI
        self.L.h_measure(M_RL, 600.0, 0.0, 1234, 1)  # REVERSE -> logical -100 rpm
        self.L.h_measure(M_RR, 600.0, 0.0, 1234, 1)  # NORMAL  -> logical +100 rpm
        self.step_ms(5)
        self.assertAlmostEqual(self.L.h_status_rpm(RL), -100.0)
        self.assertAlmostEqual(self.L.h_status_rpm(RR), +100.0)
        self.assertEqual(self.L.h_status_cur(RL), 1234)  # ABI raw polarity preserved

    # --- 5. Offline / PMM-Off Step Discard & Angle-Jump Immunity (B1) -------
    def test_offline_and_pmm_off_discard_steps_and_ignore_angle_jump(self):
        # Spin up rollers via USB
        self.L.h_usb_cmd(self.now, 1, 2, 0, 1, 0, 0, 0.0, 1500.0)
        self.spin_up_rollers(1500.0, 75)
        self.assertEqual(self.L.h_diag_u32(6), 1)

        # Take indexer offline and send 5 step requests + jump total_angle by +5000 deg
        self.L.h_set_online(M_IDX, 0)
        for s in range(1, 6):
            self.L.h_usb_cmd(self.now, 1, 2, s, 1, 0, 0, 0.0, 1500.0)
            self.step_ms(5)
        self.assertEqual(self.L.h_status_u32(4), 0, "steps must not accumulate offline")

        # Reconnect indexer at jumped angle 5000 deg: must hold 5000 deg (zero surprise motion!)
        self.L.h_measure(M_IDX, 0.0, 5000.0, 0, 1)
        self.L.h_set_online(M_IDX, 1)
        self.L.h_usb_cmd(self.now, 1, 2, 5, 1, 0, 0, 0.0, 1500.0)
        self.step_ms(10)
        self.assertAlmostEqual(self.L.h_ref(M_IDX), 5000.0)
        self.assertEqual(self.L.h_status_u32(4), 0)

        # Now PMM cuts shooter 24V -> latches off even if referee then drops offline!
        self.L.h_referee(self.now, 1, 1, 0, 1, 0, 0, 200, 40, 23.0)
        self.L.h_usb_cmd(self.now, 1, 2, 6, 1, 0, 0, 0.0, 1500.0)
        self.step_ms(10)
        self.assertFalse(self.L.h_enabled(M_IDX))
        self.assertFalse(self.L.h_enabled(M_RL))
        self.assertEqual(self.L.h_diag_u32(8), 1)  # pmm_latched_off
        # Referee drops offline -> PMM off MUST stay latched!
        self.L.h_referee(self.now, 0, 1, 0, 1, 0, 0, 200, 40, 23.0)
        self.L.h_usb_cmd(self.now, 1, 2, 7, 1, 0, 0, 0.0, 1500.0)
        self.step_ms(10)
        self.assertEqual(self.L.h_diag_u32(8), 1)
        self.assertFalse(self.L.h_enabled(M_IDX))
        self.assertEqual(self.L.h_status_u32(4), 0)

    # --- 6. Dual-Roller Simultaneous Shot Detector (Diagnostic Only) --------
    def test_dual_roller_shot_detector_requires_both_rollers(self):
        self.L.h_usb_cmd(self.now, 1, 0, 0, 1, 0, 0, 0.0, 2000.0)
        self.spin_up_rollers(2000.0, 120)
        self.assertEqual(self.L.h_diag_u32(6), 1)
        self.assertEqual(self.L.h_diag_u32(10), 0)

        # Single-roller dip only -> MUST NOT count as shot!
        for _ in range(5):
            self.now += 1
            self.L.h_measure(M_RL, -1750.0 * 6.0, 0.0, -1500, 1)  # dip + cur pulse
            self.L.h_measure(M_RR, +2000.0 * 6.0, 0.0, +400, 1)   # unchanged!
            self.L.h_motor_step_1ms(self.now)
        self.assertEqual(self.L.h_diag_u32(10), 0, "single roller dip must be rejected")

        # Both rollers dip simultaneously for 4 ms -> counts exactly 1 shot (25 ms refractory)!
        for _ in range(4):
            self.now += 1
            self.L.h_measure(M_RL, -1780.0 * 6.0, 0.0, -1400, 1)
            self.L.h_measure(M_RR, +1780.0 * 6.0, 0.0, +1400, 1)
            self.L.h_motor_step_1ms(self.now)
        self.L.h_task(self.now)
        self.assertEqual(self.L.h_diag_u32(10), 1)

    # --- 7. 1 kHz Physics Digital Twin (BOTH NORMAL & REVERSE Polarity!) ----
    def _run_plant_step(self, L, plant: IndexerPlant, refresh_rx: bool = True):
        self.now = (self.now + 1) & 0xFFFFFFFF
        spd, ang, cur = plant.step(L.h_tx_cmd(M_IDX))
        L.h_measure(M_IDX, spd, ang, cur, 1 if refresh_rx else 0)
        if self.now % 5 == 0:
            L.h_task(self.now)
        L.h_motor_step_1ms(self.now)

    def _verify_physics_suite(self, L, reverse: bool):
        self._reset(L)
        plant = IndexerPlant(reverse=reverse)

        # A. Healthy forward 20 rpm (output) for 400 ms -> ZERO false jam detections!
        self.jlink_cmd(mode=1, rollers=0, irpm=20.0, beats=2, L=L)
        for k in range(400):
            if k % 50 == 0:
                self.hb += 1
                L.h_cmd(MAGIC, self.hb, 1, 0, 0, 0, 20.0, 0.0)
            self._run_plant_step(L, plant)
        self.assertEqual(L.h_diag_u32(9), 0, f"false jam during healthy feed (rev={reverse})")
        self.assertGreater(plant.angle_deg, 1000.0)

        # B. Healthy manual reverse -15 rpm for 250 ms -> ZERO false jam detections!
        for k in range(250):
            if k % 50 == 0:
                self.hb += 1
                L.h_cmd(MAGIC, self.hb, 1, 0, 0, 0, -15.0, 0.0)
            self._run_plant_step(L, plant)
        self.assertEqual(L.h_diag_u32(9), 0, f"false jam during healthy reverse (rev={reverse})")
        self.assertEqual(L.h_status_u32(5), 0)

        # C. Dynamic clearable jam -> L1 micro-backoff (0.40 tooth) clears wall -> recovers & resets retries!
        plant.wall_deg = plant.angle_deg + 200.0
        plant.wall_clears_below = plant.wall_deg - 360.0  # unlocks after backing off 360 deg (< 518 deg L1)
        jam_detected = False
        jam_start_ms = None
        detect_latency_ms = None
        for k in range(1200):
            if k % 50 == 0:
                self.hb += 1
                L.h_cmd(MAGIC, self.hb, 1, 0, 0, 0, 20.0, 0.0)
            self._run_plant_step(L, plant)
            if plant.wall_deg is not None and plant.angle_deg >= plant.wall_deg - 1.0 and jam_start_ms is None:
                jam_start_ms = self.now
            if not jam_detected and L.h_diag_u32(9) >= 1:
                jam_detected = True
                detect_latency_ms = self.now - (jam_start_ms or self.now)
        self.assertTrue(jam_detected, f"dynamic jam not detected (rev={reverse})")
        self.assertLess(detect_latency_ms, 130, f"detection too slow: {detect_latency_ms} ms")
        self.assertIsNone(plant.wall_deg, "L1 micro-backoff failed to clear elastic wall")
        self.assertEqual(L.h_status_u32(5), 0, "should recover cleanly without latching L3")
        # After > 1.5 teeth clean forward progress, unjam_attempts must reset to 0!
        self.assertEqual(L.h_diag_u32(4), 0, "attempts must reset after 1.5 teeth clean travel")
        # Nominal PID caps preserved
        self.assertAlmostEqual(L.h_speed_max_out(M_IDX), 5000.0)
        self.assertAlmostEqual(L.h_speed_int_lim(M_IDX), 3000.0)

        # D. Intermittent half-jam slip -> leaky integrator MUST still trip!
        unjams_before = L.h_diag_u32(9)
        plant.wall_deg = plant.angle_deg + 50.0
        plant.wall_clears_below = plant.wall_deg - 350.0
        plant.slip_period_ms = 20  # slips 4 ms every 20 ms!
        for k in range(400):
            if k % 50 == 0:
                self.hb += 1
                L.h_cmd(MAGIC, self.hb, 1, 0, 0, 0, 20.0, 0.0)
            self._run_plant_step(L, plant)
        plant.slip_period_ms = 0
        self.assertGreater(L.h_diag_u32(9), unjams_before, f"intermittent slip missed (rev={reverse})")

        # E. Stale RX -> NO jam detection even at high current!
        self._reset(L)
        plant2 = IndexerPlant(reverse=reverse)
        self.jlink_cmd(mode=1, rollers=0, irpm=20.0, beats=2, L=L)
        for k in range(150):
            if k % 50 == 0:
                self.hb += 1
                L.h_cmd(MAGIC, self.hb, 1, 0, 0, 0, 20.0, 0.0)
            # Freeze rx_seq (refresh_rx=False) while stuck at 5000 raw
            self.now += 1
            L.h_measure(M_IDX, 0.0, 0.0, int(plant2.sign * 5000), 0)
            if self.now % 5 == 0:
                L.h_task(self.now)
            L.h_motor_step_1ms(self.now)
        self.assertEqual(L.h_diag_u32(9), 0, "stale RX must never trigger jam")

    def test_physics_twin_normal_and_reverse_polarities(self):
        self._verify_physics_suite(self.lib_norm, reverse=False)
        self._verify_physics_suite(self.lib_rev, reverse=True)

    # --- 8. L1 -> L2 -> L2 -> L3 Escalation, Bidirectional Bounce & Ack -----
    def test_escalation_compliant_bounce_and_explicit_ack(self):
        plant = IndexerPlant(reverse=False)
        # Spin up rollers over USB
        self.L.h_usb_cmd(self.now, 1, 1, 0, 1, 0, 0, 20.0, 1500.0)
        self.spin_up_rollers(1500.0, 75)

        # Permanent forward wall + close reverse wall (bidirectional jam -> tests compliant bounce!)
        plant.wall_deg = 200.0
        plant.wall_clears_below = None
        plant.rev_wall_deg = 160.0  # reverse also jams almost immediately!

        levels_seen = set()
        for k in range(1500):
            if k % 50 == 0:
                self.L.h_usb_cmd(self.now, 1, 1, 0, 1, 0, 0, 20.0, 1500.0)
            # Keep rollers spinning so interlock stays ready
            self.L.h_measure(M_RL, -1500.0 * 6.0, 0.0, -400, 1)
            self.L.h_measure(M_RR, +1500.0 * 6.0, 0.0, +400, 1)
            self._run_plant_step(self.L, plant)
            levels_seen.add(self.L.h_diag_u32(3))
            if self.L.h_status_u32(5) == 1:
                break

        self.assertIn(1, levels_seen, "must attempt L1")
        self.assertIn(2, levels_seen, "must escalate to L2")
        self.assertEqual(self.L.h_status_u32(5), 1, "must latch L3 hard jam")
        self.assertEqual(self.L.h_diag_u32(2), 3)  # UNJAM_HARD_JAM
        self.assertFalse(self.L.h_enabled(M_IDX))

        # Ordinary USB STOP (clear_fault=0) MUST NOT clear L3 (fixes B4!)
        for _ in range(120):
            self.L.h_usb_cmd(self.now, 1, 0, 0, 1, 0, 0, 0.0, 1500.0)
            self.step_ms(10)
        self.assertEqual(self.L.h_status_u32(5), 1, "ordinary USB STOP must not clear L3")

        # Explicit clear_fault=1 + STOP after cooldown (>= 500 ms already elapsed) CLEARS L3!
        self.L.h_usb_cmd(self.now, 1, 0, 0, 1, 1, 0, 0.0, 1500.0)
        self.step_ms(10)
        self.assertEqual(self.L.h_status_u32(5), 0, "explicit clear_fault+STOP must clear L3")
        self.assertFalse(self.L.h_enabled(M_IDX), "clearing fault must leave indexer stopped")

    # --- 9. STEP Mode Recovery, 2-Piece Lead Cap & Abort on STOP ------------
    def test_step_mode_recovery_lead_cap_and_stop_abort(self):
        plant = IndexerPlant(reverse=False)
        self.jlink_cmd(mode=2, step=0, rollers=0, beats=2)
        # Queue 4 rapid steps while stationary -> lead must cap at 2 pieces!
        for s in range(1, 5):
            self.hb += 1
            self.L.h_cmd(MAGIC, self.hb, 2, s, 0, 0, 0.0, 0.0)
            self.step_ms(5)
        self.assertEqual(self.L.h_status_u32(4), 2, "STEP lead must cap at 2 pieces")
        self.assertAlmostEqual(self.L.h_ref(M_IDX), 2.0 * PIECE_ROTOR_DEG)

        # Jam halfway through piece 1, clear on L1 backoff, confirm recovery completes target
        plant.wall_deg = 400.0
        plant.wall_clears_below = 50.0
        saw_backoff = False
        for k in range(900):
            if k % 50 == 0:
                self.hb += 1
                self.L.h_cmd(MAGIC, self.hb, 2, 4, 0, 0, 0.0, 0.0)
            self._run_plant_step(self.L, plant)
            if self.L.h_diag_u32(2) == 1:
                saw_backoff = True
        self.assertTrue(saw_backoff, "STEP jam must enter backoff")
        self.assertGreater(plant.angle_deg, 2.0 * PIECE_ROTOR_DEG - 100.0)

        # Trigger another jam and send STOP mid-backoff -> must abort immediately!
        plant.wall_deg = plant.angle_deg + 100.0
        plant.wall_clears_below = None
        self.hb += 1
        self.L.h_cmd(MAGIC, self.hb, 2, 5, 0, 0, 0.0, 0.0)
        for k in range(300):
            if k % 50 == 0:
                self.hb += 1
                self.L.h_cmd(MAGIC, self.hb, 2, 5, 0, 0, 0.0, 0.0)
            self._run_plant_step(self.L, plant)
            if self.L.h_diag_u32(2) == 1:
                break
        self.assertEqual(self.L.h_diag_u32(2), 1)
        self.hb += 1
        self.L.h_cmd(MAGIC, self.hb, 0, 5, 0, 0, 0.0, 0.0)
        self.step_ms(10)
        self.assertEqual(self.L.h_diag_u32(2), 0)
        self.assertFalse(self.L.h_enabled(M_IDX))

    # --- 10. Local Delay-Compensated Heat Governor & Mid-Match Loss ---------
    def test_local_heat_governor_no_double_count_and_mid_match_loss(self):
        plant = IndexerPlant(reverse=False)
        self.L.h_usb_cmd(self.now, 1, 1, 0, 1, 0, 0, 50.0, 1500.0)
        self.spin_up_rollers(1500.0, 75)

        # Referee online, match active, heat=150 / limit=200 (rem=50 -> in taper zone [25, 60]), cool=20/s
        self.L.h_referee(self.now, 1, 1, 1, 1, 0, 150, 200, 20, 23.5)
        self.L.h_usb_cmd(self.now, 1, 1, 0, 1, 0, 0, 50.0, 1500.0)
        self.step_ms(5)
        # Tapered speed reference must be strictly below requested 50 output rpm!
        ref_output_rpm = self.L.h_ref(M_IDX) / (36.0 * 6.0)
        self.assertGreater(ref_output_rpm, 5.0)
        self.assertLess(ref_output_rpm, 50.0)

        # Drop referee offline mid-match -> MUST keep holding limit=200 and estimating heat!
        self.L.h_referee(self.now, 0, 0, 1, 1, 0, 0, 0, 0, 0.0)
        # Advance 3 teeth (3 * 1296 deg) -> est_heat jumps from ~150 to ~180 (rem=20 < 25) -> INHIBITED!
        for k in range(30):
            self.now += 1
            self.L.h_measure(M_RL, -1500.0 * 6.0, 0.0, -400, 1)
            self.L.h_measure(M_RR, +1500.0 * 6.0, 0.0, +400, 1)
            ang = (k + 1) * (3.2 * PIECE_ROTOR_DEG / 30.0)
            self.L.h_measure(M_IDX, 5000.0, ang, 1200, 1)
            self.L.h_motor_step_1ms(self.now)
        self.L.h_task(self.now)
        self.assertEqual(self.L.h_diag_u32(11), 3, "3 high-water teeth counted")
        self.assertTrue(self.L.h_diag_u32(5) & 0x08, "INHIBIT_HEAT must engage mid-match even if ref drops")
        self.assertFalse(self.L.h_enabled(M_IDX))

        # Backoff below high-water and re-advance must NOT double-count heat!
        shots_before = self.L.h_diag_u32(11)
        self.L.h_measure(M_IDX, -1000.0, 2.0 * PIECE_ROTOR_DEG, -500, 1)
        self.step_ms(5)
        self.L.h_measure(M_IDX, +1000.0, 3.0 * PIECE_ROTOR_DEG, +500, 1)
        self.step_ms(5)
        self.assertEqual(self.L.h_diag_u32(11), shots_before, "re-crossing backed-off angle must not double count")

    # --- 11. Round-2 Safety Regressions (Claude + Codex) --------------------
    def test_r2_p0_usb_isr_disable_dominates_all_sources_with_robottask_paused(self):
        # Active USB command -> ISR disable stops output on next 1 kHz tick even with ROBOTTASK paused!
        self.L.h_usb_cmd(self.now, 1, 0, 0, 1, 0, 0, 0.0, 1500.0)
        self.step_ms(5, run_task=False)
        self.assertTrue(self.L.h_enabled(M_RL))
        self.L.h_usb_isr_disable()
        self.step_ms(1, run_task=False)
        self.assertFalse(self.L.h_enabled(M_RL))
        self.assertEqual(self.L.h_tx_cmd(M_RL), 0)

        # Active J-Link session -> USB ISR disable ALSO dominates J-Link on the very next 1 kHz tick!
        self.jlink_cmd(mode=1, rollers=0, irpm=20.0, beats=2)
        self.assertTrue(self.L.h_enabled(M_IDX))
        self.L.h_usb_isr_disable()
        self.step_ms(1, run_task=False)
        self.assertFalse(self.L.h_enabled(M_IDX))
        self.assertEqual(self.L.h_tx_cmd(M_IDX), 0)

    def test_r2_p0_pmm_off_latches_from_state_online_during_heat_outage(self):
        self.L.h_usb_cmd(self.now, 1, 1, 0, 1, 0, 0, 20.0, 1500.0)
        self.spin_up_rollers(1500.0, 75)
        self.assertTrue(self.L.h_enabled(M_IDX))

        # 0x0202 heat packet lost (referee_online=0), but 0x0201 state_online=1 reports PMM 24V OFF!
        self.L.h_referee_ex(self.now, 0, 1, 1, 0, 0, 0, 0, 200, 40, 0.0)
        self.step_ms(5)
        self.assertEqual(self.L.h_diag_u32(8), 1, "PMM off must latch from 0x0201 state_online alone")
        self.assertFalse(self.L.h_enabled(M_IDX))
        self.assertFalse(self.L.h_enabled(M_RL))

    def test_r2_p1_reverse_rollers_not_ready_and_slow_speed_stall_trips(self):
        # Negative roller target tracking -1500 rpm MUST NOT qualify rollers_ready!
        self.L.h_usb_cmd(self.now, 1, 1, 0, 1, 0, 0, 20.0, -1500.0)
        self.spin_up_rollers(-1500.0, 90)
        self.assertEqual(self.L.h_diag_u32(6), 0, "reverse rollers must never qualify ready")
        self.assertFalse(self.L.h_enabled(M_IDX))

        # Slow forward SPEED (3.0 output rpm < 5.3 rpm OMEGA_MIN) blocked -> low_speed_stall_ms trips!
        self._reset(self.L)
        plant = IndexerPlant(reverse=False)
        plant.wall_deg = 20.0
        plant.wall_clears_below = None
        self.jlink_cmd(mode=1, rollers=0, irpm=3.0, beats=2)
        tripped = False
        for k in range(500):
            if k % 50 == 0:
                self.hb += 1
                self.L.h_cmd(MAGIC, self.hb, 1, 0, 0, 0, 3.0, 0.0)
            self._run_plant_step(self.L, plant)
            if self.L.h_diag_u32(9) >= 1:
                tripped = True
                break
        self.assertTrue(tripped, "slow SPEED (<5.3 rpm) stall must trigger anti-jam backoff")

    def test_r2_p1_l3_requires_rising_edge_clear_and_rejects_ordinary_jlink_stop(self):
        plant = IndexerPlant(reverse=False)
        plant.wall_deg = 50.0
        plant.rev_wall_deg = 20.0
        self.jlink_cmd(mode=1, rollers=0, irpm=20.0, beats=2)
        for k in range(1500):
            if k % 50 == 0:
                self.hb += 1
                # Hold clear_fault=1 ALREADY during jam -> must NOT auto-clear!
                self.L.h_cmd(MAGIC, self.hb, 1, 0, 0, 1, 20.0, 0.0)
            self._run_plant_step(self.L, plant)
            if self.L.h_status_u32(5) == 1:
                break
        self.assertEqual(self.L.h_status_u32(5), 1, "L3 must latch")

        # Held clear_fault=1 + STOP for 800 ms without dropping clear_fault to 0 first -> MUST stay latched!
        for _ in range(16):
            self.hb += 1
            self.L.h_cmd(MAGIC, self.hb, 0, 0, 0, 1, 0.0, 0.0)
            self.step_ms(50)
        self.assertEqual(self.L.h_status_u32(5), 1, "held clear_fault=1 without rising edge must not clear")

        # Ordinary J-Link STOP with clear_fault=0 for 1200 ms -> MUST NOT clear (jlink_stop_ack removed)!
        for _ in range(24):
            self.hb += 1
            self.L.h_cmd(MAGIC, self.hb, 0, 0, 0, 0, 0.0, 0.0)
            self.step_ms(50)
        self.assertEqual(self.L.h_status_u32(5), 1, "ordinary J-Link STOP must not clear L3")

        # Now rising edge clear_fault 0 -> 1 with STOP clears L3 cleanly!
        self.hb += 1
        self.L.h_cmd(MAGIC, self.hb, 0, 0, 0, 1, 0.0, 0.0)
        self.step_ms(10)
        self.assertEqual(self.L.h_status_u32(5), 0, "rising-edge explicit clear_fault+STOP must clear L3")

    def test_r2_p1_source_change_aborts_backoff_and_discards_saved_step(self):
        plant = IndexerPlant(reverse=False)
        self.L.h_usb_cmd(self.now, 1, 2, 0, 1, 0, 0, 0.0, 1500.0)
        self.spin_up_rollers(1500.0, 75)
        plant.wall_deg = 200.0
        self.L.h_usb_cmd(self.now, 1, 2, 1, 1, 0, 0, 0.0, 1500.0)
        for k in range(400):
            if k % 50 == 0:
                self.L.h_usb_cmd(self.now, 1, 2, 1, 1, 0, 0, 0.0, 1500.0)
            self.L.h_measure(M_RL, -1500.0 * 6.0, 0.0, -400, 1)
            self.L.h_measure(M_RR, +1500.0 * 6.0, 0.0, +400, 1)
            self._run_plant_step(self.L, plant)
            if self.L.h_diag_u32(2) == 1:
                break
        self.assertEqual(self.L.h_diag_u32(2), 1, "USB STEP entered backoff")

        # J-Link takes over mid-backoff -> must immediately abort backoff and discard saved USB target!
        self.jlink_cmd(mode=0, rollers=0, beats=2)
        self.assertEqual(self.L.h_diag_u32(2), 0, "source change must abort active backoff")
        self.assertFalse(self.L.h_enabled(M_IDX))

    def test_r2_p1_tick_skew_49day_wrap_expiry_and_reserved_mode_rejection(self):
        # 1. Tick skew: rx_ms = now + 2 ms must NOT falsely expire!
        self.L.h_usb_cmd((self.now + 2) & 0xFFFFFFFF, 1, 0, 0, 1, 0, 0, 0.0, 1500.0)
        self.step_ms(1, run_task=False)
        self.assertTrue(self.L.h_enabled(M_RL), "small negative tick skew must not falsely expire")

        # 2. Expire command (> 300 ms), then simulate 32-bit full wrap back to age 50 ms -> MUST stay expired!
        cmd_t = self.now
        self.L.h_usb_cmd(cmd_t, 1, 0, 0, 1, 0, 0, 0.0, 1500.0)
        self.step_ms(5, run_task=False)
        self.assertTrue(self.L.h_enabled(M_RL))
        self.step_ms(305, run_task=False)
        self.assertFalse(self.L.h_enabled(M_RL))
        # Wrap now back to cmd_t + 50 (simulating 49.7-day wrap without new seq)
        self.now = (cmd_t + 50) & 0xFFFFFFFF
        self.step_ms(5, run_task=False)
        self.assertFalse(self.L.h_enabled(M_RL), "expired USB lease must never reactivate after 32-bit wrap")

        # 3. Reserved mode=3 while enabled MUST be rejected without renewing authority!
        self.L.h_usb_cmd(self.now, 1, 3, 0, 1, 1, 0, 0.0, 1500.0)
        self.step_ms(5, run_task=False)
        self.assertFalse(self.L.h_enabled(M_RL), "reserved mode=3 must not renew authority")

    def test_r2_p2_speed_sign_flip_blanking_and_stale_rx_output_cutoff(self):
        plant = IndexerPlant(reverse=False)
        self.jlink_cmd(mode=1, rollers=0, irpm=25.0, beats=2)
        for k in range(150):
            if k % 50 == 0:
                self.hb += 1
                self.L.h_cmd(MAGIC, self.hb, 1, 0, 0, 0, 25.0, 0.0)
            self._run_plant_step(self.L, plant)
        # Abruptly reverse from +25 rpm to -25 rpm -> sign-flip blanking prevents false L3 latch!
        for k in range(150):
            if k % 50 == 0:
                self.hb += 1
                self.L.h_cmd(MAGIC, self.hb, 1, 0, 0, 0, -25.0, 0.0)
            self._run_plant_step(self.L, plant)
        self.assertEqual(self.L.h_status_u32(5), 0, "abrupt forward->reverse flip must not false-latch L3")

        # Freeze rx_seq for 60 ms (> SENTRY_FEED_RX_STALE_MS=50) -> motor stops safely with INHIBIT_OFFLINE!
        self.step_ms(60, refresh_rx=False)
        self.assertFalse(self.L.h_enabled(M_IDX), "stale CAN RX > 50 ms must cut indexer torque")
        self.assertTrue(self.L.h_diag_u32(5) & 0x01, "INHIBIT_OFFLINE must be asserted on stale CAN RX")
        self.assertEqual(self.L.h_diag_u32(9), 0, "stale CAN RX must not count as jam")


if __name__ == "__main__":
    unittest.main(verbosity=2)
