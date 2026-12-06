#!/usr/bin/env python3
"""Host test of application/sentry/sentry_pitch_dm.c against a simulated DaMiao.

Compiles the real source with stub headers and drives it through ctypes. The
simulated motor integrates its speed command while enabled. Covers arming,
position-frame validation, soft limits in both directions, the outward-speed
guard, rate clamping, feedback loss, holding without commands and the CAN ID
refusal.

  python scripts/diagnostics/check_pitch_control.py
"""

import ctypes
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "application/sentry/sentry_pitch_dm.c"

UPPER, LOWER, MARGIN = -0.939, -0.221, 0.05
SOFT_UP, SOFT_LOW = UPPER + MARGIN, LOWER - MARGIN

STUBS = {
    "fdcan.h": "#pragma once\ntypedef struct { int index; } FDCAN_HandleTypeDef;\n"
               "extern FDCAN_HandleTypeDef hfdcan3;\n",
    "stm32h7xx.h": "#pragma once\n#include <stdint.h>\n"
                   "static inline void SCB_CleanDCache_by_Addr(uint32_t *a, int32_t n) { (void)a; (void)n; }\n",
    "bsp_log.h": "#pragma once\n#define LOGINFO(...) ((void)0)\n#define LOGERROR(...) ((void)0)\n",
    "robot_def.h": f"""#pragma once
#define SENTRY_PITCH_DM_ENABLED 1
#define SENTRY_PITCH_DM_CAN_BUS hfdcan3
#define SENTRY_PITCH_DM_MOTOR_ID 7u
#define SENTRY_PITCH_DM_MASTER_ID 0u
#define SENTRY_PITCH_DM_UPPER_STOP_RAD ({UPPER}f)
#define SENTRY_PITCH_DM_LOWER_STOP_RAD ({LOWER}f)
#define SENTRY_PITCH_DM_UP_SIGN (-1.0f)
#define SENTRY_PITCH_DM_LIMIT_MARGIN_RAD {MARGIN}f
#define SENTRY_PITCH_DM_VALID_TOLERANCE_RAD 0.10f
#define SENTRY_PITCH_DM_MAX_RATE_RAD_S 0.6f
#define SENTRY_PITCH_DM_POSITION_KP 8.0f
#define SENTRY_PITCH_DM_MAX_SPEED_RAD_S 1.0f
#define SENTRY_PITCH_DM_HOLD_WITHOUT_COMMAND 1
""",
    "dmmotor.h": """#pragma once
#include <stdint.h>
#include "fdcan.h"
#define DM_SPEED_CONTROL_CAN_OFFSET 0x200u
typedef enum { MOTOR_STOP = 0, MOTOR_ENALBED = 1 } Motor_Working_Type_e;
typedef enum { DM_MOTOR_CONTROL_MIT = 1, DM_MOTOR_CONTROL_SPEED = 3 } DMMotor_Control_Mode_e;
typedef enum { MOTOR_FEED = 0 } Feedback_Source_e;
typedef enum { OPEN_LOOP = 0 } Closeloop_Type_e;
typedef enum { MOTOR_DIRECTION_NORMAL = 0 } Motor_Reverse_Flag_e;
typedef enum { FEEDBACK_DIRECTION_NORMAL = 0 } Feedback_Reverse_Flag_e;
typedef enum { MOTOR_TYPE_NONE = 0 } Motor_Type_e;
typedef struct { float position; float velocity; uint8_t state; } DM_Motor_Measure_s;
typedef struct { DM_Motor_Measure_s measure; float pid_ref; Motor_Working_Type_e stop_flag;
                 DMMotor_Control_Mode_e control_mode; uint32_t rx_count; } DMMotorInstance;
typedef struct { FDCAN_HandleTypeDef *can_handle; uint32_t tx_id; uint32_t rx_id; } CAN_Init_Config_s;
typedef struct { int angle_feedback_source, speed_feedback_source, outer_loop_type, close_loop_type,
                 motor_reverse_flag, feedback_reverse_flag; } Motor_Control_Setting_s;
typedef struct { CAN_Init_Config_s can_init_config; Motor_Control_Setting_s controller_setting_init_config;
                 int motor_type; uint8_t dm_auto_zero_on_boot; } Motor_Init_Config_s;
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config);
void DMMotorSetRef(DMMotorInstance *motor, float ref);
void DMMotorEnable(DMMotorInstance *motor);
void DMMotorStop(DMMotorInstance *motor);
void DMMotorSetControlMode(DMMotorInstance *motor, DMMotor_Control_Mode_e mode);
uint8_t DMMotorIsOnline(const DMMotorInstance *motor);
uint8_t DMMotorIsEnabled(const DMMotorInstance *motor);
""",
}

SIM = r"""
#include "dmmotor.h"
FDCAN_HandleTypeDef hfdcan3;
DMMotorInstance sim_motor;
int sim_feedback = 1;          /* motor answers while enabled */
int sim_init_calls = 0;
int sim_enable_calls = 0;
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *c) { (void)c; ++sim_init_calls;
    sim_motor.stop_flag = MOTOR_ENALBED; return &sim_motor; }
void DMMotorSetRef(DMMotorInstance *m, float r) { m->pid_ref = r; }
void DMMotorEnable(DMMotorInstance *m) { ++sim_enable_calls; m->stop_flag = MOTOR_ENALBED; }
void DMMotorStop(DMMotorInstance *m) { m->stop_flag = MOTOR_STOP; m->pid_ref = 0; m->measure.state = 0; }
void DMMotorSetControlMode(DMMotorInstance *m, DMMotor_Control_Mode_e mode) { m->control_mode = mode; }
uint8_t DMMotorIsOnline(const DMMotorInstance *m) { (void)m; return sim_feedback; }
uint8_t DMMotorIsEnabled(const DMMotorInstance *m) { return sim_feedback && m->measure.state == 1; }
/* One 5 ms step of the plant: an enabled motor follows its speed command. */
void sim_step(float dt) {
    if (sim_motor.stop_flag == MOTOR_ENALBED && sim_feedback) {
        sim_motor.measure.state = 1;
        sim_motor.measure.position += sim_motor.pid_ref * dt;
        sim_motor.rx_count += 5;
    }
}
"""


class Pitch:
    def __init__(self, lib):
        self.lib = lib
        self.now = 0
        self.motor = ctypes.c_void_p.in_dll(lib, "sim_motor")

    def pos(self):
        return ctypes.c_float.from_address(ctypes.addressof(ctypes.c_int.in_dll(self.lib, "sim_motor"))).value

    def set_pos(self, value):
        ctypes.c_float.from_address(ctypes.addressof(ctypes.c_int.in_dll(self.lib, "sim_motor"))).value = value

    def ref(self):
        return ctypes.c_float.from_address(ctypes.addressof(ctypes.c_int.in_dll(self.lib, "sim_motor")) + 12).value

    def stopped(self):
        return ctypes.c_int.from_address(ctypes.addressof(ctypes.c_int.in_dll(self.lib, "sim_motor")) + 16).value == 0

    def status(self):
        base = ctypes.addressof(ctypes.c_int.in_dll(self.lib, "sentry_pitch_status"))
        state, fault, up, low = (ctypes.c_uint8.from_address(base + 4 + i).value for i in range(4))
        target = ctypes.c_float.from_address(base + 12).value
        speed = ctypes.c_float.from_address(base + 20).value
        return dict(state=state, fault=fault, up=up, low=low, target=target, speed=speed)

    def run(self, seconds, enabled, rate_mrad_s, feedback=True, watch=None):
        ctypes.c_int.in_dll(self.lib, "sim_feedback").value = 1 if feedback else 0
        for _ in range(int(round(seconds / 0.005))):
            self.now += 5
            self.lib.SentryPitchUpdate(ctypes.c_uint32(self.now), ctypes.c_float(0.005),
                                       ctypes.c_uint8(1 if enabled else 0), ctypes.c_int16(rate_mrad_s))
            self.lib.sim_step(ctypes.c_float(0.005))
            if watch:
                watch(self)


def build(tmp):
    inc = Path(tmp) / "inc"
    inc.mkdir()
    for name, text in STUBS.items():
        (inc / name).write_text(text)
    (Path(tmp) / "sim.c").write_text(SIM)
    lib = Path(tmp) / "libpitch.so"
    subprocess.run(["cc", "-shared", "-fPIC", "-O0", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
                    f"-I{inc}", str(SOURCE), str(Path(tmp) / "sim.c"), "-lm", "-o", str(lib)], check=True)
    return lib


def fresh(lib_path, rx_id_taken=False):
    lib = ctypes.CDLL(str(lib_path), mode=ctypes.RTLD_LOCAL)
    callback_type = ctypes.CFUNCTYPE(ctypes.c_uint8, ctypes.c_void_p, ctypes.c_uint32)
    cb = callback_type(lambda bus, rx_id: 1 if rx_id_taken and rx_id == 0x207 else 0)
    lib._cb = cb
    lib.SentryPitchInit(cb)
    return Pitch(lib)


def main():
    failures = []

    def check(name, ok, detail=""):
        print(f"{'OK  ' if ok else 'FAIL'} {name}{(': ' + detail) if detail and not ok else ''}")
        if not ok:
            failures.append(name)

    with tempfile.TemporaryDirectory() as tmp:
        lib_path = build(tmp)

        def new(rx_id_taken=False):
            # A fresh copy per test: the module keeps static state.
            copy = Path(tmp) / f"libpitch_{len(list(Path(tmp).glob('libpitch_*')))}.so"
            copy.write_bytes(lib_path.read_bytes())
            return fresh(copy, rx_id_taken)

        p = new()
        check("init leaves the motor disabled", p.stopped() and p.status()["state"] == 1)
        p.set_pos(-0.5)
        p.run(0.5, enabled=False, rate_mrad_s=0)
        check("no command: stays disabled", p.stopped() and p.status()["state"] == 1)
        p.run(0.1, enabled=True, rate_mrad_s=0)
        s = p.status()
        check("first command arms and activates at the current position",
              s["state"] == 3 and abs(s["target"] - (-0.5)) < 1e-4, str(s))

        lo = [1.0]
        p.run(6.0, enabled=True, rate_mrad_s=600, watch=lambda q: lo.__setitem__(0, min(lo[0], q.pos())))
        s = p.status()
        check("holding UP stops at the upper soft limit", abs(p.pos() - SOFT_UP) < 0.01 and s["up"] == 1,
              f"pos={p.pos():.4f} soft_up={SOFT_UP}")
        check("UP never passes the upper soft limit", lo[0] >= SOFT_UP - 0.005, f"min={lo[0]:.4f}")

        hi = [-9.0]
        p.run(6.0, enabled=True, rate_mrad_s=-600, watch=lambda q: hi.__setitem__(0, max(hi[0], q.pos())))
        s = p.status()
        check("holding DOWN stops at the lower soft limit", abs(p.pos() - SOFT_LOW) < 0.01 and s["low"] == 1,
              f"pos={p.pos():.4f}")
        check("DOWN never passes the lower soft limit", hi[0] <= SOFT_LOW + 0.005, f"max={hi[0]:.4f}")

        p.run(0.3, enabled=True, rate_mrad_s=0)
        start = p.pos()
        p.run(0.1, enabled=True, rate_mrad_s=30000)
        check("rate is clamped to 0.6 rad/s", abs(p.status()["target"] - start) <= 0.6 * 0.1 + 1e-3,
              f"moved {abs(p.status()['target'] - start):.4f}")

        target = p.status()["target"]
        p.run(2.0, enabled=False, rate_mrad_s=600)
        check("without commands it holds the last target and stays enabled",
              not p.stopped() and abs(p.status()["target"] - target) < 1e-4)

        p.run(0.5, enabled=True, rate_mrad_s=0, feedback=False)
        s = p.status()
        check("feedback loss while active stops the motor (fault LOST)",
              p.stopped() and s["state"] == 4 and s["fault"] == 3, str(s))
        p.run(1.5, enabled=True, rate_mrad_s=0)
        check("a fault needs the command released and sent again", p.status()["state"] == 4)
        p.run(0.05, enabled=False, rate_mrad_s=0)
        p.run(0.1, enabled=True, rate_mrad_s=0)
        check("re-arm after release", p.status()["state"] == 3)

        p = new()
        p.set_pos(-0.939 - 2 * 3.14159)  # multi-turn frame shifted by one turn
        p.run(0.2, enabled=True, rate_mrad_s=600)
        s = p.status()
        check("position outside the hard stops refuses motion (fault OUT_OF_RANGE)",
              p.stopped() and s["state"] == 4 and s["fault"] == 2, str(s))

        p = new()
        p.set_pos(-0.93)  # beyond the soft upper limit, inside the hard stop
        speeds = []
        p.run(0.5, enabled=True, rate_mrad_s=600, watch=lambda q: speeds.append(q.ref()))
        check("past a soft limit it only moves back inward", min(speeds) >= 0.0 and p.pos() > -0.93,
              f"min speed={min(speeds):.3f}")

        p = new()
        p.set_pos(-0.5)
        p.run(0.7, enabled=True, rate_mrad_s=0, feedback=False)
        s = p.status()
        check("no feedback while arming: fault NO_FEEDBACK after 500 ms",
              p.stopped() and s["state"] == 4 and s["fault"] == 1, str(s))

        p = new(rx_id_taken=True)
        init_calls = ctypes.c_int.in_dll(p.lib, "sim_init_calls").value
        p.run(0.2, enabled=True, rate_mrad_s=600)
        s = p.status()
        check("speed-command CAN ID taken: never registers or moves",
              init_calls == 0 and s["state"] == 4 and s["fault"] == 4, str(s))

    print(f"\n{'ALL OK' if not failures else str(len(failures)) + ' FAILED'}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
