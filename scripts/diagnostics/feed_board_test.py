#!/usr/bin/env python3
"""Test the feed motors (indexer 拨盘 + rollers 供弹口) THROUGH the control board.

Talks to application/sentry/sentry_feed.c over J-Link while the MCU runs: it
writes `sentry_feed_cmd` (with a 20 Hz heartbeat) and reads
`sentry_feed_status`. Nothing is halted or reset. If this script stops for any
reason the firmware stops every feed motor within 300 ms.

Pair it with dji_usbcan.py (same motors, USB-CAN instead of the board):
  motor works on USB-CAN but not here  -> board side (port, transceiver, wiring)
  motor fails on both                  -> motor / ESC / power / ID

Firmware needs SENTRY_FEED_ENABLED 1 and the real bus/IDs in
application/robot_configs/robot_sentry_swerve.h, built and flashed.

  status                       read-only snapshot
  rollers --rpm 1500 [--seconds 3]
  indexer --rpm 20   [--seconds 3]       (output-shaft rpm)
  step    --count 3  [--interval 0.6]    (one piece per step)
"""
from __future__ import annotations

import argparse
import glob
import os
import signal
import statistics
import struct
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
DEFAULT_ELF = REPO / "build" / "nyush_rm_control_h723.elf"
MAGIC = 0x46454544  # "FEED"
DIAG_MAGIC = 0x46444947  # "FDIG"
CMD_FMT = "<IIBBBBff"            # SentryFeedCommand_s (20 bytes)
MOTOR_FMT = "<BBBBHHfffhBBI"     # SentryFeedMotorStatus_s (28 bytes)
STATUS_HEAD_FMT = "<IIIIIIf"     # SentryFeedStatus_s up to motor[] (28 bytes)
STATUS_SIZE = 112
DIAG_FMT = "<IIBBBBBBBBIIIIfffffffffff"  # SentryFeedDiag_s (76 bytes)
DIAG_SIZE = struct.calcsize(DIAG_FMT)
MODE_STOP, MODE_SPEED, MODE_STEP = 0, 1, 2
NAMES = ("indexer", "roller_L", "roller_R")
REG = {0: "disabled", 1: "ok", 2: "ID CONFLICT (not registered)", 3: "registration failed"}
UNJAM_STATES = {0: "normal", 1: "backoff", 2: "settle", 3: "HARD_JAM"}
SOURCES = {0: "none", 1: "jlink", 2: "usb"}


def symbol_addresses(elf: Path) -> dict[str, int]:
    out = subprocess.run(["arm-none-eabi-nm", str(elf)], capture_output=True, text=True, check=True).stdout
    found = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] in ("sentry_feed_cmd", "sentry_feed_status", "sentry_feed_diag"):
            found[parts[2]] = int(parts[0], 16)
    return found


def open_jlink(serial: int | None, speed: int):
    import pylink
    lib_dirs = sorted(glob.glob(os.path.expanduser("~/.local/opt/JLink_Linux_*")))
    lib = None
    for d in reversed(lib_dirs):
        so = os.path.join(d, "libjlinkarm.so")
        if os.path.exists(so):
            lib = pylink.library.Library(dllpath=so)
            break
    jl = pylink.JLink(lib=lib) if lib else pylink.JLink()
    jl.open(serial_no=serial)
    jl.set_tif(pylink.enums.JLinkInterfaces.SWD)
    jl.connect("STM32H723VG", speed=speed)
    return jl


class Board:
    def __init__(self, jl, cmd_addr: int, status_addr: int, diag_addr: int = 0):
        self.jl = jl
        self.cmd_addr = cmd_addr
        self.status_addr = status_addr
        self.diag_addr = diag_addr
        self.heartbeat = 0

    def read_diag(self) -> dict | None:
        if not self.diag_addr:
            return None
        header = bytes(self.jl.memory_read8(self.diag_addr, 8))
        magic, version = struct.unpack_from("<II", header, 0)
        if magic != DIAG_MAGIC or version != 1:
            return None
        raw = header + bytes(self.jl.memory_read8(self.diag_addr + 8, DIAG_SIZE - 8))
        vals = struct.unpack_from(DIAG_FMT, raw, 0)
        return dict(zip((
            "magic", "version", "unjam_state", "unjam_level", "unjam_attempts",
            "inhibit_flags", "rollers_ready", "command_source", "pmm_latched_off",
            "dob_actuate_enabled", "total_unjams", "roller_shots_detected",
            "high_water_shots", "ref_shots_seen", "indexer_logical_rpm",
            "indexer_logical_current", "indexer_logical_output", "dob_load",
            "dob_spike", "jam_energy", "rev_jam_energy", "est_heat",
            "heat_limit", "cooling_rate", "ref_bullet_speed",
        ), vals))

    def read_status(self) -> dict:
        raw = bytes(self.jl.memory_read8(self.status_addr, STATUS_SIZE))
        head = struct.unpack_from(STATUS_HEAD_FMT, raw, 0)
        st = dict(zip(("magic", "build_enabled", "command_active", "heartbeat_seen", "steps_done",
                       "indexer_stalled", "indexer_target_angle_deg"), head))
        motors = []
        for i in range(3):
            v = struct.unpack_from(MOTOR_FMT, raw, 28 + 28 * i)
            motors.append(dict(zip(("registration", "online", "can_bus", "motor_id", "feedback_id", "ecd",
                                    "rpm", "total_angle_deg", "output", "current", "temperature", "enabled",
                                    "feedback_frames"), v)))
        st["motor"] = motors
        return st

    def write_cmd(self, mode: int, step: int, rollers_on: bool, indexer_rpm: float, roller_rpm: float,
                  magic: int = MAGIC, clear_fault: bool = False) -> None:
        self.heartbeat = (self.heartbeat + 1) & 0xFFFFFFFF
        body = struct.pack(CMD_FMT, magic, 0, mode, step & 0xFF, 1 if rollers_on else 0,
                           1 if clear_fault else 0, float(indexer_rpm), float(roller_rpm))
        # Write everything except the heartbeat first, then the heartbeat, so the
        # firmware never acts on a half-written command with a fresh heartbeat.
        self.jl.memory_write8(self.cmd_addr + 8, list(body[8:]))
        self.jl.memory_write32(self.cmd_addr, [magic])
        self.jl.memory_write32(self.cmd_addr + 4, [self.heartbeat])

    def release(self) -> None:
        self.jl.memory_write8(self.cmd_addr + 8, [0] * 12)
        self.jl.memory_write32(self.cmd_addr, [0])


def print_status(st: dict) -> None:
    print(f"build_enabled={st['build_enabled']} command_active={st['command_active']}"
          f" heartbeats={st['heartbeat_seen']} steps_done={st['steps_done']}"
          f" indexer_stalled={st['indexer_stalled']}")
    for name, m in zip(NAMES, st["motor"]):
        print(f"  {name:9s} CAN{m['can_bus']} ID{m['motor_id']} (0x{m['feedback_id']:03X})"
              f" reg={REG.get(m['registration'], m['registration'])}"
              f" online={m['online']} en={m['enabled']} rpm={m['rpm']:+8.1f}"
              f" out={m['output']:+7.0f} cur={m['current']:+6d} T={m['temperature']}C"
              f" ecd={m['ecd']:4d} frames={m['feedback_frames']}")


def connect(args) -> Board:
    elf = Path(args.elf)
    if not elf.exists():
        sys.exit(f"ELF not found: {elf} (run `just build sentry_swerve`)")
    syms = symbol_addresses(elf)
    if "sentry_feed_status" not in syms:
        sys.exit("sentry_feed_status not in ELF: is this a sentry_swerve build with sentry_feed.c?")
    jl = open_jlink(args.serial, args.speed)
    board = Board(jl, syms.get("sentry_feed_cmd", 0), syms["sentry_feed_status"], syms.get("sentry_feed_diag", 0))
    st = board.read_status()
    if st["magic"] != MAGIC:
        jl.close()
        sys.exit(f"status magic 0x{st['magic']:08X} != 'FEED' at 0x{board.status_addr:08X}: the flashed "
                 "firmware does not match this ELF (or the board has not booted). Refusing to write.")
    return board


def cmd_status(args) -> int:
    board = connect(args)
    try:
        print_status(board.read_status())
        dg = board.read_diag()
        if dg and dg["magic"] == DIAG_MAGIC:
            print(f"  diag v{dg['version']} src={SOURCES.get(dg['command_source'], dg['command_source'])}"
                  f" unjam={UNJAM_STATES.get(dg['unjam_state'], dg['unjam_state'])}"
                  f"(L{dg['unjam_level']}, att={dg['unjam_attempts']}, tot={dg['total_unjams']})"
                  f" inhibit=0x{dg['inhibit_flags']:02X} ready={dg['rollers_ready']}"
                  f" dob={dg['dob_load']:+.0f} spike={dg['dob_spike']:+.0f}"
                  f" E_jam={dg['jam_energy']:.1f} heat={dg['est_heat']:.1f}/{dg['heat_limit']:.0f}"
                  f" roller_shots={dg['roller_shots_detected']} ref_shots={dg['ref_shots_seen']}")
    finally:
        board.jl.close()
    return 0


def run(args, mode: int, rollers_on: bool, indexer_rpm: float, roller_rpm: float, steps: int = 0,
        step_interval: float = 0.0) -> int:
    board = connect(args)
    st = board.read_status()
    if not st["build_enabled"] or board.cmd_addr == 0:
        board.jl.close()
        sys.exit("firmware was built with SENTRY_FEED_ENABLED 0; enable it, rebuild and flash first.")
    targets = [0] if mode != MODE_STOP else []
    if rollers_on:
        targets += [1, 2]
    for i in targets:
        m = st["motor"][i]
        if m["registration"] != 1:
            print(f"warning: {NAMES[i]} not registered ({REG.get(m['registration'])}); it cannot move")
        elif not m["online"]:
            print(f"warning: {NAMES[i]} registered but OFFLINE (no 0x{m['feedback_id']:03X} on CAN{m['can_bus']})")

    stop = {"flag": False}
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__("flag", True))
    samples = {i: [] for i in range(3)}
    start_angle = st["motor"][0]["total_angle_deg"]
    step_counter = 0
    saw_stall = False
    try:
        board.write_cmd(MODE_STOP, 0, False, 0.0, 0.0)  # arm the heartbeat with everything stopped
        time.sleep(0.06)
        t0 = time.monotonic()
        next_step = t0 + 0.3
        last_print = 0.0
        duration = args.seconds if steps == 0 else 0.3 + steps * step_interval + 0.5
        while not stop["flag"] and time.monotonic() - t0 < duration:
            now = time.monotonic()
            if steps and step_counter < steps and now >= next_step:
                step_counter += 1
                next_step += step_interval
            board.write_cmd(mode, step_counter, rollers_on, indexer_rpm, roller_rpm)
            st = board.read_status()
            if now - t0 > 0.5:
                for i in targets:
                    samples[i].append(st["motor"][i]["rpm"])
            if now - last_print >= 0.5:
                last_print = now
                print(f"t={now - t0:4.1f}s", end=" ")
                print_status(st)
            if st["indexer_stalled"]:
                saw_stall = True
                print("!! indexer stalled (L3 hard jam latched): run `clear` after clearing jam")
                break
            time.sleep(0.05)
    finally:
        try:
            board.release()
            time.sleep(0.4)
            st = board.read_status()
        finally:
            board.jl.close()

    print("\n== result ==")
    print_status(st)
    all_stopped = all(m["enabled"] == 0 for m in st["motor"])
    if not all_stopped:
        print("  !! FAIL: one or more feed motors remained enabled after release()")
    if saw_stall or st["indexer_stalled"]:
        print("  !! FAIL: indexer L3 hard-jam latch triggered during run")
    ok = all_stopped and not saw_stall and not st["indexer_stalled"]
    for i in targets:
        vals = samples[i]
        m = st["motor"][i]
        if mode == MODE_STEP and i == 0:
            moved = m["total_angle_deg"] - start_angle
            print(f"  indexer travel {moved:+.0f} rotor deg for {step_counter} steps"
                  f" (expected about {step_counter * args.piece_rotor_deg:+.0f})")
            ok &= moved > 0.5 * step_counter * args.piece_rotor_deg
            continue
        target = indexer_rpm * args.indexer_ratio if i == 0 else roller_rpm
        mean = statistics.fmean(vals) if vals else 0.0
        reached = abs(mean) >= 0.5 * abs(target) and (mean * target) > 0
        print(f"  {NAMES[i]}: target {target:+.0f} rotor rpm, mean {mean:+.0f} -> "
              f"{'TRACKING' if reached else 'NOT TRACKING'}")
        ok &= reached
    print("RESULT:", "board can drive these motors" if ok else "see NOT TRACKING lines above")
    return 0 if ok else 1


def cmd_clear(args) -> int:
    board = connect(args)
    st = board.read_status()
    if not st["build_enabled"] or board.cmd_addr == 0:
        board.jl.close()
        sys.exit("firmware was built with SENTRY_FEED_ENABLED 0; enable it, rebuild and flash first.")
    try:
        # Arm J-Link session with clear_fault=False first so the firmware sees a clean rising edge.
        for _ in range(2):
            board.write_cmd(MODE_STOP, 0, False, 0.0, 0.0, clear_fault=False)
            time.sleep(0.06)
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            board.write_cmd(MODE_STOP, 0, False, 0.0, 0.0, clear_fault=True)
            time.sleep(0.05)
            st = board.read_status()
            if not st["indexer_stalled"]:
                break
    finally:
        try:
            board.release()
            time.sleep(0.2)
            st = board.read_status()
        finally:
            board.jl.close()
    print_status(st)
    if st["indexer_stalled"]:
        print("FAIL: indexer_stalled still latched (check cooldown or jam)")
        return 1
    print("OK: indexer hard-jam latch cleared")
    return 0


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--elf", default=str(DEFAULT_ELF))
    p.add_argument("--serial", type=int, help="J-Link serial number")
    p.add_argument("--speed", type=int, default=4000)
    p.add_argument("--indexer-ratio", type=float, default=36.0)
    p.add_argument("--piece-rotor-deg", type=float, default=36.0 * 36.0)
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status").set_defaults(func=cmd_status)
    sub.add_parser("clear").set_defaults(func=cmd_clear)
    r = sub.add_parser("rollers")
    r.add_argument("--rpm", type=float, required=True, help="rotor rpm (firmware clamps to 4000)")
    r.add_argument("--seconds", type=float, default=3.0)
    r.set_defaults(func=lambda a: run(a, MODE_STOP, True, 0.0, a.rpm))
    i = sub.add_parser("indexer")
    i.add_argument("--rpm", type=float, required=True, help="output-shaft rpm (firmware clamps to 60)")
    i.add_argument("--seconds", type=float, default=3.0)
    i.set_defaults(func=lambda a: run(a, MODE_SPEED, False, a.rpm, 0.0))
    s = sub.add_parser("step")
    s.add_argument("--count", type=int, default=3)
    s.add_argument("--interval", type=float, default=0.6)
    s.set_defaults(func=lambda a: run(a, MODE_STEP, False, 0.0, 0.0, a.count, a.interval))
    args = p.parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
