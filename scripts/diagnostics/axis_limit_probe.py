#!/usr/bin/env python3
"""Find a gimbal axis motor and record its travel while an operator moves it by hand.

Reads the board's FDCAN RX FIFO memory over J-Link while the firmware runs.
Nothing here enables or drives a motor.

  detect   List feedback IDs that are not in the known sentry swerve map, and
           ask DaMiao IDs 1-12 for ESC_ID (register read, ID 0x7FF).
  watch    Follow one motor live and keep the min/max position. Ctrl-C prints
           the span and candidate limit values.
             --dji 0x20B          DJI feedback ID (GM6020 ID n = 0x204+n)
             --dm 8 [--mst 0]     DaMiao: send it a DISABLE frame (FF..FD on its
                                  MIT ID) every 20 ms. A DaMiao answers every
                                  enable/disable frame with one feedback frame,
                                  so the position can be read while it stays
                                  disabled.

Usage:
  python scripts/diagnostics/axis_limit_probe.py detect
  python scripts/diagnostics/axis_limit_probe.py watch --bus 2 --dji 0x20B
  python scripts/diagnostics/axis_limit_probe.py watch --bus 3 --dm 8
"""

import argparse
import math
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from feed_board_test import open_jlink  # noqa: E402

MSG_RAM = 0x4000AC00
FDCAN = {1: 0x4000A000, 2: 0x4000A400, 3: 0x4000D400}
TX_BUFFER = 3  # dedicated TX buffer; the firmware only uses the TX FIFO
# Feedback IDs of the swerve chassis, head yaw, feed and lower-yaw DaMiao (MST 0).
KNOWN = {
    1: {0x201, 0x204, 0x205, 0x208},
    2: {0x202, 0x203, 0x206, 0x207},
    3: {0x000, 0x201, 0x203, 0x206, 0x208},
}
DM_P_MAX = 12.5
DM_V_MAX = 45.0
ECD_RANGE = 8192


class Bus:
    def __init__(self, jl, number):
        self.jl = jl
        self.base = FDCAN[number]
        cfg = self._r(self.base + 0xA0)
        self.ring = MSG_RAM + (cfg & 0xFFFC)
        self.size = (cfg >> 16) & 0x7F
        self.last = [None] * self.size
        self.new_frames()  # whatever is already in the FIFO is old; skip it

    def _r(self, addr):
        return self.jl.memory_read32(addr, 1)[0]

    def new_frames(self):
        """Elements that changed since the last call: (can_id, data bytes)."""
        words = self.jl.memory_read32(self.ring, self.size * 4)
        out = []
        for slot in range(self.size):
            elem = tuple(words[slot * 4:slot * 4 + 4])
            if elem == self.last[slot]:
                continue
            self.last[slot] = elem
            if elem[0] & 0x60000000:  # extended ID or remote frame
                continue
            data = elem[2].to_bytes(4, "little") + elem[3].to_bytes(4, "little")
            out.append(((elem[0] >> 18) & 0x7FF, data))
        return out

    def send(self, can_id, data):
        elem = MSG_RAM + (self._r(self.base + 0xC0) & 0xFFFC) + TX_BUFFER * 16
        if (self._r(self.base + 0xCC) >> TX_BUFFER) & 1:  # still pending: cancel
            self.jl.memory_write32(self.base + 0xD4, [1 << TX_BUFFER])
        self.jl.memory_write32(elem, [can_id << 18, 8 << 16,
                                      int.from_bytes(data[:4], "little"),
                                      int.from_bytes(data[4:], "little")])
        self.jl.memory_write32(self.base + 0xD0, [1 << TX_BUFFER])

    def errors(self):
        ecr = self._r(self.base + 0x40)
        return ecr & 0xFF, (ecr >> 8) & 0x7F


def dm_esc_id_reply(bus, motor_id, window_s=0.05, tries=8):
    query = bytes([motor_id & 0xFF, motor_id >> 8, 0x33, 0x08, 0, 0, 0, 0])
    for _ in range(tries):
        bus.new_frames()
        bus.send(0x7FF, query)
        deadline = time.monotonic() + window_s
        while time.monotonic() < deadline:
            for can_id, data in bus.new_frames():
                if can_id != 0x7FF and data[:4] == query[:4]:
                    return can_id, int.from_bytes(data[4:8], "little")
    return None


def detect(jl, seconds):
    buses = {n: Bus(jl, n) for n in FDCAN}
    counts = defaultdict(Counter)
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        for n, bus in buses.items():
            for can_id, _ in bus.new_frames():
                counts[n][can_id] += 1
    print(f"== passive {seconds:.0f} s ==")
    for n in FDCAN:
        seen = sorted(c for c, k in counts[n].items() if k >= 5)
        new = [c for c in seen if c not in KNOWN[n] and c not in (0x1FF, 0x200, 0x2FF, 0x7FF)]
        print(f"CAN{n}: " + " ".join(f"0x{c:03X}" for c in seen) +
              ("   NEW: " + " ".join(f"0x{c:03X}" for c in new) if new else "   (nothing new)"))
    print("== DaMiao ESC_ID read, IDs 1-12 ==")
    for n, bus in buses.items():
        found = {}
        for motor_id in range(1, 13):
            reply = dm_esc_id_reply(bus, motor_id)
            if reply:
                found[motor_id] = f"reply on 0x{reply[0]:03X} (MST), ESC_ID={reply[1]}"
        print(f"CAN{n}: {found or 'none'}")
    for n, bus in buses.items():
        tec, rec = bus.errors()
        print(f"CAN{n} TEC={tec} REC={rec}")


def watch(jl, bus_no, dji_id, dm_id, mst_id, seconds):
    bus = Bus(jl, bus_no)
    unwrapped = None
    prev = None
    lo = hi = None
    lo_raw = hi_raw = None
    samples = 0
    pending = None
    last_print = 0.0
    last_poll = 0.0
    start = time.monotonic()
    unit = "ecd" if dji_id is not None else "rad"
    period = ECD_RANGE if dji_id is not None else 2 * DM_P_MAX
    disable = bytes([0xFF] * 7 + [0xFD])
    print("Move the axis slowly by hand to one hard stop, hold, then to the other. Ctrl-C ends.")
    try:
        while seconds <= 0 or time.monotonic() - start < seconds:
            now = time.monotonic()
            if dm_id is not None and now - last_poll >= 0.02:
                bus.send(dm_id, disable)
                last_poll = now
            for can_id, data in bus.new_frames():
                if dji_id is not None and can_id == dji_id:
                    raw = (data[0] << 8) | data[1]
                elif dm_id is not None and can_id == mst_id and (data[0] & 0x0F) == (dm_id & 0x0F) \
                        and data[2:4] != b"\x33\x08":
                    raw = ((data[1] << 8) | data[2]) / 65535 * 2 * DM_P_MAX - DM_P_MAX
                else:
                    continue
                # A torn FIFO read can mix two frames. Accept a value only when the
                # next sample agrees with it (within 2 % of the full range).
                if pending is None or abs(raw - pending) > period * 0.02:
                    pending = raw
                    continue
                pending = raw
                if prev is None:
                    unwrapped = raw
                else:
                    step = raw - prev
                    if step > period / 2:
                        step -= period
                    elif step < -period / 2:
                        step += period
                    unwrapped += step
                prev = raw
                samples += 1
                if lo is None or unwrapped < lo:
                    lo, lo_raw = unwrapped, raw
                if hi is None or unwrapped > hi:
                    hi, hi_raw = unwrapped, raw
            if now - last_print >= 0.25 and prev is not None:
                last_print = now
                deg = (unwrapped - lo) * (360.0 / ECD_RANGE if unit == "ecd" else 180.0 / math.pi)
                span = (hi - lo) * (360.0 / ECD_RANGE if unit == "ecd" else 180.0 / math.pi)
                print(f"\r{unit}={prev:9.3f}  from-min={deg:7.2f} deg  span={span:7.2f} deg  "
                      f"samples={samples}   ", end="", flush=True)
    except KeyboardInterrupt:
        pass
    print()
    if prev is None:
        print("No feedback from this motor. Check the bus, ID, power and (DaMiao) MST ID.")
        return
    scale = 360.0 / ECD_RANGE if unit == "ecd" else 180.0 / math.pi
    print(f"min {unit} = {lo_raw:.3f}   max {unit} = {hi_raw:.3f}   span = {(hi - lo) * scale:.2f} deg")
    if unit == "ecd" and lo_raw > hi_raw:
        print("The travel crosses the encoder wrap (8191 -> 0); limit logic must handle the wrap.")
    print("These are the hand-pushed hard stops. Set software limits a margin inside them.")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--serial", type=int, default=None)
    sub = parser.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("detect")
    p.add_argument("--seconds", type=float, default=5.0)
    p = sub.add_parser("watch")
    p.add_argument("--bus", type=int, choices=(1, 2, 3), required=True)
    p.add_argument("--dji", type=lambda s: int(s, 0))
    p.add_argument("--dm", type=int)
    p.add_argument("--mst", type=lambda s: int(s, 0), default=0)
    p.add_argument("--seconds", type=float, default=0.0, help="0 = until Ctrl-C")
    args = parser.parse_args()
    if args.cmd == "watch" and (args.dji is None) == (args.dm is None):
        parser.error("watch needs exactly one of --dji or --dm")
    jl = open_jlink(args.serial, 4000)
    try:
        if args.cmd == "detect":
            detect(jl, args.seconds)
        else:
            watch(jl, args.bus, args.dji, args.dm, args.mst, args.seconds)
    finally:
        jl.close()


if __name__ == "__main__":
    main()
