#!/usr/bin/env python3
"""Drive and observe DJI C610/C620 motors through a DaMiao USB-CAN adapter.

This bypasses the control board, so it can tell a motor/harness fault apart
from a board fault: if a motor answers here but not through the board, the
board side (port, transceiver, wiring) is at fault.

  listen   passive only; decode every DJI feedback frame on the bus
  drive    command ONE motor (ID 1-8) with a bounded current or speed

Command frames: IDs 1-4 share 0x200, IDs 5-8 share 0x1FF (C610/C620).
Feedback: 0x200 + ID -> angle(0-8191), rotor rpm, current, temperature.

Safety rules built into `drive`:
  * refuses unless the target's feedback is seen first (use --blind to skip)
  * refuses if another controller is already sending the same command frame
    (the board would fight the test and may drive other motors); --force skips
  * every other slot in the command frame is sent as 0
  * current is clamped (--max-current), and speed beyond --max-rpm cuts output
  * always ramps down and sends zero frames on exit, including Ctrl-C
"""
from __future__ import annotations

import argparse
import math
import signal
import statistics
import sys
import time
from collections import Counter, defaultdict
from dataclasses import dataclass, field

import serial
from serial.tools import list_ports

ADAPTER_VID_PID = (0x2E88, 0x4603)
ADAPTER_BAUD = 921600
SET_1MBPS = bytes.fromhex("55 05 00 AA 55")
REC_RX, REC_TX_OK, REC_TX_FAIL, REC_BAUD_OK, REC_BAUD_FAIL = 0x11, 0x12, 0x02, 0x13, 0x03
DJI_COMMAND_IDS = {0x200: "C610/C620 ID1-4", 0x1FF: "C610/C620 ID5-8 or GM6020 ID1-4",
                   0x2FF: "GM6020 ID5-7 (voltage)", 0x1FE: "GM6020 ID1-4 (current)",
                   0x2FE: "GM6020 ID5-7 (current)"}
MOTOR_LIMITS = {  # (full-scale command, default max test command)
    "m2006": (10000, 1500),   # C610: +-10000 -> +-10 A
    "m3508": (16384, 2500),   # C620: +-16384 -> +-20 A
}


def find_adapter(explicit: str | None) -> str:
    if explicit:
        return explicit
    ports = [p for p in list_ports.comports() if (p.vid, p.pid) == ADAPTER_VID_PID]
    if len(ports) != 1:
        sys.exit(f"expected exactly one DaMiao USB-CAN (2e88:4603), found {len(ports)}")
    return ports[0].device


@dataclass
class Feedback:
    count: int = 0
    first: float = 0.0
    last: float = 0.0
    ecd: int = 0
    rpm: int = 0
    current: int = 0
    temp: int = 0
    rpms: list = field(default_factory=list)
    travel: int = 0          # accumulated encoder counts (wrap-aware)

    def update(self, t: float, data: bytes) -> None:
        ecd = int.from_bytes(data[0:2], "big")
        if self.count:
            step = ecd - self.ecd
            if step > 4096:
                step -= 8192
            elif step < -4096:
                step += 8192
            self.travel += step
        else:
            self.first = t
        self.count += 1
        self.last = t
        self.ecd = ecd
        self.rpm = int.from_bytes(data[2:4], "big", signed=True)
        self.current = int.from_bytes(data[4:6], "big", signed=True)
        self.temp = data[6]
        self.rpms.append(self.rpm)


class Adapter:
    def __init__(self, device: str):
        self.link = serial.Serial(device, ADAPTER_BAUD, timeout=0, write_timeout=0.5, exclusive=True)
        self.buf = bytearray()
        self.frames = Counter()            # can_id -> count
        self.feedback: dict[int, Feedback] = defaultdict(Feedback)
        self.command_samples: dict[int, bytes] = {}
        self.tx_ok = 0
        self.tx_fail = 0
        self.baud_ok = 0
        self.baud_fail = 0

    def close(self) -> None:
        self.link.close()

    def set_1mbps(self) -> None:
        self.link.write(SET_1MBPS)
        self.link.flush()
        self.poll(0.3)

    def send(self, can_id: int, data: bytes) -> None:
        frame = bytearray(30)
        frame[0:10] = bytes.fromhex("55 aa 1e 01 01 00 00 00 0a 00")
        frame[13:17] = can_id.to_bytes(4, "little")
        frame[18] = len(data)
        frame[21:21 + len(data)] = data
        self.link.write(frame)

    def poll(self, seconds: float = 0.0) -> None:
        deadline = time.monotonic() + seconds
        while True:
            chunk = self.link.read(max(1, self.link.in_waiting))
            if chunk:
                self.buf.extend(chunk)
                self._parse()
            if time.monotonic() >= deadline:
                break
            if not chunk:
                time.sleep(0.0005)

    def _parse(self) -> None:
        buf = self.buf
        while len(buf) >= 16:
            if buf[0] != 0xAA or buf[15] != 0x55:
                del buf[0]
                continue
            rec = bytes(buf[:16])
            del buf[:16]
            kind = rec[1]
            if kind == REC_RX:
                can_id = int.from_bytes(rec[3:7], "little")
                dlc = rec[2] & 0x0F
                data = rec[7:7 + min(dlc, 8)]
                self.frames[can_id] += 1
                if 0x201 <= can_id <= 0x20B and len(data) == 8:
                    self.feedback[can_id].update(time.monotonic(), data)
                elif can_id in DJI_COMMAND_IDS:
                    self.command_samples[can_id] = data
            elif kind == REC_TX_OK:
                self.tx_ok += 1
            elif kind == REC_TX_FAIL:
                self.tx_fail += 1
            elif kind == REC_BAUD_OK:
                self.baud_ok += 1
            elif kind == REC_BAUD_FAIL:
                self.baud_fail += 1


def describe_feedback_id(can_id: int) -> str:
    n = can_id - 0x200
    names = [f"C610/C620 ID{n}"] if n <= 8 else []
    if n >= 5:
        names.append(f"GM6020 ID{n - 4}")
    return " / ".join(names)


def print_census(ad: Adapter, seconds: float) -> None:
    print(f"\n== bus census over {seconds:.1f}s ==")
    if not ad.frames:
        print("  no CAN frames at all. Either nothing powered is on this cable, the adapter is")
        print("  not at 1 Mbps, or CAN_H/CAN_L are swapped/open between adapter and bus.")
        return
    for can_id, n in sorted(ad.frames.items()):
        rate = n / seconds
        line = f"  0x{can_id:03X}  {n:6d} frames  {rate:7.1f} Hz"
        fb = ad.feedback.get(can_id)
        if fb:
            line += (f"  {describe_feedback_id(can_id):28s} ecd={fb.ecd:4d} rpm={fb.rpm:6d}"
                     f" cur={fb.current:6d} temp={fb.temp}C")
            if rate > 1300:
                line += "  !! ~2x the 1 kHz feedback rate: two ESCs probably share this ID"
        elif can_id in DJI_COMMAND_IDS:
            line += f"  COMMAND frame ({DJI_COMMAND_IDS[can_id]}) -> another controller is active"
            line += f"  last={ad.command_samples[can_id].hex(' ')}"
        print(line)


def cmd_listen(args) -> int:
    ad = Adapter(find_adapter(args.port))
    try:
        ad.set_1mbps()
        ad.frames.clear(); ad.feedback.clear()
        ad.poll(args.seconds)
        print(f"adapter: baud_ack={ad.baud_ok} baud_reject={ad.baud_fail}")
        print_census(ad, args.seconds)
    finally:
        ad.close()
    return 0


def build_command(motor_id: int, value: int) -> tuple[int, bytes]:
    can_id = 0x200 if motor_id <= 4 else 0x1FF
    slot = (motor_id - 1) % 4
    data = bytearray(8)
    data[2 * slot:2 * slot + 2] = int(value).to_bytes(2, "big", signed=True)
    return can_id, bytes(data)


def cmd_drive(args) -> int:
    full_scale, default_max = MOTOR_LIMITS[args.type]
    max_cmd = min(abs(args.max_current if args.max_current is not None else default_max), full_scale)
    if args.current is None and args.rpm is None:
        sys.exit("give --current (open loop) or --rpm (closed loop)")
    if args.current is not None and abs(args.current) > max_cmd:
        sys.exit(f"--current {args.current} exceeds --max-current {max_cmd}")
    fb_id = 0x200 + args.id
    cmd_id, _ = build_command(args.id, 0)

    ad = Adapter(find_adapter(args.port))
    stop = {"flag": False}
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__("flag", True))
    try:
        ad.set_1mbps()
        ad.frames.clear(); ad.feedback.clear()
        ad.poll(0.6)
        print_census(ad, 0.6)
        if cmd_id in ad.command_samples and not args.force:
            print(f"\nREFUSED: another controller is already sending 0x{cmd_id:03X}. The test would fight it"
                  " and could move other motors. Disconnect/stop the board or pass --force.")
            return 2
        if fb_id not in ad.feedback and not args.blind:
            print(f"\nREFUSED: no feedback from ID{args.id} (0x{fb_id:03X}). Check power/ID or pass --blind.")
            return 2
        others = [i for i in range(1, 9) if i != args.id and build_command(i, 0)[0] == cmd_id
                  and (0x200 + i) in ad.feedback]
        if others:
            print(f"note: IDs {others} share frame 0x{cmd_id:03X}; they will receive 0 during the test.")

        before = ad.feedback.get(fb_id)
        start_travel = before.travel if before else 0
        ad.feedback[fb_id].rpms.clear()
        tx_ok0, tx_fail0 = ad.tx_ok, ad.tx_fail
        period = 1.0 / args.rate
        t0 = time.monotonic()
        integ = 0.0
        hold_rpms: list[int] = []
        cut_events = 0
        mode = "open-loop current" if args.current is not None else f"speed loop to {args.rpm} rpm"
        print(f"\ndriving ID{args.id} ({args.type}) via 0x{cmd_id:03X}: {mode}, {args.seconds:.1f}s,"
              f" clamp {max_cmd}, rpm cutoff {args.max_rpm}")
        next_t = t0
        while not stop["flag"]:
            now = time.monotonic()
            el = now - t0
            if el >= args.seconds:
                break
            ramp = min(1.0, el / args.ramp) if args.ramp > 0 else 1.0
            fb = ad.feedback.get(fb_id)
            rpm = fb.rpm if fb and fb.count else 0
            if args.current is not None:
                out = args.current * ramp
            else:
                err = args.rpm * ramp - rpm
                integ = max(-max_cmd, min(max_cmd, integ + args.ki * err * period))
                out = args.kp * err + integ
            if abs(rpm) > args.max_rpm:
                out = 0.0
                integ = 0.0
                cut_events += 1
            out = int(max(-max_cmd, min(max_cmd, out)))
            ad.send(*build_command(args.id, out))
            ad.poll(0)
            if el >= args.ramp and fb and fb.count:
                hold_rpms.append(fb.rpm)
            next_t += period
            delay = next_t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.monotonic()
    finally:
        for _ in range(int(0.25 * args.rate)):   # explicit zero frames, ~0.25 s
            try:
                ad.send(*build_command(args.id, 0))
                ad.poll(0)
                time.sleep(1.0 / args.rate)
            except Exception:
                break
        ad.poll(0.3)
        ad.close()

    fb = ad.feedback.get(fb_id)
    sent_ok, sent_fail = ad.tx_ok - tx_ok0, ad.tx_fail - tx_fail0
    print(f"\nadapter TX: ok={sent_ok} failed(no ACK)={sent_fail}")
    if not fb or not fb.count:
        print(f"RESULT: no feedback from ID{args.id} during the test.")
        return 1
    travel = fb.travel - start_travel
    turns = travel / 8192.0
    print(f"feedback frames={fb.count}  rotor travel={travel} counts ({turns:+.2f} rotor turns)")
    if hold_rpms:
        print(f"hold rpm: mean={statistics.fmean(hold_rpms):+.0f} min={min(hold_rpms)} max={max(hold_rpms)}")
    if cut_events:
        print(f"rpm cutoff engaged {cut_events} times")
    moved = abs(turns) >= 0.5 or (hold_rpms and abs(statistics.fmean(hold_rpms)) >= 30)
    expected_sign = math.copysign(1, args.current if args.current is not None else args.rpm)
    if moved:
        direction = "as commanded" if math.copysign(1, travel or 1) == expected_sign else "OPPOSITE to command"
        print(f"RESULT: ID{args.id} MOVED ({direction}). Motor, ESC and this cable work.")
        return 0
    print(f"RESULT: ID{args.id} answered but did NOT move. Check jam/load, ESC calibration, or raise current.")
    return 1


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", help="serial device (default: auto-detect 2e88:4603)")
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("listen", help="passive bus census")
    s.add_argument("--seconds", type=float, default=2.0)
    s.set_defaults(func=cmd_listen)
    d = sub.add_parser("drive", help="command one motor")
    d.add_argument("--id", type=int, required=True, choices=range(1, 9))
    d.add_argument("--type", choices=sorted(MOTOR_LIMITS), required=True)
    g = d.add_mutually_exclusive_group()
    g.add_argument("--current", type=int, help="open-loop command (C610 mA / C620 1/819 A units)")
    g.add_argument("--rpm", type=float, help="closed-loop rotor rpm target")
    d.add_argument("--kp", type=float, default=1.5)
    d.add_argument("--ki", type=float, default=8.0)
    d.add_argument("--max-current", type=int)
    d.add_argument("--max-rpm", type=float, default=3000.0, help="cut output above this rotor rpm")
    d.add_argument("--seconds", type=float, default=2.0)
    d.add_argument("--ramp", type=float, default=0.3)
    d.add_argument("--rate", type=float, default=500.0)
    d.add_argument("--blind", action="store_true")
    d.add_argument("--force", action="store_true")
    d.set_defaults(func=cmd_drive)
    args = p.parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
