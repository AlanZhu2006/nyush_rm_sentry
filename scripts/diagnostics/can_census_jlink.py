#!/usr/bin/env python3
"""Read-only census of all three FDCAN buses through J-Link, firmware untouched.

The firmware's FIFO0 filter accepts every standard ID, so the RX FIFO0 element
memory of each FDCAN instance holds the last frames seen on that bus. This
samples that hardware message RAM (device memory, not behind the D-cache) while
the MCU runs, and counts how often each ID shows up as a new element.

Counts are relative (sampling misses frames); the point is WHICH IDs live on
WHICH bus, e.g. where the feed motors (C610/C620 feedback 0x201-0x208) are.
"""
from __future__ import annotations

import argparse
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from feed_board_test import open_jlink  # noqa: E402

MSG_RAM = 0x4000AC00
FDCAN_BASE = {1: 0x4000A000, 2: 0x4000A400, 3: 0x4000D400}
RXF0C, RXESC = 0xA0, 0xBC


def describe(can_id: int) -> str:
    if 0x201 <= can_id <= 0x204:
        return f"C610/C620 ID{can_id - 0x200}"
    if 0x205 <= can_id <= 0x208:
        return f"C610/C620 ID{can_id - 0x200} or GM6020 ID{can_id - 0x204}"
    if 0x209 <= can_id <= 0x20B:
        return f"GM6020 ID{can_id - 0x204}"
    return {0x200: "DJI command ID1-4", 0x1FF: "DJI command ID5-8 / GM6020 1-4",
            0x2FF: "GM6020 command 5-7", 0x7FF: "DaMiao register frame",
            0x000: "DaMiao feedback (MST_ID 0)"}.get(can_id, "")


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--seconds", type=float, default=3.0)
    p.add_argument("--serial", type=int)
    args = p.parse_args()

    jl = open_jlink(args.serial, 4000)
    try:
        rings = {}
        for bus, base in FDCAN_BASE.items():
            cfg = jl.memory_read32(base + RXF0C, 1)[0]
            size = (cfg >> 16) & 0x7F
            esc = jl.memory_read32(base + RXESC, 1)[0] & 0x7
            if size == 0 or esc != 0:
                print(f"CAN{bus}: unexpected FIFO0 layout (size={size}, F0DS={esc}); skipped")
                continue
            rings[bus] = (MSG_RAM + (cfg & 0xFFFC), size)
        seen = defaultdict(Counter)
        last = {}
        t_end = time.monotonic() + args.seconds
        polls = 0
        while time.monotonic() < t_end:
            polls += 1
            for bus, (addr, size) in rings.items():
                words = jl.memory_read32(addr, size * 4)
                for slot in range(size):
                    w = tuple(words[slot * 4:slot * 4 + 4])
                    key = (bus, slot)
                    if key in last and last[key] != w and not (w[0] & 0x60000000):
                        seen[bus][(w[0] >> 18) & 0x7FF] += 1
                    last[key] = w
        print(f"{polls} polls over {args.seconds:.1f}s (relative counts)")
        for bus in sorted(FDCAN_BASE):
            print(f"\nCAN{bus}:")
            if not seen[bus]:
                print("  (no new frames)")
            for can_id, n in sorted(seen[bus].items()):
                print(f"  0x{can_id:03X} {n:6d}  {describe(can_id)}")
    finally:
        jl.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
