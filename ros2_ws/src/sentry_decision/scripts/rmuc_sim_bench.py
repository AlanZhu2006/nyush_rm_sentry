#!/usr/bin/env python3
"""Offline closed-loop navigation bench. All loads and obstacles are synthetic."""

from dataclasses import dataclass
import json
import math
import sys
import time


DT = 0.02
WIDTH, HEIGHT = 28.0, 15.0
BODY_RADIUS = 0.39
PILLARS = ((10.5, 3.0, 0.6), (16.2, 5.9, 0.55), (21.0, 10.0, 0.7))


def clip(value, lower, upper):
    return min(upper, max(lower, value))


def limit_vector(x, y, magnitude):
    scale = min(1.0, magnitude / max(math.hypot(x, y), 1e-12))
    return x * scale, y * scale


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class Chassis:
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    yaw: float = 0.0
    wz: float = 0.0
    buffer_j: float = 60.0

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)

    def step(self, command, power_limit_w, blocked):
        vx, vy, wz = command
        ax, ay = limit_vector((vx - self.vx) / DT, (vy - self.vy) / DT, 2.4)
        alpha = clip((wz - self.wz) / DT, -2.5, 2.5)
        # Two ramps up to and down from the flat central highland. Only ascent costs energy.
        slope = 0.10 if 8 < self.x < 11 else -0.10 if 15 < self.x < 18 else 0.0
        running_w = 12 + 5 * self.speed + 2 * abs(self.wz) + 180 * max(0.0, self.vx * slope)
        effort_w = 22 * math.hypot(ax, ay) + 4 * abs(alpha)
        available_w = power_limit_w + min(24.0, max(0.0, self.buffer_j - 40.0) / DT)
        scale = clip((available_w - running_w) / max(effort_w, 1e-9), 0.0, 1.0)
        power_w = min(available_w, running_w + scale * effort_w)
        self.buffer_j = clip(self.buffer_j + (power_limit_w - power_w) * DT, 0.0, 60.0)
        if blocked:
            self.vx = self.vy = self.wz = 0.0
        else:
            self.vx += ax * scale * DT
            self.vy += ay * scale * DT
            self.wz += alpha * scale * DT
        self.x += self.vx * DT
        self.y += self.vy * DT
        self.yaw = wrap(self.yaw + self.wz * DT)


@dataclass(frozen=True)
class Course:
    name: str
    length: float
    speed: float
    deadline: float
    error_limit: float

    def point(self, s):
        if self.name == 'chicane':
            phase = clip((s - 6) / 10, 0, 1)
            return 2 + s, 4 + 0.9 * (1 - math.cos(2 * math.pi * phase))
        if self.name == 'corner':
            arc = min(s / 3, math.pi / 2)
            return 3 + 3 * math.sin(arc), 7 - 3 * math.cos(arc) + max(0, s - 1.5 * math.pi)
        return 2 + s, 7.5 if self.name == 'crossing' else 4.2


def carts(t):
    return ((10.0, 7.5 + 3.8 * math.sin(0.52 * (t - 5)), 0.40),
            (17.0, 7.5 + 3.4 * math.sin(0.65 * (t - 10)), 0.45))


def clearance(robot, obstacles):
    edges = min(robot.x, WIDTH - robot.x, robot.y, HEIGHT - robot.y)
    nearest = min(math.hypot(robot.x - x, robot.y - y) - radius for x, y, radius in obstacles)
    return min(edges, nearest) - BODY_RADIUS


def run(course):
    robot = Chassis(*course.point(0))
    progress = ref_speed = peak_error = peak_speed = yield_s = hp_hold_s = 0.0
    min_clearance, min_buffer = math.inf, robot.buffer_j
    low_hp = stuck_hold = False
    was_yielding = False
    mismatch_since = detected_at = completion = None
    stopped_for_hp = False
    stayed_stopped_after_unblock = True
    hold_drift = 0.0
    held_x = None

    for step in range(int(course.deadline / DT)):
        t = step * DT
        traffic = carts(t) if course.name == 'crossing' else ()
        # Both cart lanes have marked crossings. Yield on the approach, including braking distance.
        stopping_distance = course.speed ** 2 / (2 * 1.2)
        yielding = any(0 < x - robot.x < 2.8 + stopping_distance and
                       abs(y - robot.y) < 2.8 for x, y, _ in traffic)
        if was_yielding and not yielding:
            # Braking advances the chassis along this straight lane. Resume from the stop point.
            progress = clip(robot.x - course.point(0)[0], 0, course.length)
        was_yielding = yielding
        yield_s += DT if yielding else 0.0
        if course.name == 'hp_hold':
            hp = 100 if 2 <= t < 3 else 220 if 3 <= t < 5 else 340 if t >= 5 else 400
            if hp / 400 < 0.32:
                low_hp = True
            elif hp / 400 >= 0.78:
                low_hp = False
            hp_hold_s += DT if low_hp else 0.0
            if 3 <= t < 5:
                stopped_for_hp |= robot.speed < 0.02
                if held_x is None:
                    held_x = robot.x
                hold_drift = max(hold_drift, abs(robot.x - held_x))

        blocked = course.name == 'wedge' and 2 <= t < 3.5
        if course.name == 'wedge' and t >= 4.25:
            stuck_hold = False  # Simulated operator acknowledgement after removing obstruction.
        hold = yielding or low_hp or stuck_hold
        x0, y0 = course.point(progress)
        # Bound the reference acceleration and brake before the end of the path and the uphill ramp.
        target_speed = min(course.speed, math.sqrt(2 * 0.9 * (course.length - progress)))
        if course.name == 'chicane' and progress < 16:
            target_speed = min(target_speed, math.sqrt(1.1 ** 2 + 2 * 0.9 * max(0, 6 - progress)))
        ref_speed = 0.0 if hold else min(target_speed, ref_speed + 1.2 * DT)
        next_progress = min(course.length, progress + ref_speed * DT)
        ref_x, ref_y = course.point(next_progress)
        vx, vy = limit_vector((ref_x - x0) / DT + 1.8 * (ref_x - robot.x),
                              (ref_y - y0) / DT + 1.8 * (ref_y - robot.y), 2.6)
        ahead = course.point(next_progress + 0.01)
        heading = math.atan2(ahead[1] - ref_y, ahead[0] - ref_x)
        wz = clip(2.0 * wrap(heading - robot.yaw), -0.9, 0.9)
        if hold:
            vx = vy = wz = 0.0

        if math.hypot(vx, vy) > 0.25 and robot.speed < 0.06:
            if mismatch_since is None:
                mismatch_since = t
            if t - mismatch_since >= 0.65 and detected_at is None:
                detected_at = t
                stuck_hold = True
                vx = vy = wz = 0.0
                next_progress = progress
        else:
            mismatch_since = None

        robot.step((vx, vy, wz), power_limit_w=48.0, blocked=blocked)
        if course.name == 'wedge' and 3.5 <= t < 4.25:
            stayed_stopped_after_unblock &= robot.speed < 0.01
        progress = next_progress
        ref_x, ref_y = course.point(progress)
        error = math.hypot(robot.x - ref_x, robot.y - ref_y)
        peak_error = max(peak_error, error)
        peak_speed = max(peak_speed, robot.speed)
        min_buffer = min(min_buffer, robot.buffer_j)
        next_traffic = carts(t + DT) if traffic else ()
        min_clearance = min(min_clearance, clearance(robot, PILLARS + next_traffic))
        if progress >= course.length and error < 0.07 and robot.speed < 0.10:
            completion = t + DT
            break

    checks = {
        'finish': completion is not None, 'tracking': peak_error < course.error_limit,
        'clearance': min_clearance > 0.20, 'buffer_reserve': 40 - 1e-6 <= min_buffer < 60,
        'wedge_detection': (detected_at is not None) == (course.name == 'wedge'),
    }
    extras = {}
    if course.name == 'chicane':
        checks['sprint'] = peak_speed >= 2.0
        extras['peak_speed_m_s'] = round(peak_speed, 3)
    elif course.name == 'corner':
        checks['heading'] = abs(wrap(robot.yaw - math.pi / 2)) < 0.10
        extras['final_heading_rad'] = round(robot.yaw, 3)
    elif course.name == 'crossing':
        checks['yield'] = yield_s > 0.5
        extras['yield_s'] = round(yield_s, 2)
    elif course.name == 'hp_hold':
        checks['recovery'] = abs(hp_hold_s - 3.0) < DT and stopped_for_hp and hold_drift < 0.02
        extras['hp_hold_s'] = round(hp_hold_s, 2)
    else:
        latency = None if detected_at is None else round(detected_at - 2.0, 2)
        checks['stop_latency'] = latency is not None and 0.65 <= latency <= 0.75
        checks['operator_release'] = stayed_stopped_after_unblock
        extras['detection_latency_s'] = latency

    return {
        'scenario': course.name, 'result': 'PASS' if all(checks.values()) else 'FAIL',
        'max_tracking_error_m': round(peak_error, 3), 'min_clearance_m': round(min_clearance, 3),
        'min_buffer_j': round(min_buffer, 2),
        'completion_s': None if completion is None else round(completion, 2),
        'collision_free_finish': completion is not None and min_clearance > 0,
        **extras, 'failed_checks': [name for name, ok in checks.items() if not ok],
    }


def main():
    start = time.perf_counter()
    courses = [
        Course('chicane', 22, 2.2, 24, 1.3), Course('corner', 8.6, 1.1, 18, 0.65),
        Course('crossing', 18, 1.55, 36, 1.0), Course('hp_hold', 10, 1.25, 24, 0.75),
        Course('wedge', 10, 1.3, 24, 1.5),
    ]
    results = [run(course) for course in courses]
    for row in results:
        print(json.dumps(row, allow_nan=False))
    passed = sum(row['result'] == 'PASS' for row in results)
    finishes = sum(row['collision_free_finish'] for row in results)
    elapsed = time.perf_counter() - start
    success = passed == len(results) and elapsed < 5
    print(json.dumps({'result': 'PASS' if success else 'FAIL', 'passed': passed, 'total': len(results),
                      'collision_free_finish_pct': 100 * finishes / len(results),
                      'wall_s': round(elapsed, 4)}))
    return 0 if success else 1


if __name__ == '__main__':
    sys.exit(main())
