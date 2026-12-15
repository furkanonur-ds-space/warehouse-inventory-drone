#!/usr/bin/env python3
"""
fly.py without Gazebo: the same racks as boxes in three dimensions, a vehicle
that lags behind its setpoint and tilts as it speeds up, and a faster clock.

    python3 explore/test_fly.py [rule]

Not part of run_tests.sh: it takes minutes.
"""

import asyncio
import json
import math
import os
import sys
import threading
import time
from collections import deque

import numpy as np

from explorer import HEIGHT, ROWS, RULES
from find_racks import find_faces, read_template, to_layout
from fly import Attitudes, GazeboExplorer, Pilot, fan, score
from world import project_world

RATE = 2.0                        # simulated seconds in a real one
AZ = np.linspace(-0.925, 0.925, 96)
EL = ROWS
rng = np.random.default_rng(1)


def racks():
    """Beams, posts and boxes of the lowest level, as (low, high) corners."""
    out = [((-28, -24, -1), (28, 24, 0))]
    for face in read_template()["aisle_faces"]:
        x, into = face["face_x"], 1 if face["yaw_deg"] > 0 else -1

        def add(a, b, y0, y1, z0, z1):
            xs = sorted((x + into * a, x + into * b))
            out.append(((xs[0], y0, z0), (xs[1], y1, z1)))
        for a in (0.0, 1.0):
            add(a, a + 0.1, -8.1, 8.1, 0.40, 0.50)
            for k in range(7):
                add(a, a + 0.1, -8.15 + 2.7 * k, -8.05 + 2.7 * k, 0, 5)
        add(0, 1.1, -8.1, 8.1, 0.48, 0.50)
        for k in range(18):
            mid = -7.65 + 0.9 * k
            add(0.02, 0.4, mid - 0.18, mid + 0.18, 0.50, 0.85)
    return np.array(out, float)


BOXES = racks()


def cast(origin, d):
    """Ranges along unit rays d (n, 3) to the nearest box."""
    gap = np.maximum(BOXES[:, 0] - origin, origin - BOXES[:, 1]).clip(0)
    near = BOXES[np.hypot(gap[:, 0], gap[:, 1]) < 5]
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1 / d[:, None, :]
        a = (near[None, :, 0] - origin) * inv
        b = (near[None, :, 1] - origin) * inv
    low = np.minimum(a, b).max(2)
    high = np.maximum(a, b).min(2)
    t = np.where((high >= low) & (high > 0), np.maximum(low, 0), np.inf)
    r = t.min(1) + rng.normal(0, 0.01, len(d))
    return np.where((r > 0.1) & (r < 5), r, np.inf)


def measure(x, y, z, yaw, pitch, roll):
    ce = np.cos(EL)[:, None]
    body = np.stack([ce * np.cos(AZ), ce * np.sin(AZ), np.repeat(
        np.sin(EL)[:, None], len(AZ), 1)], -1).reshape(-1, 3)
    cy, sy, cp, sp, cr, sr = (math.cos(yaw), math.sin(yaw), math.cos(pitch),
                              math.sin(pitch), math.cos(roll), math.sin(roll))
    turn = (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
            @ np.array([[cp, 0, -sp], [0, 1, 0], [sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))
    nose = np.array([x, y, z]) + turn @ [0.066, 0, 0]
    return cast(nose, body @ turn.T).reshape(len(EL), len(AZ))


class FakeScanner:
    """The parts of scanner.py that fly.py uses, over a toy vehicle."""
    SPAWN_X, SPAWN_Y, GROUND_OFFSET = -8.5, -9.0, 0.033

    def __init__(self):
        self.origin_pos = {"n": 0.0, "e": 0.0, "d": 0.0}
        self.current_pos = dict(self.origin_pos)
        self.current_yaw = {"deg": 90.0}
        self.current_motion = {"speed": 0.0}
        self.sim_now = {"s": 100.0}
        self.target = (0.0, 0.0, 0.0, 90.0)
        self.history = deque(maxlen=400)
        self.v = np.zeros(3)
        self.closest = np.inf

    def ned_to_gazebo(self, n, e, d):
        return e + self.SPAWN_X, n + self.SPAWN_Y, -d + self.GROUND_OFFSET

    async def send_setpoint(self, drone, n, e, d, yaw):
        self.target = (n, e, d, yaw)

    def pose_at(self, when):
        return min(list(self.history), key=lambda h: abs(h[0] - when))[1:]

    def live(self, messages, attitudes, stop):
        dt, k = 0.02, 0
        p = np.zeros(3)
        while not stop.is_set():
            begin = time.monotonic()
            want = np.array(self.target[:3])
            pull = np.clip(6 * (want - p) - 4.5 * self.v, -4, 4)
            self.v += pull * dt
            p = p + self.v * dt
            yaw = self.current_yaw["deg"]
            yaw += np.clip((self.target[3] - yaw + 180) % 360 - 180,
                           -60 * dt, 60 * dt)
            self.current_yaw["deg"] = yaw
            for key, value in zip("ned", p):
                self.current_pos[key] = float(value)
            self.current_motion["speed"] = float(np.linalg.norm(self.v))
            now = self.sim_now["s"] + dt
            heading = math.radians(90 - yaw)
            ahead = pull[1] * math.cos(heading) + pull[0] * math.sin(heading)
            left = -pull[1] * math.sin(heading) + pull[0] * math.cos(heading)
            pitch, roll = -ahead / 9.8, -left / 9.8
            self.history.append((now, *p, yaw))
            attitudes.rows.append((now, pitch, roll))
            self.sim_now["s"] = now
            x, y, z = self.ned_to_gazebo(*p)
            if z > 0.3:
                gap = np.maximum(np.maximum(BOXES[1:, 0, :2] - (x, y),
                                            (x, y) - BOXES[1:, 1, :2]), 0)
                self.closest = min(self.closest,
                                   np.hypot(*gap.T).min())
            k += 1
            if k % 10 == 0:
                messages.append((now, measure(x, y, z, heading, pitch, roll),
                                 AZ, EL))
            time.sleep(max(0, dt / RATE - (time.monotonic() - begin)))


def deepest_floor():
    """
    How far into a rack one look calls floor, at worst. From the aisle, from
    the open end and past a corner, level and tilted as in speeding up.
    """
    worst = 0
    for x, y in ((-9.45, 1), (-8.5, 1), (-8.5, 7), (-10.2, 8.5), (-10.2, 9.8),
                 (-9.4, 8.5), (-8.6, 9.0), (-8.6, 10.0)):
        for pitch, roll in ((0, 0), (0.06, 0), (-0.06, 0.04)):
            for yaw in np.radians(range(0, 360, 30)):
                # The altitude it believes is 3 cm out.
                angle, _, _, proven = fan(
                    measure(x, y, HEIGHT, yaw, pitch, roll), AZ, EL, yaw,
                    pitch, roll, HEIGHT + rng.choice((-0.03, 0.03)))
                r = np.linspace(0, 1, 60)[:, None] * proven
                gx = x + 0.066 * math.cos(yaw) + r * np.cos(angle)
                gy = y + 0.066 * math.sin(yaw) + r * np.sin(angle)
                depth = np.min([gx + 10.8, -9.7 - gx, 8.1 - gy], axis=0)
                worst = max(worst, depth.max())
    return worst


async def main():
    deepest = deepest_floor()
    print(f"one look calls floor at most {100 * deepest:.0f} cm of a rack")
    fake, messages, attitudes = FakeScanner(), deque(maxlen=200), Attitudes()
    pilot, stop = Pilot(fake, None), threading.Event()
    threading.Thread(target=fake.live, args=(messages, attitudes, stop),
                     daemon=True).start()
    task = asyncio.create_task(pilot.run())
    while fake.current_pos["d"] > -0.6:
        await asyncio.sleep(0.05)
    choose = RULES[sys.argv[1] if len(sys.argv) > 1 else "value"]

    def explore():
        e = GazeboExplorer(project_world(), fake, pilot, messages, attitudes)
        while not e.done:
            e.go(choose(e))
        return e
    e = await asyncio.get_running_loop().run_in_executor(None, explore)
    pilot.over = True
    await task
    stop.set()
    template = read_template()
    report = score(e, to_layout(find_faces(e), template), template)
    print(report, f"\nclosest to anything solid: {fake.closest:.2f} m")
    if os.environ.get("TEST_FLY_REPORT"):
        # Every turn and run, to fit explorer.py's clock to.
        with open(os.environ["TEST_FLY_REPORT"], "w", encoding="utf-8") as f:
            json.dump(report, f)
    ok = (deepest < 0.15 and report["faces_found"] == 8 and report["finished"]
          and fake.closest > 0.15)
    print("passed" if ok else "FAILED")

    return not ok


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
