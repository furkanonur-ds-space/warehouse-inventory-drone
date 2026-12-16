"""
Explore the warehouse in Gazebo, starting from an empty map.

    python3 explore/fly.py --rule value --out out/explore/value_1

The decisions are explorer.py's, unchanged; this file replaces its drawn world
with the simulator: ranges come from the vehicle's TOF, positions from PX4's
estimate, and time is the simulator's clock. layout.json is read for what the
vehicle is told beforehand (the area, the take-off point, the shelf levels) and
afterwards to score the result. Where the racks are is never passed on.

Written to --out: layout.json, flown with WAREHOUSE_LAYOUT; map.npz; and
report.json with the time taken and how far each face is from the truth.
"""

import argparse
import asyncio
import json
import math
import os
import sys
import threading
import time
from collections import deque

import numpy as np

from explorer import (CELL, DECK, GAP, HEIGHT, KERNEL, LOOK_EVERY, RULES, SPEED,
                      TOF_RANGE, YAW_RATE, Explorer, wrap)
from find_racks import find_faces, read_template, to_layout
from world import HERE, project_world

# Heights that count as a rack in the way. Below is floor, above is clear of
# the vehicle; between them a rack shows its beam, its posts or its boxes.
BAND = (0.15, 1.20)
TOF_X = 0.066                     # sensor ahead of the body's centre
LEVEL = math.radians(8.0)         # rays this flat say the way ahead is clear
ACCEL = 1.0                       # m/s2; the map allows for the tilt
TURNING_SPEED = 0.5               # through a bend without stopping
STOP_AHEAD = 0.33                 # metres; nearer than this ahead, stop
HALF_WIDTH = 0.14                 # of the strip the body sweeps
ARRIVED = 0.06
LIMIT_S = 1500.0


def fan(ranges, az, el, yaw, pitch, roll, height, heights=False):
    """
    One TOF message as a flat fan. For each column: its angle in the world,
    the range, whether that is a hit, and how far the floor is proven clear;
    with heights, also how high above the floor the hit was.

    The sensor has rows as well, and one row is not enough: a rack is open
    between its boxes and above its beams. The nearest thing a column touches
    between the BAND heights is what stands there. yaw, pitch and roll are the
    body's, nose up and left wing up being positive.
    """
    v, h = ranges.shape
    ce = np.cos(el)[:, None]
    body = np.stack([ce * np.cos(az), ce * np.sin(az),
                     np.repeat(np.sin(el)[:, None], h, 1)], -1)
    cp, sp, cr, sr = (math.cos(pitch), math.sin(pitch), math.cos(roll),
                      math.sin(roll))
    # Left side up by roll about the nose, then the nose up by pitch.
    level = np.array([[cp, 0, -sp], [0, 1, 0], [sp, 0, cp]]) @ np.array(
        [[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    d = body @ level.T
    flat = np.hypot(d[..., 0], d[..., 1])
    ok = np.isfinite(ranges) & (ranges > 0.12)
    r = np.where(ok, ranges, 0.0)
    height = height + TOF_X * math.sin(pitch)
    z = height + r * d[..., 2]
    inside = ok & (z > BAND[0]) & (z < BAND[1])
    across = np.where(inside, r * flat, np.inf)
    near = across.min(0)
    row = across.argmin(0)
    hit = np.isfinite(near)
    # With nothing in the band, only flat rays that ran out say it is clear.
    flattest = np.abs(d[..., 2]).argmin(0)
    k = np.arange(h)
    clear = ~hit & ~ok[flattest, k] & (
        np.abs(d[flattest, k, 2]) < math.sin(LEVEL))
    row = np.where(hit, row, flattest)
    angle = yaw + np.arctan2(d[row, k, 1], d[row, k, 0])
    reach = np.where(hit, np.minimum(near, TOF_RANGE), TOF_RANGE)
    hit &= near < TOF_RANGE
    # Where each descending ray came down through the deck's height unhindered
    # (see DECK), from the steepest outwards until one is stopped or lands more
    # than GAP beyond the last.
    with np.errstate(divide="ignore", invalid="ignore"):
        ring = np.where(d[..., 2] < 0, (height - DECK) / -d[..., 2], np.inf)
    # Met nothing until well below the deck. Judged by height and not by range:
    # for a flat ray a centimetre of altitude is ten of range.
    passed = (ring < TOF_RANGE) & (~ok | (z < DECK - 0.06))
    out = np.where(passed, ring * flat, np.inf)
    with np.errstate(invalid="ignore"):
        step = np.diff(out, axis=0, prepend=out[:1])
    step[0] = 0.0
    good = np.logical_and.accumulate(passed & (step <= GAP), axis=0)
    proven = np.where(good, out, 0.0).max(0)
    use = hit | clear
    if heights:
        return (angle[use], reach[use], hit[use], proven[use],
                z[row, k][use])
    return angle[use], reach[use], hit[use], proven[use]


class Pilot:
    """Sends PX4 a setpoint every tenth of a second, whoever is thinking."""

    def __init__(self, scanner, drone):
        self.s, self.drone = scanner, drone
        self.x, self.y, _ = scanner.ned_to_gazebo(
            scanner.current_pos["n"], scanner.current_pos["e"], 0)
        self.yaw = math.radians(90 - scanner.current_yaw["deg"])
        self.down = scanner.current_pos["d"]
        self.path, self.yaw_goal = deque(), self.yaw
        self.speed = 0.0
        self.over = False

    async def run(self):
        s = self.s
        goal_down = s.origin_pos["d"] - (HEIGHT - s.GROUND_OFFSET)
        before = s.sim_now["s"]
        while not self.over:
            now = s.sim_now["s"]
            dt, before = min(0.3, max(0.0, now - before)), now
            self.down += float(np.clip(goal_down - self.down, -.4 * dt,
                                       .4 * dt))
            self.yaw += float(np.clip(wrap(self.yaw_goal - self.yaw),
                                      -YAW_RATE * dt, YAW_RATE * dt))
            self.advance(dt)
            n = s.origin_pos["n"] + self.y - s.SPAWN_Y
            e = s.origin_pos["e"] + self.x - s.SPAWN_X
            await s.send_setpoint(self.drone, n, e, self.down,
                                  90 - math.degrees(self.yaw))
            await asyncio.sleep(0.05)

    def advance(self, dt):
        """Along the path, slow enough to stop at its end."""
        try:
            points = list(self.path)
        except RuntimeError:          # changed while being read
            return
        if not points or dt <= 0:
            self.speed = 0.0 if not points else self.speed
            return
        left, px, py = 0.0, self.x, self.y
        for x, y, _, _ in points:
            left += math.hypot(x - px, y - py)
            px, py = x, y
        self.speed = min(self.speed + ACCEL * dt, points[0][3],
                         math.sqrt(2 * ACCEL * left) + 0.05)
        step = self.speed * dt
        while self.path and step > 0:
            x, y, yaw, _ = self.path[0]
            self.yaw_goal = yaw
            leg = math.hypot(x - self.x, y - self.y)
            if leg > step:
                self.x += (x - self.x) * step / leg
                self.y += (y - self.y) * step / leg
                return
            self.x, self.y = x, y
            step -= leg
            try:
                self.path.popleft()
            except IndexError:
                return


class GazeboExplorer(Explorer):
    """Explorer's decisions with a simulated vehicle under them."""

    def __init__(self, world, scanner, pilot, messages, attitudes):
        self.s, self.pilot = scanner, pilot
        self.messages, self.attitudes = messages, attitudes
        self.begin = scanner.sim_now["s"]
        self.scans = self.skipped = self.stops = 0
        # Nearest thing ahead in the last scan and in the one before. A stop
        # needs both: in the 0.50 m aisle a single scan stopped two flights
        # (13 Dec, x=2.43 y=-2.3 and -1.8) where the map shows nothing, and
        # each gave up the rest of that aisle. At 20 Hz the second scan costs
        # 5 cm of the 33.
        self.ahead = self.ahead_before = np.inf
        self.ahead_rays = None
        self.spent = {"turning": 0.0, "flying": 0.0, "choosing": 0.0}
        # Every turn as (degrees, seconds) and every run as (metres, bends,
        # seconds): what explorer.py's clock is fitted to.
        self.turns, self.runs = [], []
        super().__init__(world, np.random.default_rng(0))

    # -- where it is ------------------------------------------------------
    def here(self):
        x, y, _ = self.s.ned_to_gazebo(self.s.current_pos["n"],
                                       self.s.current_pos["e"], 0)
        self.x, self.y = self.world.to_grid(x, y)
        self.yaw = wrap(math.radians(90 - self.s.current_yaw["deg"]))
        self.time = self.s.sim_now["s"] - self.begin
        if math.dist(self.track[-1], (self.x, self.y)) > 0.05:
            self.flown += math.dist(self.track[-1], (self.x, self.y))
            self.track.append((self.x, self.y))

    def look(self):
        """Put every range message since the last look on the map."""
        while self.messages:
            when, ranges, az, el = self.messages.popleft()
            pose = self.s.pose_at(when)
            tilt = self.attitudes.at(when)
            if pose is None or tilt is None:
                self.skipped += 1
                continue
            x, y, z = self.s.ned_to_gazebo(*pose[:3])
            yaw = math.radians(90 - pose[3])
            angle, reach, hit, proven, high = fan(ranges, az, el, yaw, *tilt,
                                                  z, heights=True)
            if z < HEIGHT - 0.15 or not len(angle):
                continue
            gx, gy = self.world.to_grid(x + TOF_X * math.cos(yaw),
                                        y + TOF_X * math.sin(yaw))
            shown = np.where(hit, reach, TOF_RANGE)
            KERNEL.integrate(self.map, self.hit_count, self.pass_count,
                             self.w, self.h, CELL, gx, gy,
                             angle.astype(float), shown.astype(float),
                             proven.astype(float),
                             len(angle), TOF_RANGE)
            c, s = np.cos(angle[hit]), np.sin(angle[hit])
            self.hits.append(np.column_stack([
                gx + reach[hit] * c, gy + reach[hit] * s, c, s]))
            # The strip the body sweeps lies along the way it is going, not
            # the way its nose points. The pilot turns 30 deg/s and a run
            # starts up to 50 deg off the nose, so measured from the nose the
            # rack beside the 0.50 m aisle fell inside the strip: 18 of the
            # 19 stops of 16 Dec, all there, at 30-43 deg off the nose and
            # 0.20 m. Turning on the spot there is no way, and the nose is it.
            way = self.pilot.yaw_goal if self.pilot.path else yaw
            side = reach * np.sin(angle - way)
            front = hit & (np.abs(side) < HALF_WIDTH) & (
                np.cos(angle - way) > 0)
            self.ahead_before = self.ahead
            self.ahead = reach[front].min() if front.any() else np.inf
            if front.any():
                k = np.flatnonzero(front)[np.argmin(reach[front])]
                self.ahead_rays = (when, round(float(z), 3), tilt,
                                   round(math.degrees(angle[k] - yaw), 1),
                                   round(float(reach[k]), 3), int(front.sum()),
                                   round(math.degrees(wrap(way - yaw)), 1),
                                   round(float(high[k]), 3),
                                   round(float(high[front].min()), 3),
                                   round(float(high[front].max()), 3))
            self.scans += 1
        self.here()

    def wait(self, finished, limit):
        """Keep looking until finished() or limit simulated seconds."""
        start, wall = self.s.sim_now["s"], time.monotonic()
        while not finished():
            if self.s.sim_now["s"] - start > limit:
                return False
            if time.monotonic() - wall > 6 * limit + 30:
                raise RuntimeError("the simulator stopped")
            self.look()
            time.sleep(0.02)
        return True

    # -- moving -------------------------------------------------------------
    @property
    def done(self):
        # Longer than explorer.py allows: a real vehicle speeds up and stops.
        return not self.frontiers or self.time >= LIMIT_S

    def clock(self):
        return self.s.sim_now["s"]

    def turn(self, yaw):
        start = self.clock()
        change = abs(wrap(yaw - self.yaw))
        self.pilot.yaw_goal = wrap(yaw)
        self.wait(lambda: abs(wrap(math.radians(
            90 - self.s.current_yaw["deg"]) - yaw)) < math.radians(4), 15)
        self.look()
        self.spent["turning"] += self.clock() - start
        self.turns.append((round(math.degrees(change), 1),
                           round(self.clock() - start, 2)))

    def run(self, points):
        """Fly points (x, y, heading) without stopping between them."""
        if not points:
            return True
        ox, oy = self.world.origin
        path, before = [], None
        for x, y, yaw in points:
            bend = before is not None and abs(wrap(yaw - before)) > 0.35
            path.append((x + ox, y + oy, yaw,
                         TURNING_SPEED if bend else SPEED))
            before = yaw
        start = self.clock()
        length = sum(math.dist(a[:2], b[:2]) for a, b in zip(
            [(self.x + ox, self.y + oy)] + path[:-1], path))
        bends = sum(p[3] < SPEED for p in path)
        self.pilot.path.extend(path)
        x, y = points[-1][:2]
        blocked = []

        def finished():
            # A goal may lie close to a rack: only what is nearer than it.
            left = math.hypot(self.x - x, self.y - y)
            near = min(STOP_AHEAD, left + 0.1)
            if (self.pilot.path and self.ahead < near
                    and self.ahead_before < near):
                self.pilot.path.clear()
                blocked.append(1)
            return (not self.pilot.path
                    and (blocked or math.hypot(self.x - x, self.y - y)
                         < ARRIVED)
                    and self.s.current_motion["speed"] < 0.08)
        self.wait(finished, 15 + 3 * LOOK_EVERY * len(points) / SPEED)
        self.pilot.path.clear()
        self.spent["flying"] += self.clock() - start
        self.runs.append((round(length, 2), bends,
                          round(self.clock() - start, 2)))
        if blocked:
            self.stops += 1
            # time, height, tilt, bearing off the nose, range, rays in front,
            # way off the nose, height of the nearest hit and the lowest and
            # highest hit in front
            print(f"[STOP] rays {self.ahead_rays}")
            print(f"[STOP] something {self.ahead:.2f} m ahead at "
                  f"x={self.x + ox:+.2f} y={self.y + oy:+.2f}")
            # Hold where it is, not where the setpoint had got to.
            self.pilot.x, self.pilot.y = self.x + ox, self.y + oy
        return not blocked

    def follow(self, cells):
        points = np.column_stack([(cells % self.w + .5) * CELL,
                                  (cells // self.w + .5) * CELL])
        stride = max(1, int(LOOK_EVERY / CELL))
        points = np.vstack([points[stride::stride], points[-1:]])
        x, y, heading = self.x, self.y, self.yaw
        batch = []
        for px, py in points:
            if math.hypot(px - x, py - y) < 1e-6:
                continue
            new = math.atan2(py - y, px - x)
            if abs(wrap(new - heading)) > math.radians(50):
                if not self.run(batch):
                    break
                batch = []
                self.turn(new)
            batch.append((px, py, new))
            x, y, heading = px, py, new
        else:
            if self.run(batch):
                return
        # Stopped short. The map has what it saw; do not ask for this again.
        jj, ii = np.ogrid[:self.h, :self.w]
        goal = cells[-1]
        self.given_up |= np.hypot(jj - goal // self.w,
                                  ii - goal % self.w) * CELL < 0.4

    def look_for_frontiers(self):
        start = self.clock()
        super().look_for_frontiers()
        self.spent["choosing"] += self.clock() - start

    def go(self, frontier):
        took = super().go(frontier)
        ox, oy = self.world.origin
        print(f"[EXPLORE] {self.time:5.0f} s  x={self.x + ox:+6.2f} "
              f"y={self.y + oy:+6.2f}  {len(self.frontiers)} frontiers, "
              f"{100 * np.mean(self.map > 0):.0f} % seen", flush=True)
        return took


class Attitudes:
    """Nose up and left side up, by simulated time."""

    def __init__(self):
        self.rows = deque(maxlen=400)

    async def track(self, drone):
        async for o in drone.telemetry.odometry():
            q = o.q
            pitch = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z),
                              1 - 2 * (q.x ** 2 + q.y ** 2))
            self.rows.append((o.time_usec / 1e6, pitch, roll))

    def at(self, when):
        rows = list(self.rows)
        if not rows:
            return None
        best = min(rows, key=lambda r: abs(r[0] - when))
        return best[1:] if abs(best[0] - when) < 0.15 else None


def score(explorer, layout, template):
    """The map against the truth, which only this function reads."""
    found = sorted(f["face_x"] for f in layout["aisle_faces"])
    true = sorted(f["face_x"] for f in template["aisle_faces"])
    errors = [round(min((abs(g - t) for g in found), default=9.9), 3)
              for t in true]
    return {"explored_s": round(explorer.time, 1),
            "flown_m": round(explorer.flown, 1),
            "finished": not explorer.frontiers,
            "faces_found": sum(e < 0.10 for e in errors),
            "faces": len(true), "face_error_m": errors,
            "spurious_faces": max(0, len(found) - len(true)),
            "y_error_m": [round(layout[k] - template[k], 3)
                          for k in ("y_south", "y_north")],
            "range_messages": explorer.scans, "skipped": explorer.skipped,
            "emergency_stops": explorer.stops,
            "seconds_spent": {k: round(v, 1) for k, v in explorer.spent.items()},
            "turns": explorer.turns, "runs": explorer.runs}


async def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--rule", default="value",
                        help=f"{', '.join(RULES)}, or a policy file")
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    if args.rule in RULES:
        choose = RULES[args.rule]
    else:
        from stable_baselines3 import PPO
        from learn import learned
        choose = learned(PPO.load(args.rule, device="cpu"))

    sys.path.insert(0, os.path.join(HERE, os.pardir, "scanner"))
    import scanner
    import gz.transport13 as transport
    from gz.msgs10.laserscan_pb2 import LaserScan
    from mavsdk import System

    messages, attitudes = deque(maxlen=200), Attitudes()

    def on_tof(msg):
        v, h = msg.vertical_count, msg.count
        messages.append((
            scanner.stamp_seconds(msg),
            np.array(msg.ranges, float).reshape(v, h),
            np.linspace(msg.angle_min, msg.angle_max, h),
            np.linspace(msg.vertical_angle_min, msg.vertical_angle_max, v)))

    drone = System()
    await drone.connect(system_address="udp://:14540")
    async for state in drone.core.connection_state():
        if state.is_connected:
            break
    tasks = [asyncio.create_task(scanner.track_odometry(drone)),
             asyncio.create_task(attitudes.track(drone))]
    async for health in drone.telemetry.health():
        if health.is_local_position_ok:
            break
    await asyncio.sleep(2)
    scanner.origin_pos = dict(scanner.current_pos)
    pilot = Pilot(scanner, drone)
    await scanner.send_setpoint(drone, scanner.current_pos["n"],
                                scanner.current_pos["e"],
                                scanner.current_pos["d"],
                                scanner.current_yaw["deg"])
    await drone.offboard.start()
    await drone.action.arm()
    tasks.append(asyncio.create_task(pilot.run()))
    node = transport.Node()
    node.subscribe(LaserScan, scanner.TOF_SCAN, on_tof)
    print("[INFO] Taking off", flush=True)
    while abs(scanner.current_pos["d"] - scanner.origin_pos["d"]) < (
            HEIGHT - scanner.GROUND_OFFSET - 0.08):
        await asyncio.sleep(0.2)
    print("[INFO] Exploring", flush=True)

    result = {}

    def explore():
        try:
            e = result["e"] = GazeboExplorer(project_world(), scanner, pilot,
                                             messages, attitudes)
            while not e.done:
                e.go(choose(e))
        except Exception as error:                     # land whatever happened
            result["error"] = error

    thread = threading.Thread(target=explore, daemon=True)
    thread.start()
    while thread.is_alive():
        if tasks[-1].done():
            raise RuntimeError("the pilot stopped") from tasks[-1].exception()
        await asyncio.sleep(0.5)

    os.makedirs(args.out, exist_ok=True)
    if "e" in result:
        e = result["e"]
        np.savez_compressed(
            os.path.join(args.out, "map.npz"), map=e.map, hits=np.vstack(
                e.hits), track=np.array(e.track), origin=e.world.origin)
        template = read_template()
        layout = to_layout(find_faces(e), template)
        with open(os.path.join(args.out, "layout.json"), "w",
                  encoding="utf-8") as handle:
            json.dump(layout, handle, indent=1)
        report = {"rule": args.rule, **score(e, layout, template),
                  "error": repr(result.get("error"))}
        with open(os.path.join(args.out, "report.json"), "w",
                  encoding="utf-8") as handle:
            json.dump(report, handle, indent=1)
        print(json.dumps(report, indent=1))
    print("EXPLORATION", "FAILED" if "error" in result else "COMPLETE")
    print("[INFO] Landing", flush=True)
    pilot.over = True
    await drone.offboard.stop()
    await drone.action.land()
    await asyncio.sleep(3)
    if "error" in result:
        raise result["error"]


if __name__ == "__main__":
    asyncio.run(main())
