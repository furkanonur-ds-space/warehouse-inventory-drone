"""
fly.py's explorer in PyBullet: a three dimensional world that runs as fast as
the computer allows, for training the frontier choice closer to Gazebo.

    python3 explore/bullet_fly.py [rule] [--world project|SEED] [--gui]

The 2D world (world.py, explorer.py) is fast but flat: racks are solid
rectangles, the sensor is one fan, and flying is a formula. A policy trained
there was 6 % faster than the best rule on 50 new warehouses and 2 % slower in
Gazebo (16 Dec). Here the decisions, the map and the pilot are fly.py's, as in
Gazebo; what changes underneath is

  - the racks: posts, beams, a deck and boxes with gaps between them, so rays
    pass through a rack and over its deck as they do in Gazebo;
  - the vehicle: gym-pybullet-drones' quadrotor under its PID controller,
    following the pilot's setpoints, so it lags, tilts and overshoots;
  - the sensor: a TOF of AZ x EL rays cast into that world with noise;
  - the clock: simulated, stepped in lockstep with the explorer, with no
    sleeping, no threads and no wall clock.

The vehicle model is a Crazyflie, lighter than ours; the PID is tuned for it.
What carries over is that a body has to speed up, slow down and settle.
"""

import argparse
import contextlib
import io
import json
import math
import sys
import time
from collections import deque

import numpy as np
import pybullet as p
from gym_pybullet_drones.control.DSLPIDControl import DSLPIDControl
from gym_pybullet_drones.envs.CtrlAviary import CtrlAviary
from gym_pybullet_drones.utils.enums import DroneModel, Physics

from explorer import HEIGHT, ROWS, RULES, wrap
from find_racks import find_faces, read_template, to_layout
from fly import Attitudes, GazeboExplorer, Pilot, score
from world import RACK_DEPTH, project_world, random_world

PYB_HZ, CTRL_HZ = 240, 48
TOF_HZ = 10
AZ = np.linspace(-0.925, 0.925, 32)
EL = ROWS                          # 96 rows, as Gazebo's TOF while exploring
TOF_X = 0.066
TOF_NOISE = 0.01
GROUND_OFFSET = 0.033
POST_EVERY = 2.7
# warehouse.yaml boxes: three a bay, each one of four sizes (along the rack,
# into it, up), standing 0.02 m back from the face.
BOX_SIZES = ((0.32, 0.26, 0.28), (0.40, 0.30, 0.30), (0.60, 0.40, 0.40),
             (0.80, 0.60, 0.50))
PER_BAY = 3
FRONT_GAP = 0.02
# Position gains of the PID across, (P, D). The library's 0.4 and 0.2 are for
# hovering: a 5 m leg overshot by 0.21 m and took 17.5 s to settle within
# fly.ARRIVED, against about 6.9 s in Gazebo (1.03 s/m + 1.75 s a run, fitted
# to three explorations of 16 Dec). 1.2 and 0.7: 6.9 s, 8 cm over (17 Dec).
# 1.5 and 0.9 settled in 7.0 s but a pitch swing grew while turning at
# 0.6 m/s and the vehicle rolled over (project warehouse, s1, seed 101; 153
# deg). 1.2 and 0.7 flew the same 400 s leaning at most 9 deg.
POSITION_GAINS = (1.2, 0.7)
# Tipped further than this, or below this height once up: it has fallen.
FALLEN_TILT, FALLEN_HEIGHT = 1.0, 0.3


class Fallen(Exception):
    """The vehicle rolled over or came down: the exploration is over."""


def racks(world, rng, fill=1.0):
    """
    Beams, posts, the deck and the boxes of the lowest level, as (low, high)
    corners, for every rack block of the world. Only the lowest level: the
    map keeps what lies between 0.15 and 1.20 m (fly.BAND) and the vehicle
    flies at 0.80. fill is the share of box places taken.
    """
    y0, y1 = world.span
    out = []
    for left, right, sides in world.rows:
        def add(a, b, ya, yb, za, zb):
            out.append(((a, ya, za), (b, yb, zb)))
        for edge in (left, right - 0.1):
            add(edge, edge + 0.1, y0, y1, 0.40, 0.50)               # beam
            for k in range(int((y1 - y0) / POST_EVERY) + 1):
                y = min(y0 + POST_EVERY * k, y1 - 0.1)
                add(edge, edge + 0.1, y, y + 0.1, 0.0, 5.0)        # post
        add(left, right, y0, y1, 0.48, 0.50)                       # deck
        for side in sides:
            face = left if side < 0 else right
            inward = 1 if side < 0 else -1
            room = (right - left) / len(sides) - FRONT_GAP - 0.05
            slot = POST_EVERY / PER_BAY
            for k in range(int((y1 - y0) / slot)):
                if rng.random() > fill:
                    continue
                wide, deep, tall = BOX_SIZES[rng.integers(len(BOX_SIZES))]
                deep = min(deep, room)
                mid = y0 + slot * (k + 0.5)
                xs = sorted((face + inward * FRONT_GAP,
                             face + inward * (FRONT_GAP + deep)))
                add(xs[0], xs[1], mid - wide / 2, mid + wide / 2,
                    0.50, 0.50 + tall)
    # The edge of the area to take stock of, which the 2D world calls solid.
    ox, oy = world.origin
    h, w = world.solid.shape
    x1, y1w = ox + w * 0.05, oy + h * 0.05
    for a, b in (((ox - 0.1, oy - 0.1), (x1 + 0.1, oy)),
                 ((ox - 0.1, y1w), (x1 + 0.1, y1w + 0.1)),
                 ((ox - 0.1, oy), (ox, y1w)), ((x1, oy), (x1 + 0.1, y1w))):
        out.append(((a[0], a[1], 0.0), (b[0], b[1], 3.0)))
    return np.array(out, float)


class BulletWorld:
    """The quadrotor, the racks and the TOF, stepped by hand."""

    def __init__(self, world, rng, gui=False, fill=1.0):
        self.world, self.rng = world, rng
        self.boxes = racks(world, rng, fill)
        x, y = world.start
        self.env = CtrlAviary(
            drone_model=DroneModel.CF2X, num_drones=1,
            initial_xyzs=np.array([[x, y, GROUND_OFFSET]]),
            initial_rpys=np.zeros((1, 3)), physics=Physics.PYB,
            pyb_freq=PYB_HZ, ctrl_freq=CTRL_HZ, gui=gui, record=False,
            obstacles=False, user_debug_gui=False)
        self.client = self.env.getPyBulletClient()
        for low, high in self.boxes:
            half = (high - low) / 2
            shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=half,
                                           physicsClientId=self.client)
            visual = (p.createVisualShape(p.GEOM_BOX, halfExtents=half,
                                          rgbaColor=[.6, .5, .3, 1],
                                          physicsClientId=self.client)
                      if gui else -1)
            p.createMultiBody(0, shape, visual, (low + high) / 2,
                              physicsClientId=self.client)
        self.ctrl = DSLPIDControl(drone_model=DroneModel.CF2X)
        self.ctrl.P_COEFF_FOR[:2], self.ctrl.D_COEFF_FOR[:2] = POSITION_GAINS
        self.dt = 1.0 / CTRL_HZ
        self.now = 0.0
        self.target = np.array([x, y, GROUND_OFFSET, 0.0])
        self.state = self.env._getDroneStateVector(0)
        self.touched = 0
        self.up = False
        self.fallen = False
        self.closest = np.inf
        self.next_tof = 0.0
        ce = np.cos(EL)[:, None]
        self.rays = np.stack([ce * np.cos(AZ), ce * np.sin(AZ), np.repeat(
            np.sin(EL)[:, None], len(AZ), 1)], -1).reshape(-1, 3)

    def pose(self):
        """x, y, z, yaw (rad), nose up, left side up."""
        s = self.state
        roll, pitch, yaw = s[7:10]
        return s[0], s[1], s[2], yaw, -pitch, roll

    def step(self):
        action, _, _ = self.ctrl.computeControlFromState(
            control_timestep=self.dt, state=self.state,
            target_pos=self.target[:3],
            target_rpy=np.array([0.0, 0.0, self.target[3]]))
        self.env.step(action.reshape(1, 4))
        self.state = self.env._getDroneStateVector(0)
        self.now += self.dt
        x, y, z = self.state[:3]
        if z > 0.3:
            gap = np.maximum(np.maximum(self.boxes[:, 0, :2] - (x, y),
                                        (x, y) - self.boxes[:, 1, :2]), 0)
            self.closest = min(self.closest, float(np.hypot(*gap.T).min()))
        if p.getContactPoints(bodyA=self.env.DRONE_IDS[0],
                              physicsClientId=self.client):
            if z > 0.2:
                self.touched += 1
        self.up |= z > FALLEN_HEIGHT + 0.2
        if self.up and (z < FALLEN_HEIGHT or max(abs(self.state[7]),
                                                 abs(self.state[8])) > FALLEN_TILT):
            self.fallen = True

    def measure(self):
        x, y, z, yaw, pitch, roll = self.pose()
        cy, sy, cp, sp, cr, sr = (math.cos(yaw), math.sin(yaw),
                                  math.cos(pitch), math.sin(pitch),
                                  math.cos(roll), math.sin(roll))
        turn = (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
                @ np.array([[cp, 0, -sp], [0, 1, 0], [sp, 0, cp]])
                @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))
        nose = np.array([x, y, z]) + turn @ [TOF_X, 0, 0]
        d = self.rays @ turn.T
        start = nose + 0.12 * d
        hits = p.rayTestBatch(start.tolist(), (nose + 5.0 * d).tolist(),
                              physicsClientId=self.client)
        frac = np.array([h[2] if h[0] >= 0 else 1.0 for h in hits])
        r = 0.12 + frac * (5.0 - 0.12)
        r = r + self.rng.normal(0, TOF_NOISE, len(r))
        r = np.where((frac < 1.0) & (r > 0.1) & (r < 5), r, np.inf)
        return r.reshape(len(EL), len(AZ))

    def close(self):
        self.env.close()


class BulletScanner:
    """The parts of scanner.py that fly.py uses, over BulletWorld."""

    def __init__(self, sim):
        self.sim = sim
        self.SPAWN_X, self.SPAWN_Y = sim.world.start
        self.GROUND_OFFSET = GROUND_OFFSET
        self.origin_pos = {"n": 0.0, "e": 0.0, "d": 0.0}
        self.current_pos = dict(self.origin_pos)
        self.current_yaw = {"deg": 90.0}
        self.current_motion = {"speed": 0.0}
        self.sim_now = {"s": 0.0}
        self.history = deque(maxlen=200)
        self.read()

    def ned_to_gazebo(self, n, e, d):
        return e + self.SPAWN_X, n + self.SPAWN_Y, -d + self.GROUND_OFFSET

    def read(self):
        x, y, z, yaw, _, _ = self.sim.pose()
        n, e, d = y - self.SPAWN_Y, x - self.SPAWN_X, -(z - GROUND_OFFSET)
        self.current_pos.update(n=float(n), e=float(e), d=float(d))
        self.current_yaw["deg"] = 90 - math.degrees(yaw)
        self.current_motion["speed"] = float(np.linalg.norm(
            self.sim.state[10:13]))
        self.sim_now["s"] = self.sim.now
        self.history.append((self.sim.now, n, e, d,
                             self.current_yaw["deg"]))

    def setpoint(self, n, e, d, yaw_deg):
        x, y, z = self.ned_to_gazebo(n, e, d)
        self.sim.target = np.array([x, y, z, math.radians(90 - yaw_deg)])

    def pose_at(self, when):
        return min(self.history, key=lambda h: abs(h[0] - when))[1:]


class BulletPilot(Pilot):
    """Pilot.run's loop body, called once a control step instead of awaited."""

    def tick(self, dt):
        s = self.s
        goal_down = s.origin_pos["d"] - (HEIGHT - s.GROUND_OFFSET)
        self.down += float(np.clip(goal_down - self.down, -.4 * dt, .4 * dt))
        from explorer import YAW_RATE
        self.yaw += float(np.clip(wrap(self.yaw_goal - self.yaw),
                                  -YAW_RATE * dt, YAW_RATE * dt))
        self.advance(dt)
        n = s.origin_pos["n"] + self.y - s.SPAWN_Y
        e = s.origin_pos["e"] + self.x - s.SPAWN_X
        s.setpoint(n, e, self.down, 90 - math.degrees(self.yaw))


class Vehicle:
    """BulletWorld with the scanner, pilot and message queue fly.py expects."""

    def __init__(self, world, rng, gui=False, fill=1.0):
        self.sim = BulletWorld(world, rng, gui, fill)
        self.scanner = BulletScanner(self.sim)
        self.pilot = BulletPilot(self.scanner, None)
        self.messages = deque(maxlen=200)
        self.attitudes = Attitudes()

    def step(self):
        self.pilot.tick(self.sim.dt)
        self.sim.step()
        self.scanner.read()
        _, _, _, _, pitch, roll = self.sim.pose()
        self.attitudes.rows.append((self.sim.now, pitch, roll))
        if self.sim.now >= self.sim.next_tof:
            self.sim.next_tof += 1.0 / TOF_HZ
            self.messages.append((self.sim.now, self.sim.measure(), AZ, EL))

    def take_off(self):
        while self.scanner.current_pos["d"] > -(HEIGHT - GROUND_OFFSET - 0.08):
            self.step()
            if self.sim.now > 30:
                raise RuntimeError("did not take off")


class BulletExplorer(GazeboExplorer):
    """GazeboExplorer, stepping the simulator itself while it waits."""

    def __init__(self, world, vehicle):
        self.vehicle = vehicle
        super().__init__(world, vehicle.scanner, vehicle.pilot,
                         vehicle.messages, vehicle.attitudes)

    def wait(self, finished, limit):
        start = self.clock()
        while not finished():
            if self.clock() - start > limit:
                return False
            self.vehicle.step()
            if self.vehicle.sim.fallen:
                raise Fallen(f"at {self.vehicle.sim.now:.1f} s")
            self.look()
        return True


def explore(world, choose, seed=0, gui=False, fill=1.0, quiet=True):
    """One exploration; returns the explorer and the vehicle."""
    rng = np.random.default_rng(seed)
    vehicle = Vehicle(world, rng, gui, fill)
    vehicle.take_off()
    with contextlib.redirect_stdout(io.StringIO() if quiet else sys.stdout):
        e = BulletExplorer(world, vehicle)
        while not e.done:
            e.go(choose(e))
    return e, vehicle


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("rule", nargs="?", default="cheapest",
                        help=f"{', '.join(RULES)}, or a policy file")
    parser.add_argument("--world", default="project")
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--out", help="write every turn and run here")
    args = parser.parse_args()
    if args.rule in RULES:
        choose = RULES[args.rule]
    else:
        from stable_baselines3 import PPO
        from learn import learned
        choose = learned(PPO.load(args.rule, device="cpu"))
    world = (project_world() if args.world == "project"
             else random_world(np.random.default_rng(int(args.world))))
    wall = time.monotonic()
    e, vehicle = explore(world, choose, gui=args.gui, quiet=False)
    wall = time.monotonic() - wall
    out = {"rule": args.rule, "world": args.world,
           "explored_s": round(e.time, 1), "wall_s": round(wall, 1),
           "speedup": round(e.time / wall, 1), "flown_m": round(e.flown, 1),
           "finished": not e.frontiers, "stops": e.stops,
           "touched": vehicle.sim.touched,
           "closest_m": round(vehicle.sim.closest, 3),
           "seconds_spent": {k: round(v, 1) for k, v in e.spent.items()}}
    if args.world == "project":
        template = read_template()
        out["faces"] = score(e, to_layout(find_faces(e), template),
                             template)["face_error_m"]
    vehicle.sim.close()
    print(json.dumps(out))
    if args.out:
        with open(args.out, "w", encoding="utf-8") as handle:
            json.dump({**out, "turns": e.turns, "runs": e.runs}, handle)
    return 0


if __name__ == "__main__":
    sys.exit(main())
