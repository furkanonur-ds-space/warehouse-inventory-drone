"""
A vehicle that starts with an empty map and fills it.

It repeats three steps: list the places where known floor meets the unknown,
choose one, and fly there over floor it has already seen, looking ahead as it
goes. Only the choice is a decision. The flying is the same whoever chooses,
and it never leaves the known floor, so a bad choice costs time and not a
collision.

`nearest` is the rule the learned choice has to beat.
"""

import ctypes
import os
import subprocess

import cv2
import numpy as np
from scipy import ndimage

from world import CELL, HERE

# --- THE VEHICLE -------------------------------------------------------
TOF_FOV = np.radians(106.0)
TOF_RAYS = 32
TOF_RANGE = 5.0
TOF_NOISE = 0.01
HEIGHT = 0.80                     # flown at, metres above the floor
# A rack seen from its end is only the edge of its lowest deck, 2 cm thick, and
# rays pass over it. So floor counts as seen only as far out as a ray came down
# through the height of that deck and met nothing, and only while such rays land
# less than GAP apart: further out the corner of a rack fits between two of
# them. Shelf levels are given. 96 rows here; the real sensor has 180.
DECK, GAP = 0.50, 0.25
ROWS = np.linspace(-0.7505, 0.7505, 96)
RINGS = (HEIGHT - DECK) / np.tan(-ROWS[ROWS < 0])
RINGS = RINGS[:1 + np.argmax(np.diff(RINGS) > GAP)]
SPEED = 1.0                       # m/s
YAW_RATE = np.radians(30.0)
# What a stretch flown without stopping costs beyond length / SPEED: speeding
# up, slowing down and settling on the goal, and a little more for each bend
# of over 20 degrees. Fitted to 352 runs and 563 turns of fly.py's pilot in
# test_fly.py (13 Dec): 1.05 s/m, 0.24 s a bend, 1.86 s a run; turns 29.8
# deg/s and nothing more. Without these a flight took 600 s here and 1000 s
# there. To be checked against Gazebo.
RUN_S, BEND_S = 1.86, 0.24
LOOK_EVERY = 0.25                 # metres between looks on the way
# Distance kept between the body's centre and anything solid. The propellers
# reach 0.126 m; the narrowest aisle leaves 0.25 m to each side. At 0.17 the
# sensor's noise closed that aisle in 4 flights of 24; at 0.15 in none.
CLEARANCE = 0.15
# Nearer to anything solid than this a path costs up to four times as much, so
# it runs down the middle of an aisle instead of along the rack.
COMFORT = 0.45

# Cells. Across the 0.50 m aisle, with CLEARANCE off each side, only four to six
# are left; at ten that aisle was taken for a speck and skipped.
MIN_FRONTIER = 4
MAX_TIME = 1500.0
# Where a frontier is looked at from: the cheapest cell within GOAL_SHIFT cells
# beyond the nearest one that sees it, a cell nearer than GOAL_ROOM metres to
# anything solid costing 10 m a metre short. 0.30 and 0 until 14 Dec.
GOAL_ROOM = 0.30
GOAL_SHIFT = 0

_SRC = os.path.join(HERE, "kernel.c")
_LIB = os.path.join(HERE, "build", "kernel.so")


def _load():
    if (not os.path.exists(_LIB)
            or os.path.getmtime(_LIB) < os.path.getmtime(_SRC)):
        os.makedirs(os.path.dirname(_LIB), exist_ok=True)
        temporary = f"{_LIB}.{os.getpid()}"
        subprocess.run(["gcc", "-O3", "-shared", "-fPIC", "-o", temporary,
                        _SRC, "-lm"], check=True)
        os.replace(temporary, _LIB)
    lib = ctypes.CDLL(_LIB)
    u8 = np.ctypeslib.ndpointer(np.uint8, flags="C")
    u2 = np.ctypeslib.ndpointer(np.uint16, flags="C")
    f8 = np.ctypeslib.ndpointer(np.float64, flags="C")
    f4 = np.ctypeslib.ndpointer(np.float32, flags="C")
    i4 = np.ctypeslib.ndpointer(np.int32, flags="C")
    i, d = ctypes.c_int, ctypes.c_double
    lib.sense.argtypes = [u8, i, i, d, d, d, f8, i, d, f8]
    lib.sense.restype = None
    lib.integrate.argtypes = [u8, u2, u2, i, i, d, d, d, f8, f8, f8, i, d]
    lib.integrate.restype = None
    lib.distances.argtypes = [u8, f4, i, i, d, i, f4, i4]
    return lib


KERNEL = _load()
FAN = np.linspace(-TOF_FOV / 2, TOF_FOV / 2, TOF_RAYS)
EIGHT = np.ones((3, 3), bool)
_r = int(np.ceil(CLEARANCE / CELL))
_yy, _xx = np.mgrid[-_r:_r + 1, -_r:_r + 1]
DISC = (np.hypot(_xx, _yy) * CELL <= CLEARANCE).astype(np.uint8)
cv2.setNumThreads(1)              # training runs a process a core
LOOK_FROM = _r + 1                # cells between the unknown and the vehicle


def grow(mask, shape):
    return cv2.dilate(mask.astype(np.uint8), shape) > 0


def clear_to(ranges):
    """The farthest ring short of each range."""
    ring = np.searchsorted(RINGS, ranges, side="right") - 1
    return np.where(ring < 0, 0.0, RINGS[ring])


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


class Explorer:
    """One exploration flight. Positions are metres from the grid's corner."""

    def __init__(self, world, rng):
        self.world, self.rng = world, rng
        self.h, self.w = world.solid.shape
        self.map = np.zeros((self.h, self.w), np.uint8)
        self.given_up = np.zeros((self.h, self.w), bool)
        self.hit_count = np.zeros((self.h, self.w), np.uint16)
        self.pass_count = np.zeros((self.h, self.w), np.uint16)
        # The edge of the area to take stock of is given, so it is not floor
        # waiting to be discovered.
        self.map[[0, -1], :] = 2
        self.map[:, [0, -1]] = 2
        self.hit_count[self.map == 2] = 60000
        self.x, self.y = world.to_grid(*world.start)
        self.yaw = np.pi / 2
        self.time = self.flown = 0.0
        self.hits = []                # (x, y, dx, dy) of every return
        self.track = [(self.x, self.y)]
        # The vehicle is standing on floor, so that much is known.
        yy, xx = np.ogrid[:self.h, :self.w]
        near = np.hypot((xx + .5) * CELL - self.x,
                        (yy + .5) * CELL - self.y) < 0.4
        self.map[near & (self.map == 0)] = 1
        for _ in range(4):            # look round once before choosing
            self.turn(self.yaw + np.pi / 2)
        self.look_for_frontiers()

    # -- moving and looking ---------------------------------------------
    def look(self):
        angles = self.yaw + FAN
        ranges = np.empty(TOF_RAYS)
        KERNEL.sense(self.world.solid, self.w, self.h, CELL, self.x, self.y,
                     angles, TOF_RAYS, TOF_RANGE, ranges)
        hit = ranges < TOF_RANGE
        ranges[hit] = np.maximum(0.05, ranges[hit] + self.rng.normal(
            0, TOF_NOISE, hit.sum()))
        KERNEL.integrate(self.map, self.hit_count, self.pass_count,
                         self.w, self.h, CELL, self.x, self.y, angles, ranges,
                         clear_to(ranges), TOF_RAYS, TOF_RANGE)
        c, s = np.cos(angles[hit]), np.sin(angles[hit])
        self.hits.append(np.column_stack([
            self.x + ranges[hit] * c, self.y + ranges[hit] * s, c, s]))

    def turn(self, yaw):
        """Turn on the spot, looking every quarter of the way."""
        change = wrap(yaw - self.yaw)
        steps = max(1, int(np.ceil(abs(change) / (TOF_FOV / 2))))
        for _ in range(steps):
            self.yaw = wrap(self.yaw + change / steps)
            self.look()
        self.time += abs(change) / YAW_RATE

    def follow(self, cells):
        """Fly a list of cells, nose first, looking as it goes."""
        points = np.column_stack([(cells % self.w + .5) * CELL,
                                  (cells // self.w + .5) * CELL])
        stride = max(1, int(LOOK_EVERY / CELL))
        points = np.vstack([points[stride::stride], points[-1:]])
        moving = False
        for px, py in points:
            leg = float(np.hypot(px - self.x, py - self.y))
            if leg < 1e-6:
                continue
            heading = np.arctan2(py - self.y, px - self.x)
            bend = abs(wrap(heading - self.yaw))
            if bend > np.radians(50) or not moving:
                if bend > np.radians(50):
                    self.turn(heading)
                self.time += RUN_S
                moving = True
            else:
                if bend > 0.35:
                    self.time += BEND_S
                self.yaw = heading
            self.x, self.y = px, py
            self.time += leg / SPEED
            self.flown += leg
            self.track.append((px, py))
            self.look()

    # -- what there is to choose from -------------------------------------
    def floor(self):
        """
        Known floor, with the gaps between two rays filled. The rays are 0.2 m
        apart at 3.5 m, and the specks they leave closed the 0.50 m aisle. No
        rack fits in such a gap with floor on both sides of it.
        """
        closed = cv2.morphologyEx((self.map == 1).astype(np.uint8),
                                  cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        return (closed > 0) & (self.map != 2)

    def open_cells(self):
        """
        Where the vehicle fits with nothing but known floor under all of it.
        The unknown counts as solid here: a rack corner not seen yet is one.
        """
        blocked = grow(~self.floor(), DISC)
        return (~blocked).astype(np.uint8)

    def look_for_frontiers(self):
        """Groups of floor cells that touch the unknown and can be flown to."""
        open_ = self.open_cells()
        here = int(self.y / CELL) * self.w + int(self.x / CELL)
        if not open_.flat[here]:
            # Noise can close the cell it stands in; use the nearest open one.
            j, i = np.nonzero(open_)
            near = np.argmin(np.hypot((i + .5) * CELL - self.x,
                                      (j + .5) * CELL - self.y))
            here = int(j[near] * self.w + i[near])
        self.dist = np.empty((self.h, self.w), np.float32)
        self.back = np.empty((self.h, self.w), np.int32)
        room = cv2.distanceTransform((self.map != 2).astype(np.uint8),
                                     cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * CELL
        cost = 1 + 3 * np.clip((COMFORT - room) / (COMFORT - CLEARANCE), 0, 1)
        if KERNEL.distances(open_, cost.astype(np.float32), self.w, self.h, CELL, here, self.dist,
                            self.back):
            raise MemoryError
        floor = self.floor()
        unknown = (self.map == 0) & ~floor
        # Floor beside the unknown, unless a rack is why it is out of reach.
        edge = (floor & ~self.given_up
                & grow(unknown, EIGHT.astype(np.uint8))
                & ~grow(self.map == 2, DISC))
        # The vehicle stops short of it, so each such cell is as far as the
        # nearest place to look at it from.
        # Not right beside a rack if a little further there is room.
        far = np.where(self.dist >= 0, self.dist
                       + 10 * np.clip(GOAL_ROOM - room, 0, None), np.inf)
        reach_of = ndimage.minimum_filter(far, 2 * LOOK_FROM + 1)
        edge &= np.isfinite(reach_of)
        pick = LOOK_FROM + GOAL_SHIFT
        label, count = ndimage.label(edge, EIGHT)
        self.frontiers = []
        if not count:
            return
        size = np.bincount(label.ravel())
        where = np.argsort(label.ravel(), kind="stable")
        bounds = np.cumsum(size)
        for k in range(1, count + 1):
            if size[k] < MIN_FRONTIER:
                continue
            cells = where[bounds[k - 1]:bounds[k]]
            reach = reach_of.ravel()[cells]
            j, i = divmod(int(cells[np.argmin(reach)]), self.w)
            j0, i0 = max(0, j - pick), max(0, i - pick)
            window = far[j0:j + pick + 1, i0:i + pick + 1]
            dj, di = np.unravel_index(np.argmin(window), window.shape)
            goal = int((j0 + dj) * self.w + i0 + di)
            jj, ii = np.divmod(cells, self.w)
            cx, cy = (ii.mean() + .5) * CELL, (jj.mean() + .5) * CELL
            gj, gi = divmod(goal, self.w)
            r = int(1.5 / CELL)
            patch = unknown[max(0, gj - r):gj + r + 1,
                            max(0, gi - r):gi + r + 1]
            self.frontiers.append({
                "goal": goal, "distance": float(self.dist.flat[goal]),
                "size": size[k] * CELL, "x": cx, "y": cy,
                "gain": float(patch.mean())})

    def go(self, frontier):
        """Fly to a frontier and look into the unknown beyond it."""
        before = self.time
        known = np.count_nonzero(self.map)
        path, cell = [], frontier["goal"]
        while cell >= 0:
            path.append(cell)
            cell = self.back.flat[cell]
        self.follow(np.array(path[::-1]))
        # Turn towards the unknown nearby, which is what it came for.
        j, i = int(self.y / CELL), int(self.x / CELL)
        r = int(1.0 / CELL)
        jj, ii = np.nonzero(self.map[max(0, j - r):j + r + 1,
                                     max(0, i - r):i + r + 1] == 0)
        if len(jj):
            dy = jj.mean() + max(0, j - r) - j
            dx = ii.mean() + max(0, i - r) - i
            self.turn(np.arctan2(dy, dx))
        # A goal that taught nothing would be chosen for ever.
        if np.count_nonzero(self.map) == known:
            jj, ii = np.ogrid[:self.h, :self.w]
            close = np.hypot(jj - j, ii - i) * CELL < 0.3
            self.given_up |= close
        self.look_for_frontiers()
        return self.time - before

    @property
    def done(self):
        return not self.frontiers or self.time >= MAX_TIME

    def faces_seen(self):
        """Share of the true shelf faces' length that has been mapped."""
        seen = total = 0
        for x, low, high, side in self.world.faces:
            gx, _ = self.world.to_grid(x, 0)
            a = round((low - self.world.origin[1]) / CELL)
            b = round((high - self.world.origin[1]) / CELL)
            i = round(gx / CELL)
            column = self.map[a:b, i - 2:i + 2] == 2
            seen += column.any(axis=1).sum()
            total += b - a
        return seen / total


def nearest(explorer):
    return min(explorer.frontiers, key=lambda f: f["distance"])


def cheapest(explorer):
    """
    The least time to reach, turning included. A quarter turn costs as much
    as three metres of flight, so this is the stronger of the simple rules.
    """
    def seconds(f):
        bearing = np.arctan2(f["y"] - explorer.y, f["x"] - explorer.x)
        return (f["distance"] / SPEED
                + abs(wrap(bearing - explorer.yaw)) / YAW_RATE)
    return min(explorer.frontiers, key=seconds)


def best_value(explorer):
    """Unknown floor per second of getting there."""
    return max(explorer.frontiers,
               key=lambda f: f["gain"] / (f["distance"] + 1.0))


RULES = {"nearest": nearest, "cheapest": cheapest, "value": best_value}


def explore(world, choose, seed=0):
    explorer = Explorer(world, np.random.default_rng(seed))
    while not explorer.done:
        explorer.go(choose(explorer))
    return explorer
