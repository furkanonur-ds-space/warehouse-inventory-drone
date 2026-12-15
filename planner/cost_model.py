"""
What a route costs and what it risks, worked out without flying it.

A scan in Gazebo takes a quarter of an hour, so a planner that has to try
thousands of routes needs an answer in microseconds. This module gives two
numbers for any route:

    mission time     simulated seconds from take-off to the end of the last pass
    expected misses  how many labels are expected to go unread

A route is an order of passes and a speed for each. A pass is one lane flown
once at one shelf level. Direction is not a choice: the vehicle starts the next
pass from the end of the rack it is already at, so no empty leg is ever flown.

The lanes, altitudes and camera distances come from scanner/route.py, which
reads them from layout.json. Nothing about this warehouse is written here.

CALIBRATED marks a number measured from a flight. See calibrate.py, which
measures them again from a newer one.
"""

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                os.pardir, "scanner"))
import route  # noqa: E402
from flight import CLIMB_SPEED, CRUISE_SPEED  # noqa: E402

# --- CALIBRATED --------------------------------------------------------
# Every second here is a second of the simulated clock, which is the vehicle's.
# The simulator runs slower than the wall, and how much slower depends on the
# computer, so a wall-clock figure would not hold on another one.
#
# What a leg takes on top of length / speed: speeding up, braking, settling and
# the 1.5 s hold. Medians from calibrate.py over three flights of 13 December
# 2026, the second one leg short of its end. A pass has one for each speed
# flown and is read between them; it stops growing at 1.6 m/s, so the straight
# line used before was 12 s too slow on the first route flown at 2.8 m/s.
PASS_OVERHEAD_S = {1.0: 3.42, 1.6: 4.54, 2.2: 4.60, 2.8: 4.30}
SIDE_OVERHEAD_S = 2.97             # across to another aisle, at CRUISE_SPEED
CLIMB_OVERHEAD_S = 0.98            # at CLIMB_SPEED
TAKEOFF_S = 12.5                 # take-off and the hover before the mission
HOVER_Z = 1.48

# Simulated time between two frames: median and spread. From the stamps on the
# frames of 14 November 2026, 48 to 52 ms ahead and 80 to 84 ms behind.
HIRES_GAP_S = (0.050, 0.002)
REAR_GAP_S = (0.084, 0.002)

# --- LIMITS ON A DECISION ----------------------------------------------
# Above about 2.9 m/s PX4 itself holds the vehicle back (MPC_XY_VEL_MAX), so a
# faster plan would not be flown. The simulated cameras have no motion blur,
# which a real one does: the fast end holds for the simulation only.
SPEED_MIN, SPEED_MAX = 0.4, 2.8


def _norm_pdf(x):
    return np.exp(-0.5 * x * x) / math.sqrt(2 * math.pi)


_erf = np.vectorize(math.erf, otypes=[float])


def miss_probability(window_s, gap):
    """
    Chance that no frame lands while a label is in view.

    Frames arrive at intervals that vary around gap[0] by gap[1]. A label seen
    for window_s is missed when the interval covering it is longer than that,
    which is E[max(G - w, 0)] / E[G] for a label at a random moment.
    """
    mean, spread = gap
    a = (mean - np.asarray(window_s, float)) / spread
    tail = spread * _norm_pdf(a) + (mean - window_s) * 0.5 * (
        1 + _erf(a / math.sqrt(2)))
    return np.clip(tail / mean, 0.0, 1.0)


def visible_width(hfov_deg, depth):
    """Metres of travel over which a whole label stays in the usable frame."""
    full = 2 * depth * math.tan(math.radians(hfov_deg) / 2) * route.USABLE_FRAME
    return max(0.0, full - route.CODE_SIZE_M)


def pass_overhead(speed):
    """Seconds a pass takes on top of its length over its speed."""
    return np.interp(speed, list(PASS_OVERHEAD_S),
                     list(PASS_OVERHEAD_S.values()))


class CostModel:
    """Mission time and expected misses for one warehouse."""

    def __init__(self, labels_per_face_level=18):
        legs = route.build_route()
        starts = legs[::2]
        self.n = len(starts)
        self.x = np.array([p[0] for p in starts])
        self.z = np.array([p[2] for p in starts])
        self.yaw = [p[3] for p in starts]
        self.length = abs(route.Y_NORTH - route.Y_SOUTH)
        self.labels = labels_per_face_level

        # Width of view per pass and camera; zero where there is no rear face.
        off = route.CODE_PLANE_OFFSET_M
        self.hires_w = np.array([visible_width(
            route.CAMERA_HFOV_DEG, p[4] - route.HIRES_MOUNT_X + off)
            for p in starts])
        self.rear_w = np.array([0.0 if p[5] is None else visible_width(
            route.TRACKING_HFOV_DEG, p[5] + route.REAR_MOUNT_X + off)
            for p in starts])

        dx = np.abs(self.x[:, None] - self.x[None, :])
        dz = np.abs(self.z[:, None] - self.z[None, :])
        self.move = self._move(dx, dz)
        self.first = TAKEOFF_S + self._move(
            np.abs(self.x - route.SPAWN_X), np.abs(self.z - HOVER_Z))

    @staticmethod
    def _move(dx, dz):
        """
        One leg between two passes. Both axes move together and neither goes
        faster than its own limit, so the slower of the two sets the time.
        """
        travel = np.maximum(dx / CRUISE_SPEED, dz / CLIMB_SPEED)
        sideways = dx > dz
        return travel + np.where(sideways, SIDE_OVERHEAD_S,
                                 CLIMB_OVERHEAD_S)

    def time(self, order, speed):
        """Seconds to the end of the last pass."""
        order = np.asarray(order)
        speed = np.asarray(speed, float)
        passes = np.sum(self.length / speed + pass_overhead(speed))
        return float(self.first[order[0]] + passes
                     + np.sum(self.move[order[:-1], order[1:]]))

    def miss_by_pass(self, speed, hires):
        """Chance of missing one label on each pass, for one camera."""
        width = self.hires_w if hires else self.rear_w
        gap = HIRES_GAP_S if hires else REAR_GAP_S
        return np.where(width > 0, miss_probability(
            width / np.asarray(speed, float), gap), 0.0)

    def frames(self, speed, hires):
        """Frames a label is whole in on each pass, for one camera."""
        width = self.hires_w if hires else self.rear_w
        return width / np.asarray(speed, float) / (
            HIRES_GAP_S if hires else REAR_GAP_S)[0]

    def misses(self, speed):
        """Expected unread labels. speed is indexed by pass, not by position."""
        return float(self.labels * np.sum(self.miss_by_pass(speed, True)
                                          + self.miss_by_pass(speed, False)))

    def decode(self, genes):
        """
        A vector of 2n numbers in [0, 1] as a route.

        The first n are sort keys: the pass with the smallest key is flown
        first. The rest are speeds. Any vector is a valid route, which lets an
        algorithm built for real numbers work on an order.
        """
        genes = np.asarray(genes)
        order = np.argsort(genes[:self.n], kind="stable")
        speed = SPEED_MIN + genes[self.n:] * (SPEED_MAX - SPEED_MIN)
        return order, speed

    def evaluate(self, genes):
        order, speed = self.decode(genes)
        return self.time(order, speed), self.misses(speed)

    def baseline(self):
        """Today's route: passes as build_route lists them, all at 1 m/s."""
        return np.arange(self.n), np.full(self.n, CRUISE_SPEED)

    def best_order(self):
        """The order with the least moving between passes, exactly (Held-Karp)."""
        n = self.n
        full = 1 << n
        cost = np.full((full, n), np.inf)
        back = np.full((full, n), -1)
        for i in range(n):
            cost[1 << i, i] = self.first[i]
        for mask in range(full):
            for last in range(n):
                here = cost[mask, last]
                if not np.isfinite(here):
                    continue
                for nxt in range(n):
                    if mask >> nxt & 1:
                        continue
                    total = here + self.move[last, nxt]
                    if total < cost[mask | 1 << nxt, nxt]:
                        cost[mask | 1 << nxt, nxt] = total
                        back[mask | 1 << nxt, nxt] = last
        mask, last = full - 1, int(np.argmin(cost[full - 1]))
        order = []
        while last >= 0:
            order.append(last)
            mask, last = mask ^ (1 << last), int(back[mask, last])
        return np.array(order[::-1])
