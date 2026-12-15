#!/usr/bin/env python3
"""The planner's arithmetic. No simulator."""

import itertools
import os
import sys
import tempfile

import numpy as np

import plan_file
from cost_model import (CLIMB_SPEED, HIRES_GAP_S, CostModel, miss_probability,
                        route)

failed = 0


def case(name, ok):
    global failed
    failed += not ok
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}")


m = CostModel()
order, speed = m.baseline()

case("a pass per lane and level, 432 labels",
     m.n * 2 * m.labels == 432)
case("a slower flight misses no more",
     m.misses(speed * 0.5) <= m.misses(speed) <= m.misses(speed * 2))
case("a label never in view is always missed",
     abs(float(miss_probability(0.0, HIRES_GAP_S)) - 1) < 1e-3)

# The miss formula against frames actually laid down at random intervals.
rng = np.random.default_rng(1)
gaps = rng.normal(*HIRES_GAP_S, 400000)
frames = np.cumsum(gaps)
look = np.sort(rng.uniform(1, frames[-1] - 1, 200000))
window = 0.12
nxt = frames[np.searchsorted(frames, look)]
case("miss formula agrees with simulated frames",
     abs(np.mean(nxt > look + window)
         - float(miss_probability(window, HIRES_GAP_S))) < 0.005)

# The exact order, against every order of a smaller problem.
small = CostModel()
small.n = 6
small.first = small.first[:6]
small.move = small.move[:6, :6]
small.x, small.z = small.x[:6], small.z[:6]
ones = np.ones(6)
brute = min(small.time(p, ones) for p in itertools.permutations(range(6)))
case("exact order matches trying them all",
     abs(small.time(small.best_order(), ones) - brute) < 1e-9)

genes = rng.random(2 * m.n)
o, v = m.decode(genes)
case("any genes give every pass once", sorted(o) == list(range(m.n)))

# The plan file: today's route comes out as build_route() gives it.
way = plan_file.waypoints(m, order, speed)
case("baseline plan is build_route()",
     [(p["x"], p["y"], p["z"], p["yaw"], p["hires_depth"], p["rear_depth"])
      for p in way] == route.build_route())
way = plan_file.waypoints(m, o, v)
climb = 0.0
for a, b in zip(way[1::2], way[2::2]):
    length = np.hypot(b["x"] - a["x"], b["z"] - a["z"])
    climb = max(climb, abs(b["z"] - a["z"]) / (length / b["speed"]))
    if a["y"] != b["y"]:
        climb = 99
case("no move climbs too fast or through a rack",
     climb <= CLIMB_SPEED + 1e-3)

used = np.array([plan_file.sweep_speeds(m, f) for f in range(4)])
case("the sweep flies every pass at four speeds",
     all(len(set(used[:, i])) == 4 for i in range(m.n)))

# The scanner reads back what was written.
with tempfile.TemporaryDirectory() as folder:
    path = os.path.join(folder, "plan.json")
    plan_file.write(path, m, o, v)
    os.environ["ROUTE_PLAN"] = path
    import scanner
    legs, speeds = scanner.load_route()
    case("scanner loads the plan", len(legs) == len(speeds) == 2 * m.n
         and speeds[1] == round(float(v[o[0]]), 4))
    scanner.ROUTE_PLAN = ""
    legs, speeds = scanner.load_route()
    case("without a plan the scan is unchanged",
         legs == route.build_route() and set(speeds) == {None})

print("  all passed" if not failed else f"  {failed} FAILED")
sys.exit(bool(failed))
