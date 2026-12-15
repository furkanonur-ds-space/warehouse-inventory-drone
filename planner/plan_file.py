"""
Write a route as a file the scanner can fly.

    ROUTE_PLAN=/path/plan.json bash scripts/scan_logged.sh

    python3 planner/plan_file.py --sweep out/sweep

writes the speed sweep: four flights that between them fly every aisle at four
speeds, one flight per speed and level shift. They measure how the overhead of
a leg and the number of frames per label change with speed, which is what the
cost model does not know yet.
"""

import argparse
import json
import os

import numpy as np

from cost_model import CLIMB_SPEED, CRUISE_SPEED, CostModel, route

SWEEP = (1.0, 1.6, 2.2, 2.8)


def waypoints(model, order, speed):
    """
    The route as waypoints. speed is indexed by pass.

    A move between passes is one straight leg. Its speed is set so that the
    climb part of it never exceeds CLIMB_SPEED, the limit the camera needs.
    """
    start = {i: p for i, p in enumerate(route.build_route()[::2])}
    out, here, end = [], None, route.Y_SOUTH
    for i in order:
        x, _, z, yaw, hires, rear = start[int(i)]
        common = {"z": z, "yaw": yaw, "hires_depth": hires,
                  "rear_depth": rear, "pass": int(i)}
        if here is None:
            here = (route.SPAWN_X, 1.5)
        dx, dz = abs(x - here[0]), abs(z - here[1])
        seconds = max(dx / CRUISE_SPEED, dz / CLIMB_SPEED)
        length = float(np.hypot(dx, dz))
        out.append({"x": x, "y": end, "speed": round(
            length / seconds if seconds else CRUISE_SPEED, 4), **common})
        end = route.Y_NORTH if end == route.Y_SOUTH else route.Y_SOUTH
        out.append({"x": x, "y": end, "speed": round(float(speed[i]), 4),
                    **common})
        here = (x, z)
    return out


def write(path, model, order, speed, note=""):
    plan = {"note": note, "predicted_time_s": round(model.time(order, speed), 1),
            "expected_misses": round(model.misses(speed), 2),
            "waypoints": waypoints(model, order, speed)}
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(plan, handle, indent=1)
    return plan


def sweep_speeds(model, flight):
    """Speed of each pass: every aisle changes speed with level and flight."""
    speed = np.empty(model.n)
    lanes = list(dict.fromkeys(model.x.tolist()))
    for i in range(model.n):
        level = int(np.argsort(np.argsort(
            model.z[model.x == model.x[i]]))[np.nonzero(
                np.nonzero(model.x == model.x[i])[0] == i)[0][0]])
        speed[i] = SWEEP[(lanes.index(model.x[i]) + level + flight) % 4]
    return speed


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sweep", required=True)
    args = parser.parse_args()
    model = CostModel()
    order, _ = model.baseline()
    for flight in range(4):
        speed = sweep_speeds(model, flight)
        path = os.path.join(args.sweep, f"sweep_{flight + 1}.json")
        plan = write(path, model, order, speed, "speed sweep")
        print(path, plan["predicted_time_s"], "s", speed.tolist())


if __name__ == "__main__":
    main()
