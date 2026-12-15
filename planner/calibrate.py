"""
Measure the cost model's constants from flights, and check it against them.

    python3 planner/calibrate.py ~/bitirme/ucuslar/sweep_*/1

Each folder holds one flight: plan.json, flight_log.csv and
navigation_report.json, as toplu_ucus.sh leaves them. Times are read from the
log's sim_s column, the simulator's clock.

A flight that was cut short gives the legs it finished, and no label counts:
navigation_report.json is only written at the end.

The overheads are fitted with one flight left out and the time is predicted
for that one, so the error printed is not the fit's own.
"""

import csv
import json
import os
import sys

import numpy as np

from cost_model import CostModel, route

NEAR_M = 0.15


def read_track(path):
    with open(path, encoding="utf-8") as handle:
        rows = [[float(r[k]) for k in ("sim_s", "x", "y", "z", "wall_ms")]
                for r in csv.DictReader(handle)]
    track = np.array(rows)
    if np.ptp(track[:, 0]) == 0:
        sys.exit(f"{path}: the simulator's clock was not recorded")
    return track


def leg_starts(track, way):
    """Simulated time at which the vehicle left each waypoint but the last."""
    starts, i = [], 0
    for a, b in zip(way[:-1], way[1:]):
        # Look along the axis the leg is longest on.
        axis = int(np.argmax(np.abs(np.subtract(b, a))))
        there = np.abs(track[i:, 1 + axis] - b[axis]) < 0.3
        if not there.any():
            break                 # the flight ended on this leg
        at = i + int(np.argmax(there))
        near = np.nonzero(np.abs(track[i:at, 1 + axis] - a[axis]) < NEAR_M)[0]
        starts.append(track[i + near[-1], 0])
        i = at
    return np.array(starts)


def read_flight(folder):
    """Every leg as (kind, speed, ideal seconds, seconds flown)."""
    with open(os.path.join(folder, "plan.json"), encoding="utf-8") as handle:
        plan = json.load(handle)["waypoints"]
    way = [(p["x"], p["y"], p["z"]) for p in plan]
    track = read_track(os.path.join(folder, "flight_log.csv"))
    starts = leg_starts(track, way)
    legs = []
    for k in range(len(starts) - 1):
        d = np.abs(np.subtract(way[k + 1], way[k]))
        speed = plan[k + 1]["speed"]
        kind = ("pass" if d[1] > max(d[0], d[2])
                else "climb" if d[2] > d[0] else "side")
        legs.append((kind, speed,
                     float(np.linalg.norm(d)) / speed,
                     starts[k + 1] - starts[k]))
    rtf = np.ptp(track[:, 0]) / (np.ptp(track[:, 4]) / 1000)
    return plan, legs, rtf


def fit(legs):
    """Median overhead of a climb, a move sideways, and a pass at each speed."""
    over = {}
    for kind, v, ideal, t in legs:
        over.setdefault((kind, round(v, 1) if kind == "pass" else None),
                        []).append(t - ideal)
    return {key: float(np.median(o)) for key, o in over.items()}


def predict(legs, over):
    speeds = sorted(v for kind, v in over if kind == "pass")
    passes = [over["pass", v] for v in speeds]
    return sum(ideal + (np.interp(v, speeds, passes) if kind == "pass"
                        else over[kind, None]) for kind, v, ideal, _ in legs)


def main():
    flights = {f: read_flight(f) for f in sys.argv[1:]}
    if not flights:
        sys.exit(__doc__)
    every = fit([leg for _, legs, _ in flights.values() for leg in legs])
    for (kind, v), seconds in sorted(every.items(), key=str):
        print(f"{kind:6}{f'{v} m/s' if v else '':8}{seconds:6.2f} s")
    print()

    for folder, (_, legs, rtf) in flights.items():
        others = [leg for f, (_, l, _) in flights.items() if f != folder
                  for leg in l]
        flown = sum(t for *_, t in legs)
        guess = predict(legs, fit(others or legs))
        print(f"{folder}: flown {flown:.1f} s, predicted {guess:.1f} s "
              f"({100 * (guess / flown - 1):+.1f} %), real time factor "
              f"{rtf:.2f}")

    # Labels: frames each was read in, against what the geometry gives.
    model = CostModel()
    table = {}
    for folder, (plan, _, _) in flights.items():
        if not os.path.exists(os.path.join(folder, "navigation_report.json")):
            print(f"{folder}: cut short, its labels are not counted")
            continue
        with open(os.path.join(folder, "navigation_report.json"),
                  encoding="utf-8") as handle:
            seen = json.load(handle)["sightings_by_label"]
        for p in plan[1::2]:
            i = p["pass"]
            level = 1 + int(np.sum(model.z[model.x == model.x[i]]
                                   < model.z[i]))
            near = sorted(route.AISLE_FACES, key=lambda f: abs(
                f["face_x"] - p["x"]))[:2]
            for face in near:
                hires = face["yaw_deg"] == p["yaw"]
                mine = [n for label, n in seen.items()
                        if label.split("|")[1] == face["name"]
                        and int(label.split("|")[3]) == level]
                table.setdefault((face["name"], hires, p["speed"]), []).append(
                    (i, model.labels - len(mine), mine))
    print("\nface camera  speed   frames: model  flown   missed: model  flown")
    for (name, hires, speed), rows in sorted(table.items()):
        i = rows[0][0]
        one = np.full(model.n, speed)
        frames = model.frames(one, hires)[i]
        miss = model.labels * len(rows) * model.miss_by_pass(one, hires)[i]
        counts = [n for _, _, mine in rows for n in mine]
        print(f"  {name}  {'hires' if hires else 'rear ':5} {speed:6.2f}"
              f"{frames:14.1f}{np.mean(counts) if counts else 0:7.1f}"
              f"{miss:16.1f}{sum(m for _, m, _ in rows):7d}")


if __name__ == "__main__":
    main()
