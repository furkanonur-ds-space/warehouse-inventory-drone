"""
The flown routes side by side: labels, filing errors, time against the model.

    python3 planner/batch_report.py ~/bitirme/ucuslar nsga-ii moead cmopso moea-2de

Reads FOLDER/ROUTE/N/ as toplu_ucus.sh leaves them. Each finished flight is
scored with report/validate_inventory.py (its report is written beside the
flight). Time is from leaving the first waypoint to leaving the last but one,
by the simulator's clock (calibrate.py's legs); the model's figure is
cost_model.py's constants applied to those same legs, not fitted to them.
"""

import json
import os
import subprocess
import sys

import numpy as np

import cost_model
from calibrate import predict, read_flight

HERE = os.path.dirname(os.path.abspath(__file__))
VALIDATE = os.path.join(HERE, "..", "report", "validate_inventory.py")


def score(folder):
    out = os.path.join(folder, "validation_report.json")
    if not os.path.exists(out):
        subprocess.run([sys.executable, VALIDATE,
                        "--inventory", os.path.join(folder,
                                                    "inventory_scanned.json"),
                        "--out", out,
                        "--offsets", os.path.join(folder,
                                                  "position_offsets.csv")],
                       check=True, stdout=subprocess.DEVNULL)
    with open(out, encoding="utf-8") as handle:
        return json.load(handle)


CONSTANTS = {("side", None): cost_model.SIDE_OVERHEAD_S,
             ("climb", None): cost_model.CLIMB_OVERHEAD_S,
             **{("pass", v): o for v, o in cost_model.PASS_OVERHEAD_S.items()}}


def flight(folder):
    nav_path = os.path.join(folder, "navigation_report.json")
    if not os.path.exists(nav_path):
        return None
    with open(nav_path, encoding="utf-8") as handle:
        nav = json.load(handle)
    plan, legs, rtf = read_flight(folder)
    v = score(folder)
    err = v.get("position_error", {})
    return {
        "seconds": sum(t for *_, t in legs),
        "model": predict(legs, CONSTANTS),
        "legs": len(legs), "legs_planned": len(plan) - 2,
        "detected": v["detected"],
        "wrong": v["wrong_shelf"] + v["wrong_level"] + v["wrong_bay"],
        "duplicates": v["duplicate_id"] + v["duplicate_spatial"],
        "position_p95": err.get("p95_m", err.get("p95")),
        "closest_m": nav["minimum_obstacle_distance_m"],
        "rtf": rtf,
    }


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    root, names = sys.argv[1], sys.argv[2:]
    print(f"{'route':10}{'flights':>8}{'model s':>9}{'flown s':>9}{'sd':>6}"
          f"{'error':>8}{'labels':>9}{'wrong':>6}{'dup':>5}{'p95 m':>7}"
          f"{'near m':>8}")
    for name in names:
        rows, cut = [], 0
        for n in sorted(os.listdir(os.path.join(root, name)), key=str):
            folder = os.path.join(root, name, n)
            if not n.isdigit():
                continue
            row = flight(folder)
            if row is None or row["legs"] < row["legs_planned"]:
                cut += 1
                continue
            rows.append(row)
        if not rows:
            print(f"{name:10}{'none':>8}")
            continue
        t = np.array([r["seconds"] for r in rows])
        model = np.mean([r["model"] for r in rows])
        p95 = [r["position_p95"] for r in rows if r["position_p95"]]
        print(f"{name:10}{len(rows):8d}{model:9.1f}{t.mean():9.1f}"
              f"{t.std(ddof=1) if len(t) > 1 else 0:6.1f}"
              f"{100 * (model / t.mean() - 1):+7.1f}%"
              f"{min(r['detected'] for r in rows):5d}-"
              f"{max(r['detected'] for r in rows):<3d}"
              f"{sum(r['wrong'] for r in rows):6d}"
              f"{sum(r['duplicates'] for r in rows):5d}"
              f"{max(p95) if p95 else float('nan'):7.3f}"
              f"{min(r['closest_m'] for r in rows):8.2f}"
              + (f"   ({cut} cut short)" if cut else ""))


if __name__ == "__main__":
    main()
