"""
pick_routes.py for a layout an exploration wrote: a flight with no map.

    WAREHOUSE_LAYOUT=~/bitirme/ucuslar/kesif/cheapest_yon_3/layout.json \
        python3 planner/pick_layout_routes.py OUTDIR [NSGA-II MOEA/D CMOPSO]

Each algorithm is run from seeds 0..RUNS-1 with compare.py's budget over the
layout route.py reads, and the run whose time is the median is written to
OUTDIR as a plan, as pick_routes.py does on the known map: the median, so that
what is flown is the algorithm and not the luck of one draw. Every run's time
is kept in OUTDIR/times.json.
"""

import json
import os
import sys

import numpy as np

from compare import FEW_MISSES, RouteProblem, run
from cost_model import CostModel, route
from plan_file import write

EVALUATIONS = 20000
RUNS = 30


def best_of(problem, x):
    raw = problem.raw(x)
    fine = np.nonzero(raw[:, 1] <= FEW_MISSES)[0]
    return fine[np.argmin(raw[fine, 0])], raw


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    out = sys.argv[1]
    names = sys.argv[2:] or ["NSGA-II", "MOEA/D", "CMOPSO"]
    os.makedirs(out, exist_ok=True)
    model = CostModel()
    problem = RouteProblem(model)
    table = {"layout": route.LAYOUT_PATH, "evaluations": EVALUATIONS,
             "algorithms": {}}
    for name in names:
        times = []
        for seed in range(RUNS):
            x, _ = run(name, problem, EVALUATIONS, seed)
            best, raw = best_of(problem, x)
            times.append(float(raw[best, 0]))
        seed = int(np.argsort(times)[len(times) // 2])
        x, _ = run(name, problem, EVALUATIONS, seed)
        best, raw = best_of(problem, x)
        order, speed = model.decode(x[best])
        path = os.path.join(out, name.lower().replace("/", "") + ".json")
        plan = write(path, model, order, speed,
                     f"{name}, seed {seed} (median of {RUNS}), "
                     f"layout {route.LAYOUT_PATH}")
        table["algorithms"][name] = {"time": times, "median_seed": seed}
        print(f"{os.path.basename(path)}: {plan['predicted_time_s']} s "
              f"(runs {np.mean(times):.1f} +- {np.std(times):.1f}), "
              f"{plan['expected_misses']} expected misses, passes "
              f"{order.tolist()}", flush=True)
    with open(os.path.join(out, "times.json"), "w", encoding="utf-8") as handle:
        json.dump(table, handle, indent=1)


if __name__ == "__main__":
    main()
