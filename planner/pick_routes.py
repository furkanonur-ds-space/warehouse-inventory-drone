"""
Write each algorithm's route as a plan to fly.

    python3 planner/pick_routes.py [NSGA-II ...]

Reads out/planner_compare.json. Of an algorithm's runs, the one whose time is
the median is run again from its seed, and its fastest route with few expected
misses is written to out/routes/. The median and not the best: a best of thirty
would fly the luck of the draw, not the algorithm.
"""

import json
import os
import sys

import numpy as np

from compare import FEW_MISSES, RouteProblem, run
from cost_model import CostModel
from plan_file import write

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir,
                   "out")


def main():
    with open(os.path.join(OUT, "planner_compare.json"),
              encoding="utf-8") as handle:
        report = json.load(handle)
    model = CostModel()
    problem = RouteProblem(model)
    names = sys.argv[1:] or [n for n in report["algorithms"] if n != "random"]
    for name in names:
        times = report["algorithms"][name]["time"]
        seed = int(np.argsort(times)[len(times) // 2])
        x, _ = run(name, problem, report["evaluations"], seed)
        raw = problem.raw(x)
        fine = np.nonzero(raw[:, 1] <= FEW_MISSES)[0]
        best = fine[np.argmin(raw[fine, 0])]
        if abs(raw[best, 0] - times[seed]) > 1e-6:
            sys.exit(f"{name}: seed {seed} gave {raw[best, 0]:.2f} s, the "
                     f"report says {times[seed]:.2f}; run compare.py again")
        order, speed = model.decode(x[best])
        path = os.path.join(OUT, "routes", name.lower().replace("/", "")
                            + ".json")
        plan = write(path, model, order, speed, f"{name}, seed {seed}")
        print(f"{os.path.basename(path)}: {plan['predicted_time_s']} s, "
              f"{plan['expected_misses']} expected misses, passes "
              f"{order.tolist()}, speeds {np.round(speed[order], 2).tolist()}")


if __name__ == "__main__":
    main()
