"""
Plan a route for whatever layout.json route.py is reading.

    WAREHOUSE_LAYOUT=~/bitirme/ucuslar/kesif/ilk4/layout.json \
        python3 planner/plan_layout.py OUT.json [ALGORITHM] [SEED]

This is the second step of a flight with no map: explore/fly.py found the
racks and wrote a layout, and this plans the scan over it with the same
algorithm and budget as compare.py. ALGORITHM is one of compare.py's
(NSGA-II by default). The fastest route with few expected misses is written.
"""

import os
import sys

import numpy as np

from compare import FEW_MISSES, RouteProblem, run
from cost_model import CostModel, route
from plan_file import write

EVALUATIONS = 20000


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    out = sys.argv[1]
    name = sys.argv[2] if len(sys.argv) > 2 else "NSGA-II"
    seed = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    model = CostModel()
    problem = RouteProblem(model)
    x, _ = run(name, problem, EVALUATIONS, seed)
    raw = problem.raw(x)
    fine = np.nonzero(raw[:, 1] <= FEW_MISSES)[0]
    best = fine[np.argmin(raw[fine, 0])]
    order, speed = model.decode(x[best])
    plan = write(out, model, order, speed,
                 f"{name}, seed {seed}, layout {route.LAYOUT_PATH}")
    print(f"{out}: {plan['predicted_time_s']} s, {plan['expected_misses']} "
          f"expected misses, passes {order.tolist()}, speeds "
          f"{np.round(speed[order], 2).tolist()}")


if __name__ == "__main__":
    main()
