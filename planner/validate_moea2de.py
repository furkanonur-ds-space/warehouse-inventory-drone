#!/usr/bin/env python3
"""
Check moea_2de.py against the paper it was written from, on the paper's own
kind of problem rather than ours.

    python3 planner/validate_moea2de.py [--runs 30] [--evals 4000] [--quick]

Xu et al. (2024), Information Sciences 657, 119977, Table 4: on the two peak
terrains MOEA-2DE has the highest hypervolume, and NSGA-II, MOEA/D and CMOPSO
are close to one another below it (peak1 0.606 vs 0.524-0.530, peak2 0.542 vs
0.465-0.496). The absolute numbers cannot be reproduced: the paper does not
give the map size, the start and goal, the steering limits, the units of the
heights or the bounds it normalised with. What can be checked is the order,
and that is what this prints, with the Wilcoxon rank-sum test the paper used.

Taken from the paper: terrains (Eq. 14, 15, Tables 1 and 2), objectives
(path length, Eq. 2, and summed height, Eq. 3), the safety height as a hard
constraint (Eq. 4), B-spline smoothing (Eq. 7-10), 50 waypoints and 200
trajectory points, population 20, 4000 evaluations, 30 runs, HV on normalised
objectives with the reference point (1, 1).

Chosen here, because the paper leaves it open:
- map 200 x 200 (the size its own example uses), start (5, 5), goal (195, 195),
  so the straight line crosses the peaks as the paper says it should;
- heights in km, safety height 0.2 km (the paper's 200 for peaks, in metres);
- base terrain and peaks combined by taking the higher of the two;
- waypoint i sits on the line across the start-goal line at i / 51 of the way,
  and its genes are the sideways offset (up to 80 either way) and the height
  above the safety height (up to 6 km);
- where the smoothed path dips below the safety height it is raised to it, the
  same repair for every algorithm (the paper repairs at random);
- the steering-angle limits (Eq. 5, 6) are left out, their values are not given;
- the four algorithms are compare.py's: pymoo's NSGA-II, MOEA/D and the
  repeatable CMOPSO, and moea_2de.py. The other ten of the paper's are not run.
"""

import argparse
import json
import os
import time

import numpy as np
from pymoo.algorithms.moo.moead import MOEAD
from pymoo.algorithms.moo.nsga2 import NSGA2
from pymoo.core.problem import Problem
from pymoo.indicators.hv import HV
from pymoo.optimize import minimize
from pymoo.util.nds.non_dominated_sorting import NonDominatedSorting
from pymoo.util.ref_dirs import get_reference_directions
from scipy.interpolate import BSpline
from scipy.stats import ranksums

import moea_2de
from compare import SeededCMOPSO

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "out", "moea2de_validation.json")

SIZE = 200.0
START, GOAL = np.array([5.0, 5.0]), np.array([195.0, 195.0])
WAYPOINTS = 50
POINTS = 200
H_SAFE = 0.2
SIDE = 80.0
H_MAX = 6.0
POP = 20
ALGORITHMS = ("NSGA-II", "MOEA/D", "CMOPSO", "MOEA-2DE")

# Table 1, peak row: gamma 1-6 of Eq. 14.
GAMMA = (3 * np.pi, 1 / 10, 9 / 10, 1 / 2, 1 / 2, 3 / 10)
# Table 2: (xc, yc), (xt, yt), H.
PEAKS = {
    "peak1": [((50, 70), (80, 50), 2.3), ((80, 180), (300, 220), 2.5),
              ((150, 90), (120, 200), 3.0), ((150, 145), (120, 100), 3.5)],
    "peak2": [((119, 100), (100, 50), 2.0), ((30, 70), (80, 50), 2.3),
              ((60, 50), (100, 80), 3.0), ((50, 150), (150, 200), 3.2),
              ((60, 100), (300, 220), 3.4), ((150, 90), (120, 250), 3.6),
              ((100, 160), (250, 160), 4.8), ((140, 40), (200, 50), 5.3),
              ((100, 180), (230, 50), 3.8), ((90, 70), (150, 100), 4.5),
              ((150, 150), (90, 60), 2.8)],
}

# Paper, Table 4, mean HV.
PAPER_HV = {
    "peak1": {"NSGA-II": 0.53016, "MOEA/D": 0.52354, "CMOPSO": 0.52401,
              "MOEA-2DE": 0.60578},
    "peak2": {"NSGA-II": 0.49597, "MOEA/D": 0.48905, "CMOPSO": 0.46503,
              "MOEA-2DE": 0.54174},
}


def terrain(name, x, y):
    g1, g2, g3, g4, g5, g6 = GAMMA
    r = np.sqrt(x * x + y * y)
    base = (np.sin(y + g1) + g2 * np.sin(x) + g3 * np.cos(g4 * r)
            + g5 * np.sin(g5 * r) + g6 * np.cos(y))
    peaks = np.zeros_like(x)
    for (xc, yc), (xt, yt), h in PEAKS[name]:
        peaks = peaks + h * np.exp(-(x - xc) ** 2 / xt - (y - yc) ** 2 / yt)
    return np.maximum(base, peaks)


def basis(controls, points, degree=3):
    """Clamped B-spline basis, points x controls: trajectory = B @ controls."""
    knots = np.concatenate([np.zeros(degree),
                            np.linspace(0, 1, controls - degree + 1),
                            np.ones(degree)])
    t = np.linspace(0, 1, points)
    t[-1] -= 1e-12
    out = np.empty((points, controls))
    for i in range(controls):
        c = np.zeros(controls)
        c[i] = 1
        out[:, i] = BSpline(knots, c, degree)(t)
    return out


class TerrainProblem(Problem):
    def __init__(self, name):
        super().__init__(n_var=2 * WAYPOINTS, n_obj=2, xl=0.0, xu=1.0)
        self.name = name
        self.B = basis(WAYPOINTS + 2, POINTS)
        along = (np.arange(1, WAYPOINTS + 1) / (WAYPOINTS + 1))[:, None]
        self.line = START + along * (GOAL - START)
        across = np.array([-1.0, 1.0]) / np.sqrt(2)
        self.across = across

    def paths(self, x):
        x = np.atleast_2d(x)
        side = (x[:, :WAYPOINTS] * 2 - 1) * SIDE
        xy = self.line[None] + side[..., None] * self.across
        xy = np.clip(xy, 0, SIZE)
        ground = terrain(self.name, xy[..., 0], xy[..., 1])
        z = ground + H_SAFE + x[:, WAYPOINTS:] * H_MAX
        n = len(x)
        ends = [np.append(p, terrain(self.name, *p) + H_SAFE)
                for p in (START, GOAL)]
        ctrl = np.concatenate([np.broadcast_to(ends[0], (n, 1, 3)),
                               np.dstack([xy, z]),
                               np.broadcast_to(ends[1], (n, 1, 3))], axis=1)
        path = np.einsum("pc,ncd->npd", self.B, ctrl)
        floor = terrain(self.name, path[..., 0], path[..., 1]) + H_SAFE
        path[..., 2] = np.maximum(path[..., 2], floor)
        return path

    def objectives(self, x):
        path = self.paths(x)
        length = np.linalg.norm(np.diff(path, axis=1), axis=2).sum(axis=1)
        return np.column_stack([length, path[..., 2].sum(axis=1)])

    def _evaluate(self, x, out, *args, **kwargs):
        out["F"] = self.objectives(x)


def run(name, problem, evaluations, seed):
    if name.startswith("MOEA-2DE"):
        # "MOEA-2DE 0.05": genes redrawn within 0.05 of the parent's value.
        span = float(name.split()[1]) if " " in name else None
        x, f = moea_2de.minimise(problem.objectives, problem.n_var, POP,
                                 evaluations, seed, span)
    else:
        algorithm = {
            "NSGA-II": lambda: NSGA2(pop_size=POP),
            "MOEA/D": lambda: MOEAD(get_reference_directions(
                "uniform", 2, n_partitions=POP - 1)),
            "CMOPSO": lambda: SeededCMOPSO(pop_size=POP),
        }[name]()
        result = minimize(problem, algorithm, ("n_eval", evaluations),
                          seed=seed)
        x, f = np.atleast_2d(result.X), np.atleast_2d(result.F)
    front = NonDominatedSorting().do(f, only_non_dominated_front=True)
    return x[front], f[front]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", type=int, default=30)
    parser.add_argument("--evals", type=int, default=4000)
    parser.add_argument("--span", type=float, nargs="*", default=[],
                        help="also MOEA-2DE with genes redrawn this near "
                             "the parent (moea_2de.minimise span)")
    parser.add_argument("--quick", action="store_true",
                        help="2 runs, 1000 evaluations, nothing written")
    args = parser.parse_args()
    if args.quick:
        args.runs, args.evals = 2, 1000

    algorithms = ALGORITHMS + tuple(f"MOEA-2DE {w:g}" for w in args.span)
    result = {"runs": args.runs, "evaluations": args.evals, "terrains": {}}
    for terrain_name in PEAKS:
        problem = TerrainProblem(terrain_name)
        fronts = {a: [] for a in algorithms}
        start = time.time()
        for a in algorithms:
            for seed in range(args.runs):
                fronts[a].append(run(a, problem, args.evals, seed)[1])
        # Normalise with the bounds of everything found on this terrain.
        every = np.vstack([f for a in algorithms for f in fronts[a]])
        best = every[NonDominatedSorting().do(
            every, only_non_dominated_front=True)]
        low, high = best.min(axis=0), every.max(axis=0)
        hv = HV(ref_point=np.ones(2))
        scores = {a: [float(hv((f - low) / (high - low))) for f in fronts[a]]
                  for a in algorithms}
        table = {}
        for a in algorithms:
            s = np.array(scores[a])
            entry = {"hv_mean": float(s.mean()), "hv_std": float(s.std()),
                     "paper_hv": PAPER_HV[terrain_name].get(a)}
            if a != "MOEA-2DE":
                p = ranksums(scores["MOEA-2DE"], s).pvalue
                entry["p_vs_moea2de"] = float(p)
            table[a] = entry
        order = sorted(algorithms, key=lambda a: -table[a]["hv_mean"])
        paper = sorted(ALGORITHMS, key=lambda a: -PAPER_HV[terrain_name][a])
        result["terrains"][terrain_name] = {
            "algorithms": table, "order": order, "paper_order": paper,
            "bounds": [low.tolist(), high.tolist()],
            "seconds": round(time.time() - start, 1)}
        print(f"{terrain_name}  ({time.time() - start:.0f} s)")
        for a in algorithms:
            e = table[a]
            p = e.get("p_vs_moea2de")
            paper_hv = e["paper_hv"]
            print(f"  {a:14s} HV {e['hv_mean']:.4f} +- {e['hv_std']:.4f}"
                  + (f"   paper {paper_hv:.4f}" if paper_hv else " " * 15)
                  + (f"   p={p:.3g}" if p is not None else ""))
        print(f"  order here : {' > '.join(order)}")
        print(f"  paper order: {' > '.join(paper)}")
    if not args.quick:
        out = OUT if not args.span else OUT.replace(".json", "_span.json")
        with open(out, "w", encoding="utf-8") as handle:
            json.dump(result, handle, indent=1)
        print(f"written {os.path.normpath(out)}")


if __name__ == "__main__":
    main()
