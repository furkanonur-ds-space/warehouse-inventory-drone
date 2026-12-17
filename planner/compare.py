"""
Evolutionary algorithms on the same route problem, with the same budget.

    python3 planner/compare.py [--runs 30] [--evals 20000]
    python3 planner/compare.py --algorithms SMS-EMOA --merge

One of each family: Pareto dominance (NSGA-II), decomposition (MOEA/D), swarm
(CMOPSO) and indicator based (SMS-EMOA, which keeps the routes that add the
most hypervolume, the score used here). --merge adds the named algorithms to
an existing report instead of writing a new one.

Scored by hypervolume: the area of the time / missed-label plane a set of
routes covers, larger is better. The exact front is known here, because the
order of the passes and their speeds add up separately, so each score is also
given as a share of the best possible one.
"""

import argparse
import json
import os
import time

import numpy as np
from pymoo.algorithms.moo.cmopso import (CMOPSO,
                                         CrowdingDistanceTournamentSurvival)
from pymoo.algorithms.moo.moead import MOEAD
from pymoo.algorithms.moo.nsga2 import NSGA2
from pymoo.algorithms.moo.sms import SMSEMOA
from pymoo.core.problem import Problem
from pymoo.indicators.hv import HV
from pymoo.optimize import minimize
from pymoo.util.archive import MultiObjectiveArchive
from pymoo.util.ref_dirs import get_reference_directions

import moea_2de
from cost_model import (HIRES_GAP_S, REAR_GAP_S, SPEED_MAX, SPEED_MIN,
                        CostModel, miss_probability, pass_overhead)

POP = 100
# The routes worth flying: at most one label lost in two flights, expected.
FEW_MISSES = 0.5


class RouteProblem(Problem):
    """
    Both objectives scaled to about [0, 1]. Misses go through log(1 + m),
    which keeps the order of any two routes and spreads out the few-misses end,
    the only part anyone would fly.
    """

    def __init__(self, model):
        self.model = model
        super().__init__(n_var=2 * model.n, n_obj=2, xl=0.0, xu=1.0)
        best = model.best_order()
        self.t_lo = model.time(best, np.full(model.n, SPEED_MAX))
        self.t_hi = model.time(best, np.full(model.n, 1.0))
        self.m_hi = model.misses(np.full(model.n, SPEED_MAX))

    def scale(self, f):
        f = np.asarray(f, float)
        return np.column_stack([
            (f[:, 0] - self.t_lo) / (self.t_hi - self.t_lo),
            np.log1p(f[:, 1]) / np.log1p(self.m_hi)])

    def raw(self, x):
        return np.array([self.model.evaluate(g) for g in x])

    def scaled(self, x):
        return self.scale(self.raw(x))

    def _evaluate(self, x, out, *args, **kwargs):
        out["F"] = self.scaled(x)


def exact_front(model, step=0.02):
    """
    Least misses for every total time, by dynamic programming over passes.

    The time of a pass is rounded up to a step, so the front is late by less
    than one step a pass. At 0.25 s that was 2.8 s over a route, and two of the
    algorithms came out better than the exact answer.
    """
    speed = np.linspace(SPEED_MIN, SPEED_MAX, 2000)
    ticks = np.ceil((model.length / speed + pass_overhead(speed))
                    / step).astype(int)
    size = int(model.n * (model.length / 0.8 + 10) / step)
    best = np.full(size, np.inf)
    best[0] = 0.0
    for i in range(model.n):
        miss = model.labels * miss_probability(model.hires_w[i] / speed,
                                               HIRES_GAP_S)
        if model.rear_w[i] > 0:
            miss = miss + model.labels * miss_probability(
                model.rear_w[i] / speed, REAR_GAP_S)
        option = {}
        for t, m in zip(ticks, miss):
            option[t] = min(option.get(t, np.inf), m)
        new = np.full(size, np.inf)
        for t, m in option.items():
            if t < size:
                new[t:] = np.minimum(new[t:], best[:size - t] + m)
        best = new
    ones = np.ones(model.n)
    moving = model.time(model.best_order(), ones) - np.sum(
        model.length / ones + pass_overhead(ones))
    ok = np.isfinite(best)
    return np.column_stack([moving + np.arange(size)[ok] * step, best[ok]])


class SeededCMOPSO(CMOPSO):
    """
    pymoo's CMOPSO, repeatable.

    pymoo 0.6.2 thins the elite archive with a fresh random generator each
    time, whatever seed was given, so one seed gave 238.4 s or 241.7 s. Here
    the archive draws from the algorithm's own generator. Nothing else differs.
    """

    def _setup(self, problem, **kwargs):
        super()._setup(problem, **kwargs)
        survival = CrowdingDistanceTournamentSurvival()
        self.elites = MultiObjectiveArchive(
            truncation=lambda sols, k: survival.do(
                problem, sols, n_survive=k, random_state=self.random_state),
            max_size=self.pop_size, truncate_size=self.elite_size)


def run(name, problem, evaluations, seed):
    if name == "MOEA-2DE":
        return moea_2de.minimise(problem.scaled, problem.n_var, POP,
                                 evaluations, seed)
    algorithm = {
        "NSGA-II": lambda: NSGA2(pop_size=POP),
        "MOEA/D": lambda: MOEAD(get_reference_directions(
            "uniform", 2, n_partitions=POP - 1)),
        "CMOPSO": lambda: SeededCMOPSO(pop_size=POP),
        "SMS-EMOA": lambda: SMSEMOA(pop_size=POP),
    }[name]()
    result = minimize(problem, algorithm, ("n_eval", evaluations), seed=seed)
    return np.atleast_2d(result.X), np.atleast_2d(result.F)


def random_search(problem, evaluations, seed):
    x = np.random.default_rng(seed).random((evaluations, problem.n_var))
    return x, problem.scaled(x)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", type=int, default=30)
    parser.add_argument("--evals", type=int, default=20000)
    parser.add_argument("--out", default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)), os.pardir, "out",
        "planner_compare.json"))
    parser.add_argument("--algorithms", nargs="*", default=[
        "random", "NSGA-II", "MOEA/D", "CMOPSO", "SMS-EMOA", "MOEA-2DE"])
    parser.add_argument("--merge", action="store_true",
                        help="add to the report at --out instead of replacing")
    args = parser.parse_args()

    model = CostModel()
    problem = RouteProblem(model)
    hv = HV(ref_point=np.array([1.0, 1.0]))
    front = exact_front(model)
    best_hv = hv(problem.scale(front))
    base_time, base_miss = model.time(*model.baseline()), model.misses(
        model.baseline()[1])
    print(f"today's route          {base_time:.1f} s, {base_miss:.2f} "
          f"expected misses")
    same = front[front[:, 1] <= FEW_MISSES][0]
    print(f"exact, misses <= {FEW_MISSES}   {same[0]:.1f} s, best order alone "
          f"{model.time(model.best_order(), model.baseline()[1]):.1f} s")

    report = {"evaluations": args.evals, "runs": args.runs,
              "baseline": [base_time, base_miss], "exact": front.tolist(),
              "algorithms": {}}
    if args.merge:
        with open(args.out, encoding="utf-8") as handle:
            old = json.load(handle)
        if (old["evaluations"], old["runs"]) != (args.evals, args.runs):
            raise SystemExit("--merge needs the report's --evals and --runs")
        report["algorithms"] = old["algorithms"]
    print(f"\n{'':12}{'HV, share of exact':>22}{f'time, misses <= {FEW_MISSES}':>24}"
          f"{'run':>8}")
    for name in args.algorithms:
        share, times, clock, sets = [], [], [], []
        for seed in range(args.runs):
            start = time.perf_counter()
            x, f = (random_search(problem, args.evals, seed)
                    if name == "random"
                    else run(name, problem, args.evals, seed))
            clock.append(time.perf_counter() - start)
            share.append(hv(f) / best_hv)
            raw = problem.raw(x)
            fine = raw[raw[:, 1] <= FEW_MISSES]
            times.append(fine[:, 0].min() if len(fine) else np.nan)
            sets.append(raw.tolist() if name != "random" else [])
        print(f"{name:12}{100 * np.mean(share):14.1f} +-{100 * np.std(share):4.1f} %"
              f"{np.nanmean(times):16.1f} +-{np.nanstd(times):4.1f} s"
              f"{np.mean(clock):6.1f} s")
        report["algorithms"][name] = {"hv_share": share, "time": times,
                                      "seconds": clock, "fronts": sets}
    with open(args.out, "w", encoding="utf-8") as handle:
        json.dump(report, handle)


if __name__ == "__main__":
    main()
