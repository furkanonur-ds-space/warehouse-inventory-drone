"""
MOEA-2DE, written from the paper:

    Xu, Xie, Luo, Zhang and Zhang (2024), "A multi-objective evolutionary
    algorithm based on dimension exploration and discrepancy evolution for UAV
    path planning problem", Information Sciences 657, 119977.

Two ideas on top of an NSGA-II style selection:

1. Key dimensions (Algorithm 2). Each gene of one parent is disturbed alone.
   Those that move the objectives more than the average are the key genes.
2. Adaptive evolution (section 3.2.3). The KL divergence between successive
   populations says how much the population is still changing. While it grows,
   children come from elite parents with their key genes drawn again (Eq. 12
   and 13). When it shrinks, children come from random parents by crossover
   and a single-point mutation.

Where the paper leaves a choice open, this is what was done: the change caused
by a gene is summed over objectives each scaled by its spread, and the
divergence is the mean over genes of one between 10-bin histograms.
"""

import numpy as np
from pymoo.operators.survival.rank_and_crowding.metrics import (
    calc_crowding_distance)
from pymoo.util.nds.non_dominated_sorting import NonDominatedSorting

S_D = 0.3          # chance that a gene which is not key is drawn again
P_CROSSOVER = 0.9
P_MUTATION = 0.1
BINS = 10


def key_dimensions(evaluate, parent, f_parent, rng):
    trial = np.repeat(parent[None], len(parent), axis=0)
    np.fill_diagonal(trial, rng.random(len(parent)))
    change = np.abs(evaluate(trial) - f_parent)
    change = (change / (change.max(axis=0) + 1e-12)).sum(axis=1)
    return change > change.mean()


def divergence(before, after):
    total = 0.0
    for d in range(before.shape[1]):
        p = np.histogram(before[:, d], BINS, (0, 1))[0] + 1e-3
        q = np.histogram(after[:, d], BINS, (0, 1))[0] + 1e-3
        p, q = p / p.sum(), q / q.sum()
        total += float(np.sum(p * np.log(p / q)))
    return total / before.shape[1]


def select(x, f, size):
    keep = []
    fronts = NonDominatedSorting().do(f)
    for front in fronts:
        if len(keep) + len(front) <= size:
            keep.extend(front)
            continue
        crowd = calc_crowding_distance(f[front])
        keep.extend(front[np.argsort(-crowd)][:size - len(keep)])
        break
    return x[keep], f[keep]


def minimise(evaluate, dims, pop_size, evaluations, seed, span=None):
    """
    Returns the final population's genes and objectives.

    span: None draws a redrawn gene from its whole range [0, 1], as the
    warehouse routes were planned. A number draws it within span of the
    parent's value instead, which is one reading of the paper's divided
    search space (U and L of Eq. 12 as the bounds of the gene's own cell).
    """
    rng = np.random.default_rng(seed)
    x = rng.random((pop_size, dims))
    f = evaluate(x)
    key = key_dimensions(evaluate, x[0], f[0], rng)
    used = pop_size + dims
    explore, last = True, 0.0

    while used < evaluations:
        count = min(pop_size, evaluations - used)
        if explore:
            elite = NonDominatedSorting().do(f, only_non_dominated_front=True)
            child = x[rng.choice(elite, count)].copy()
            redraw = key[None] | (rng.random(child.shape) <= S_D)
            if span is None:
                fresh = rng.random(child.shape)
            else:
                fresh = np.clip(child + rng.uniform(-span, span, child.shape),
                                0, 1)
            child = np.where(redraw, fresh, child)
        else:
            a = x[rng.integers(pop_size, size=count)]
            b = x[rng.integers(pop_size, size=count)]
            swap = ((rng.random(a.shape) < 0.5)
                    & (rng.random((count, 1)) < P_CROSSOVER))
            child = np.where(swap, b, a)
            hit = np.nonzero(rng.random(count) < P_MUTATION)[0]
            child[hit, rng.integers(dims, size=len(hit))] = rng.random(len(hit))
        f_child = evaluate(child)
        used += count
        before = x
        x, f = select(np.vstack([x, child]), np.vstack([f, f_child]), pop_size)
        now = divergence(before, x)
        explore, last = now >= last, now
    return x, f
