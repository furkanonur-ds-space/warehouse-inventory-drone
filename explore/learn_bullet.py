"""
learn.py's frontier choice, trained and tested in PyBullet (bullet_fly.py).

    python3 explore/learn_bullet.py train out/explore_policy_bullet.zip \
        --init out/explore_policy_s1.zip --steps 30000
    python3 explore/learn_bullet.py test out/explore_policy_bullet.zip --count 10

The observation, the action and the reward are learn.py's: the reward is minus
the simulated seconds each choice took, over TIME_UNIT, and at the end minus
MISSED_FACES times the share of shelf faces left unseen. Only the world under
them changes, so a policy from the 2D world can carry on learning here (--init)
instead of starting again: an exploration here takes minutes, not a second.
"""

import argparse
import contextlib
import io
import json
import multiprocessing
import os

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import SubprocVecEnv

from bullet_fly import BulletExplorer, Fallen, Vehicle
from explorer import RULES
from fly import HALF_WIDTH
from find_racks import find_faces
from learn import (MISSED_FACES, TEST_SEED, TIME_UNIT, ExploreEnv,
                   FrontierPolicy, learned, observe)
from world import HERE, project_world, random_world

QUIET = io.StringIO


class BulletEnv(ExploreEnv):
    vehicle = None

    def _close(self):
        if self.vehicle is not None:
            self.vehicle.sim.close()
            self.vehicle = None

    def reset(self, *, seed=None, options=None):
        super(ExploreEnv, self).reset(seed=seed)
        self._close()
        while True:
            k = int(self.np_random.integers(TEST_SEED))
            world = random_world(np.random.default_rng(k))
            rng = np.random.default_rng(k + 1)
            # Racks are not always full: some places hold no box.
            fill = float(rng.uniform(0.7, 1.0))
            self.vehicle = Vehicle(world, rng, fill=fill)
            try:
                with contextlib.redirect_stdout(QUIET()):
                    self.vehicle.take_off()
                    self.explorer = BulletExplorer(world, self.vehicle)
            except RuntimeError:            # did not take off: another one
                self._close()
                continue
            if not self.explorer.done:
                break
            self._close()
        obs, self.options = observe(self.explorer)
        return obs, {}

    def step(self, action):
        choice = self.options[min(int(action), len(self.options) - 1)]
        start = self.explorer.clock()
        fell = False
        try:
            with contextlib.redirect_stdout(QUIET()):
                self.explorer.go(choice)
        except Fallen:          # what was not seen is lost, as at the end
            fell = True
        reward = -(self.explorer.clock() - start) / TIME_UNIT
        done = fell or self.explorer.done
        if done:
            reward -= MISSED_FACES * (1 - self.explorer.faces_seen())
        obs, self.options = observe(self.explorer)
        return obs, reward, done, False, {}

    def close(self):
        self._close()


def run(world, choose, seed, fill):
    rng = np.random.default_rng(seed)
    vehicle = Vehicle(world, rng, fill=fill)
    with contextlib.redirect_stdout(QUIET()):
        vehicle.take_off()
        e = BulletExplorer(world, vehicle)
        try:
            while not e.done:
                e.go(choose(e))
        except Fallen:
            pass
    out = (e.time, e.faces_seen(), e.stops, vehicle.sim.fallen,
           vehicle.sim.closest, e)
    vehicle.sim.close()
    return out


_CHOOSERS = {}


def _chooser(spec):
    """A rule by name or a policy by path, loaded once in each process."""
    if spec not in _CHOOSERS:
        _CHOOSERS[spec] = (RULES[spec] if spec in RULES else
                           learned(PPO.load(spec, device="cpu")))
    return _CHOOSERS[spec]


def _case(k, count):
    if k == count:
        return project_world(), 0, 1.0
    return (random_world(np.random.default_rng(TEST_SEED + k)), TEST_SEED + k,
            float(np.random.default_rng(TEST_SEED + k + 1).uniform(0.7, 1.0)))


def _one(job):
    """One rule in one warehouse; what test() tabulates."""
    torch.set_num_threads(1)
    spec, k, count = job
    world, seed, fill = _case(k, count)
    t, s, st, fell, cl, e = run(world, _chooser(spec), seed, fill)
    lost = 0
    if k < count:
        found = find_faces(e)
        lost = sum(not any(g["side"] == side and abs(g["x"] - x) < 0.1
                           for g in found)
                   for x, _, _, side in world.faces)
    return float(t), float(s), int(st), bool(fell), float(cl), int(lost)


def test(rules, count, workers=1):
    """
    Every rule in the same warehouses, racks and sensor noise: count new ones
    (seeds from TEST_SEED, never trained on) and then the project's. rules
    maps a name to a rule of explorer.RULES or a policy file.
    """
    jobs = [(spec, k, count) for spec in rules.values()
            for k in range(count + 1)]
    if workers > 1:
        with multiprocessing.get_context("spawn").Pool(workers) as pool:
            done = pool.map(_one, jobs, chunksize=1)
    else:
        done = [_one(job) for job in jobs]
    print(f"{'rule':10}{'time':>9}{'faces':>8}{'lost':>6}{'stops':>7}"
          f"{'fell':>7}{'closest':>9}{'near':>6}{'project':>10}", flush=True)
    table = {}
    for i, name in enumerate(rules):
        rows = done[i * (count + 1):(i + 1) * (count + 1)]
        times = np.array([r[0] for r in rows])
        seen = [r[1] for r in rows]
        close = min(r[4] for r in rows)
        table[name] = {"time": times.tolist(), "seen": seen,
                       "stops": [r[2] for r in rows],
                       "fell": [r[3] for r in rows],
                       "closest": [r[4] for r in rows],
                       "lost": [r[5] for r in rows]}
        print(f"{name:10}{times[:count].mean():7.0f} s"
              f"{np.mean(seen[:count]):8.3f}{sum(r[5] for r in rows):6d}"
              f"{sum(r[2] for r in rows):7d}{sum(r[3] for r in rows):7d}"
              f"{close:9.2f}{sum(r[4] < HALF_WIDTH for r in rows):6d}"
              f"{times[-1]:8.0f} s", flush=True)
    return table


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("what", choices=("train", "test"))
    parser.add_argument("policy", nargs="?", default=os.path.join(
        HERE, os.pardir, "out", "explore_policy_bullet.zip"))
    parser.add_argument("--init", help="a policy to carry on training")
    parser.add_argument("--steps", type=int, default=30_000)
    parser.add_argument("--envs", type=int, default=8)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--rate", type=float, default=1e-4,
                        help="learning rate when carrying on (--init)")
    parser.add_argument("--save", help="write the test table here (json)")
    parser.add_argument("--count", type=int, default=10)
    parser.add_argument("--workers", type=int, default=1,
                        help="explorations at once while testing")
    parser.add_argument("--also", nargs="*", default=[],
                        help="more policies to test beside the rules")
    args = parser.parse_args()
    torch.set_num_threads(1)
    if args.what == "train":
        envs = make_vec_env(BulletEnv, args.envs, seed=args.seed,
                            vec_env_cls=SubprocVecEnv)
        if args.init:
            # The critic learnt 2D returns: a smaller step while it relearns.
            model = PPO.load(args.init, env=envs, device="cpu",
                             custom_objects={"learning_rate": args.rate})
        else:
            model = PPO(FrontierPolicy, envs, n_steps=256, batch_size=256,
                        n_epochs=6, gamma=0.995, ent_coef=0.01,
                        learning_rate=5e-4, seed=args.seed, device="cpu",
                        verbose=1)
        model.verbose = 1
        keep = CheckpointCallback(max(2048 // args.envs, 1) * 4,
                                  os.path.splitext(args.policy)[0] + "_steps")
        model.learn(args.steps, callback=keep,
                    reset_num_timesteps=not args.init)
        model.save(args.policy)
        envs.close()
    rules = {k: k for k in ("nearest", "cheapest")}
    for path in [args.policy] + args.also:
        if os.path.exists(path):
            name = os.path.splitext(os.path.basename(path))[0]
            rules[name.replace("explore_policy_", "")] = os.path.abspath(path)
    table = test(rules, args.count, args.workers)
    if args.save:
        with open(args.save, "w", encoding="utf-8") as handle:
            json.dump(table, handle)


if __name__ == "__main__":
    main()
