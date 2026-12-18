"""
Learn which frontier to explore next, with PPO.

    python3 explore/learn.py train --steps 300000
    python3 explore/learn.py test out/explore_policy.zip

The learned part is one decision, taken each time the vehicle has to choose
where to go. It sees the frontiers it could fly to and picks one; explorer.py
flies there and is the same for every rule. The reward is the time it took,
so the return of a flight is how long exploring the warehouse lasted.

Every training flight is in a warehouse nobody has seen before. Testing uses
warehouses from seeds training never draws, and the project's own.
"""

import argparse
import os

import gymnasium as gym
import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.policies import ActorCriticPolicy
from stable_baselines3.common.vec_env import SubprocVecEnv

from explorer import MAX_TIME, RULES, Explorer, wrap
from find_racks import find_faces
from world import HERE, project_world, random_world

CHOICES = 10                      # frontiers offered, the nearest ones
PER_CHOICE = 9
GLOBAL = 3
TEST_SEED = 10_000_000            # training seeds stay below this
# Cost of leaving every face unseen. At 5 (150 s) a 0.5 % miss cost 0.75 s,
# and the 2D policy finished 6 % sooner than cheapest while seeing 0.6 % fewer
# faces (18 Dec). MISSED_FACES=300 in the environment tests whether that was it.
MISSED_FACES = float(os.environ.get("MISSED_FACES", 5.0))
TIME_UNIT = 30.0                  # seconds per unit of reward


def observe(explorer):
    """The frontiers nearest first, each as PER_CHOICE numbers, then the rest."""
    options = sorted(explorer.frontiers, key=lambda f: f["distance"])[:CHOICES]
    out = np.zeros((CHOICES, PER_CHOICE), np.float32)
    for k, f in enumerate(options):
        dx, dy = f["x"] - explorer.x, f["y"] - explorer.y
        bearing = wrap(np.arctan2(dy, dx) - explorer.yaw)
        # Frontiers close to this one can be cleared on the same trip.
        others = sum(np.hypot(g["x"] - f["x"], g["y"] - f["y"]) < 3.0
                     for g in explorer.frontiers) - 1
        out[k] = (1.0, f["distance"] / 10, dx / 10, dy / 10, np.cos(bearing),
                  np.sin(bearing), min(f["size"], 5.0) / 5, f["gain"],
                  min(others, 5) / 5)
    rest = np.array([explorer.time / MAX_TIME, np.mean(explorer.map > 0),
                     min(len(explorer.frontiers), 20) / 20], np.float32)
    return np.concatenate([out.ravel(), rest]), options


class ExploreEnv(gym.Env):
    observation_space = gym.spaces.Box(-10, 10, (CHOICES * PER_CHOICE + GLOBAL,),
                                       np.float32)
    action_space = gym.spaces.Discrete(CHOICES)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        while True:
            world = random_world(np.random.default_rng(
                int(self.np_random.integers(TEST_SEED))))
            self.explorer = Explorer(world, self.np_random)
            if not self.explorer.done:
                break
        obs, self.options = observe(self.explorer)
        return obs, {}

    def step(self, action):
        # The policy never picks an empty slot; this is for random sampling.
        choice = self.options[min(int(action), len(self.options) - 1)]
        reward = -self.explorer.go(choice) / TIME_UNIT
        done = self.explorer.done
        if done:
            reward -= MISSED_FACES * (1 - self.explorer.faces_seen())
        obs, self.options = observe(self.explorer)
        return obs, reward, done, False, {}


class Scorer(torch.nn.Module):
    """
    One small network scores every frontier by itself, next to a summary of
    all of them. The same weights serve every slot, so what is learned about a
    frontier does not depend on its place in the list.
    """

    def __init__(self, size=64):
        super().__init__()
        self.latent_dim_pi, self.latent_dim_vf = CHOICES, size
        self.each = torch.nn.Sequential(
            torch.nn.Linear(PER_CHOICE + GLOBAL, size), torch.nn.Tanh(),
            torch.nn.Linear(size, size), torch.nn.Tanh())
        self.score = torch.nn.Sequential(
            torch.nn.Linear(2 * size, size), torch.nn.Tanh(),
            torch.nn.Linear(size, 1))
        self.value = torch.nn.Sequential(
            torch.nn.Linear(size + GLOBAL, size), torch.nn.Tanh())

    def _read(self, x):
        each = x[:, :-GLOBAL].reshape(-1, CHOICES, PER_CHOICE)
        rest, there = x[:, -GLOBAL:], each[:, :, :1]
        h = self.each(torch.cat(
            [each, rest[:, None].expand(-1, CHOICES, -1)], dim=2)) * there
        return h, h.sum(1) / there.sum(1).clamp(min=1), rest, there[:, :, 0]

    def forward_actor(self, x):
        h, summary, _, there = self._read(x)
        score = self.score(torch.cat(
            [h, summary[:, None].expand(-1, CHOICES, -1)], dim=2))[:, :, 0]
        return score.masked_fill(there < 0.5, -1e8)

    def forward_critic(self, x):
        _, summary, rest, _ = self._read(x)
        return self.value(torch.cat([summary, rest], dim=1))

    def forward(self, x):
        return self.forward_actor(x), self.forward_critic(x)


class FrontierPolicy(ActorCriticPolicy):
    def _build_mlp_extractor(self):
        self.mlp_extractor = Scorer()

    def _build(self, lr_schedule):
        super()._build(lr_schedule)
        # The scores are the action logits already.
        self.action_net = torch.nn.Identity()
        self.optimizer = self.optimizer_class(
            self.parameters(), lr=lr_schedule(1), **self.optimizer_kwargs)


def learned(model):
    def choose(explorer):
        obs, options = observe(explorer)
        return options[int(model.predict(obs, deterministic=True)[0])]
    return choose


def test(rules, count):
    """Every rule in the same warehouses with the same sensor noise."""
    worlds = [random_world(np.random.default_rng(TEST_SEED + k))
              for k in range(count)]
    print(f"{'':10}{f'{count} new warehouses':>34}{'this one':>22}")
    print(f"{'rule':10}{'time':>12}{'faces':>9}{'lost':>7}{'faster than nearest':>21}"
          f"{'time':>9}{'faces':>8}")
    first, table = None, {}
    for name, choose in rules.items():
        time, seen, lost = [], [], 0
        for k, world in enumerate(worlds + [project_world()]):
            explorer = Explorer(world, np.random.default_rng(k))
            while not explorer.done:
                explorer.go(choose(explorer))
            time.append(explorer.time)
            seen.append(explorer.faces_seen())
            if k < count:
                found = find_faces(explorer)
                lost += sum(not any(g["side"] == s and abs(g["x"] - x) < 0.1
                                    for g in found)
                            for x, _, _, s in world.faces)
        time, seen = np.array(time), np.array(seen)
        first = time if first is None else first
        wins = np.mean(time[:count] < first[:count])
        print(f"{name:10}{time[:count].mean():10.0f} s{seen[:count].mean():9.3f}"
              f"{lost:7d}{100 * wins:19.0f} %{time[-1]:7.0f} s{seen[-1]:8.3f}")
        table[name] = time
    return table


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("what", choices=("train", "test"))
    parser.add_argument("policy", nargs="?", default=os.path.join(
        HERE, os.pardir, "out", "explore_policy.zip"))
    parser.add_argument("--steps", type=int, default=300_000)
    parser.add_argument("--envs", type=int, default=8)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--count", type=int, default=50)
    args = parser.parse_args()
    torch.set_num_threads(1)
    if args.what == "train":
        envs = make_vec_env(ExploreEnv, args.envs, seed=args.seed,
                            vec_env_cls=SubprocVecEnv)
        model = PPO(FrontierPolicy, envs, n_steps=256, batch_size=256,
                    n_epochs=6, gamma=0.995, ent_coef=0.01, learning_rate=5e-4,
                    seed=args.seed, device="cpu", verbose=1)
        model.learn(args.steps)
        model.save(args.policy)
        envs.close()
    rules = dict(RULES)
    if os.path.exists(args.policy):
        rules["learned"] = learned(PPO.load(args.policy, device="cpu"))
    test(rules, args.count)


if __name__ == "__main__":
    main()
