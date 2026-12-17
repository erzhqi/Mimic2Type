"""On-policy PPO curriculum for continuous column typing. Run from repository root."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from randomized_columns import reference, worlds
from unified_columns import ACTIONS, episode

OUT = Path(__file__).resolve().parents[1] / "results/column_unified"
STD = 0.32
# stage, updates, sequences, digits, extra motion time, pose error standard deviation
STAGES = [
    ("single", 2, 20, 1, 0.08, 0),
    ("pairs", 3, 15, 2, 0.06, 0),
    ("physics", 4, 10, 4, 0.04, 0),
    ("speed", 4, 10, 6, 0, 0),
    ("pose", 6, 10, 8, 0, 0.12),
]


def network(rng, n):
    return [rng.normal(0, 0.13, (47, 32)), np.zeros(32), rng.normal(0, 0.015, (32, n)), np.zeros(n)]


def forward(net, x):
    w, b, v, c = net
    h = np.tanh(x @ w + b)
    return h @ v + c, h


def grad(net, x, h, g):
    d = (g @ net[2].T) * (1 - h * h)
    return [x.T @ d, d.sum(0), h.T @ g, g.sum(0)]


class Adam:
    def __init__(self, params):
        self.m = [np.zeros_like(p) for p in params]
        self.v = [p.copy() for p in self.m]
        self.t = 0

    def step(self, params, grads, lr):
        self.t += 1
        for p, m, v, g in zip(params, self.m, self.v, grads, strict=True):
            m[:] = 0.9 * m + 0.1 * g
            v[:] = 0.999 * v + 0.001 * g * g
            p -= lr * m / (1 - 0.9**self.t) / (np.sqrt(v / (1 - 0.999**self.t)) + 1e-8)


def rollout(job):
    world, seq, slow, noise, seed, actor, critic = job
    rng = np.random.default_rng(seed)
    records = []

    def sample(obs):
        mu = forward(actor, obs)[0]
        raw = mu + rng.normal(0, STD, ACTIONS)
        records.append((obs, raw, mu, forward(critic, obs)[0][0]))
        return np.tanh(raw)

    t = episode()
    report = t.play(world, seq, sample, noise, slow)
    if not report["startup"]["passed"] or any(report["warnings"]) or report["finger_limit_margin_rad"] < 0:
        raise RuntimeError(report["startup"])
    peak = max(report["arm_peak_nm"].values())
    batch = []
    gae = value = 0.0
    for (x, a, mu, v), tap in reversed(list(zip(records, report["trials"], strict=True))):
        seconds = tap["steps"] * t.dt
        reward = (
            (1.75 + 2 * slow - seconds)
            - 0.16 * (tap["travel_mm"] - 2.75) ** 2
            - 0.02 * np.mean(np.tanh(a) ** 2)
        )
        reward -= 4 * (not tap["passed"]) + 10 * max(0, peak - 0.45)
        gae = reward + 0.9 * value - v + 0.9 * 0.8 * gae
        value = v
        batch.append((x, a, mu, gae, v + gae, seconds, tap["passed"]))
    return batch


def update(rng, batch, actor, critic, opt_a, opt_v):
    x, a, old, adv, ret, seconds, passed = map(np.asarray, zip(*batch))
    adv = (adv - adv.mean()) / (adv.std() + 1e-8)
    for _ in range(5):
        for idx in np.array_split(rng.permutation(len(x)), max(1, len(x) // 32)):
            z = x[idx]
            mu, h = forward(actor, z)
            ratio = np.exp(((a[idx] - old[idx]) ** 2 - (a[idx] - mu) ** 2).sum(1) / (2 * STD**2))
            unclipped = (ratio - 1) * np.sign(adv[idx]) <= 0.2
            g = -(unclipped * ratio * adv[idx])[:, None] * (a[idx] - mu) / (STD**2 * len(idx))
            opt_a.step(actor, grad(actor, z, h, g), 0.0015)
            v, h = forward(critic, z)
            opt_v.step(critic, grad(critic, z, h, (v - ret[idx, None]) / len(idx)), 0.003)
    return {"taps": len(batch), "clean": int(passed.sum()), "seconds": float(seconds.mean())}


def train(pool):
    rng = np.random.default_rng(741)
    actor, critic = network(rng, ACTIONS), network(rng, 1)
    opt_a, opt_v = Adam(actor), Adam(critic)
    history = []
    OUT.mkdir(parents=True, exist_ok=True)
    for stage, updates, count, length, slow, noise in STAGES:
        for _ in range(updates):
            jobs = []
            seed = int(rng.integers(2**31))
            for i, w in enumerate(worlds(seed, count)):
                seq = "".join(map(str, rng.integers(10, size=length)))
                if length <= 2:
                    w = reference(0)
                    w["noise_seed"] = seed + i
                    seq = str(i % 10) if length == 1 else str(i % 10) + (str(i) if i < 5 else seq[1])
                jobs.append((w, seq, slow, noise, seed + i, actor, critic))
            batch = [step for data in pool.map(rollout, jobs) for step in data]
            row = dict(stage=stage, **update(rng, batch, actor, critic, opt_a, opt_v))
            history.append(row)
            print(len(history), row, flush=True)
    (OUT / "policy.json").write_text(
        json.dumps({"actor": [p.tolist() for p in actor], "history": history}, allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=5)
    with ProcessPoolExecutor(parser.parse_args().workers) as pool:
        train(pool)
