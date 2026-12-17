"""Train and evaluate a bounded neural flexion correction on continuous digit sequences."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np
from validate_columns import Trial, pair_sequence

OUT = Path(__file__).resolve().parents[1] / "results/column_policy"
TRAIN_Z = (-1.5, -1.15, -0.75, -0.4, 0, 0.4, 0.75, 1.15, 1.5)
TARGET_MM = 2.75


class PolicyTrial(Trial):
    def __init__(self, xyz, policy=None, dt=0.001, quantize=False):
        super().__init__(dt)
        self.policy = policy
        self.quantize = quantize
        self.samples = []
        a = self.arm
        a.model.body("base").pos[:] += np.array(xyz) / 1000
        mujoco.mj_setConst(a.model, mujoco.MjData(a.model))
        mujoco.mj_forward(a.model, a.data)

    def press(self, key, finger, target):
        # Observe the same approach in training and inference. Preserve the
        # original smoothstep exactly while collecting fixed-controller labels.
        start = self.u
        n = round(0.23 / self.dt)
        joint = slice(2 * finger, 2 * finger + 2)
        obs = []
        for i in range(1, n + 1):
            x = i / n
            u = start + x * x * (3 - 2 * x) * (target - start)
            self.step(self.q, u)
            if i in (round(0.15 / self.dt), round(0.17 / self.dt), round(0.19 / self.dt)):
                measured = self.arm.data.qpos[self.mq[joint]]
                if self.quantize:
                    tick = 2 * np.pi / 4096
                    measured = np.rint(measured / tick) * tick
                obs.extend(((u[joint] - measured) * 1000).tolist())
            if i == round(0.19 / self.dt):
                self.samples.append([key, obs])
                if self.policy is not None:
                    self.u = u
                    delta = self.policy(key, obs)
                    goal = target.copy()
                    goal[joint] += np.array([delta, -delta]) * (target[joint.start] - start[joint.start])
                    self.move(self.q, goal, 0.10, 0.07)
                    return
        self.u = target
        self.move(self.q, target, 0, 0.13)


def collect(z):
    trial = PolicyTrial([0, 0, z])
    report = trial.run("0123456789")
    if not report["startup"]["passed"] or any(report["warnings"]):
        raise RuntimeError(report)
    return [
        {"z": z, "key": key, "obs": obs, "travel": t["travel_mm"], "passed": t["passed"]}
        for (key, obs), t in zip(trial.samples, report["trials"], strict=True)
    ]


def features(key, obs, centers):
    return np.r_[np.eye(10)[int(key)], (np.array(obs) - centers[key]) / 5]


def fit(samples):
    from scipy.optimize import least_squares

    centers = {s["key"]: s["obs"] for s in samples if s["z"] == 0}
    x = np.stack([features(s["key"], s["obs"], centers) for s in samples])
    # Approximate 6.5 mm of loaded travel per unit approach-to-press stroke.
    y = np.array([(TARGET_MM - s["travel"]) / 6.5 for s in samples])
    linear = np.linalg.lstsq(
        np.vstack([x, 0.1 * np.eye(x.shape[1])]), np.r_[y, np.zeros(x.shape[1])], rcond=None
    )[0]
    hidden = 8

    def unpack(params):
        return params[:-hidden].reshape(-1, hidden), params[-hidden:]

    def residual(params):
        w, v = unpack(params)
        return np.r_[np.tanh(x @ w) @ v - y, 0.018 * params]

    rng = np.random.default_rng(3215)
    w, v = unpack(
        least_squares(residual, rng.normal(0, 0.1, (x.shape[1] + 1) * hidden), method="trf", max_nfev=100).x
    )
    return {"centers": centers, "linear": linear.tolist(), "w": w.tolist(), "v": v.tolist()}


def make_policy(model, mode):
    w, v = np.array(model["w"]), np.array(model["v"])

    def choose(key, obs):
        if mode == "zero":
            return 0.0
        x = features(key, obs, model["centers"])
        action = x @ model["linear"] if mode == "linear" else np.tanh(x @ w) @ v
        return float(np.clip(action, -0.18, 0.18))

    return choose


def evaluate(case):
    mode, xyz, sequence, dt = case
    model = json.loads((OUT / "model.json").read_text())
    policy = None if mode == "fixed" else make_policy(model, mode)
    trial = PolicyTrial(xyz, policy, dt, quantize=mode == "quantized")
    result = trial.run(sequence)
    travel = [t["travel_mm"] for t in result["trials"]]
    print(mode, xyz, dt, result["successful_taps"], min(travel), max(travel), flush=True)
    return {"mode": mode, "xyz_mm": xyz, **result}


def benchmark():
    cases = [
        (mode, xyz, "9071826354", 0.001)
        for xyz in [(0, 0, 1), (0, 0, -1), (0.5, -0.5, 1.35), (-0.5, 0.5, -1.35), (0, 0, 0)]
        for mode in ["neural", "linear", "fixed"]
    ]
    with ProcessPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(evaluate, cases))
    (OUT / "benchmark.json").write_text(json.dumps(results, indent=2) + "\n")


def verify():
    cases = [("neural", (0, 0, z), pair_sequence(), 0.001) for z in [0, 1]] + [
        ("neural", (0, 0, 1), "9071826354", 0.0005)
    ]
    failed = []
    with ProcessPoolExecutor(max_workers=3) as pool:
        for r, name in zip(pool.map(evaluate, cases), ["pairs", "raised_pairs", "raised_fine"], strict=True):
            (OUT / (name + ".json")).write_text(json.dumps(r, indent=2) + "\n")
            if not r["passed"]:
                failed.append(name)
    if failed:
        raise SystemExit(f"Validation failed for {failed}")


def controls():
    cases = [(mode, (0, 0, z), "9071826354", 0.001) for z in (1, -1, 0) for mode in ("zero", "quantized")]
    with ProcessPoolExecutor(max_workers=3) as pool:
        results = list(pool.map(evaluate, cases))
    (OUT / "controls.json").write_text(json.dumps(results, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("train", "refit", "benchmark", "verify", "controls", "run"))
    parser.add_argument(
        "--mode", choices=("fixed", "zero", "linear", "neural", "quantized"), default="neural"
    )
    parser.add_argument("--offset", type=float, nargs=3, default=(0, 0, 0), metavar=("X", "Y", "Z"))
    parser.add_argument("--sequence", default="0123456789")
    args = parser.parse_args()
    OUT.mkdir(exist_ok=True)
    if args.action == "benchmark":
        benchmark()
    elif args.action == "verify":
        verify()
    elif args.action == "controls":
        controls()
    elif args.action == "run":
        if not args.sequence or set(args.sequence) - set("0123456789") or not np.isfinite(args.offset).all():
            parser.error("Expected digits and finite offsets in mm")
        result = evaluate((args.mode, args.offset, args.sequence, 0.001))
        print(json.dumps(result, indent=2))
        if not result["passed"]:
            raise SystemExit(1)
    else:
        if args.action == "train":
            with ProcessPoolExecutor(max_workers=3) as pool:
                samples = [sample for batch in pool.map(collect, TRAIN_Z) for sample in batch]
            (OUT / "samples.json").write_text(json.dumps(samples, indent=2) + "\n")
        samples = json.loads((OUT / "samples.json").read_text())
        (OUT / "model.json").write_text(json.dumps(fit(samples), indent=2) + "\n")


if __name__ == "__main__":
    main()
