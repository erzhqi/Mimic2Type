"""Randomized MuJoCo training and matched evaluations for the column controller."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np
from train_column_policy import OUT as FIRST
from train_column_policy import PolicyTrial, make_policy
from validate_columns import pair_sequence

OUT = Path(__file__).resolve().parents[1] / "results/column_randomized"
TICK = 2 * np.pi / 4096


def worlds(seed, count):
    rng = np.random.default_rng(seed)
    # Stratify height to include both ends of the workspace. All other draws independent.
    for i in rng.permutation(count):
        yield {
            "xyz": [*rng.uniform(-0.7, 0.7, 2), -1.5 + 3 * (i + rng.random()) / count],
            "yaw": float(rng.uniform(-1, 1)),
            "gain": float(rng.uniform(0.9, 1.1)),
            "damping": float(rng.uniform(0.9, 1.1)),
            "torque": float(rng.uniform(0.9, 1.1)),
            "spring": float(rng.uniform(0.85, 1.15)),
            "friction": float(rng.uniform(0.45, 0.75)),
            "delay": int(rng.integers(0, 9)),
            "noise_seed": int(rng.integers(2**31)),
        }


class RandomTrial(PolicyTrial):
    def __init__(self, world, dt, mode, policy=None):
        super().__init__(world["xyz"], policy, dt)
        self.configure(world, mode)

    def configure(self, world, mode):
        dt = self.dt
        self.mode = mode
        self.followups = []
        self.delay = round(world["delay"] * 0.001 / dt)
        self.rng = np.random.default_rng(world["noise_seed"])
        self.limit = self.arm.params.servo.force_limit_nm * world["torque"]
        a = self.arm
        m = a.model
        m.actuator_gainprm[a.finger_ids, 0] *= world["gain"]
        m.actuator_biasprm[a.finger_ids, 1] *= world["gain"]
        m.actuator_forcerange[a.finger_ids] *= world["torque"]
        dofs = m.jnt_dofadr[m.actuator_trnid[a.finger_ids, 0]]
        m.dof_damping[dofs] *= world["damping"]
        for k in a.events.keys:
            m.joint("key_" + k).stiffness[0] *= world["spring"]
            m.geom("keycap_" + k).friction[0] = world["friction"]
        for f in range(4):
            m.geom(f"finger{f + 1}_distal_collision").friction[0] = world["friction"]
        yaw = np.deg2rad(world["yaw"]) / 2
        m.body("numpad").quat[:] = [np.cos(yaw), 0, 0, np.sin(yaw)]
        mujoco.mj_setConst(m, mujoco.MjData(m))
        mujoco.mj_forward(m, a.data)
        # Keep the saturation monitor consistent with the randomized force limit.
        a.params.servo.force_limit_nm = self.limit

    def press(self, key, finger, target):
        before = len(self.arm.events.events)
        start = self.u
        joint = slice(2 * finger, 2 * finger + 2)
        span = target - start
        old = self.mode in ("fixed", "first")
        n = round((0.23 if old else 0.19) / self.dt)
        times = (150, 170, 190) if old else (150, 190, 220, 240, 260)
        read = {round(t * 0.001 / self.dt) - self.delay for t in times}
        obs = []
        for i in range(1, round(times[-1] * 0.001 / self.dt) + 1):
            x = min(1, i / n)
            u = start + (1 if old else 0.82) * x * x * (3 - 2 * x) * span
            self.step(self.q, u)
            if i in read:
                # Packet includes the original setpoint timestamp. No true offset or key travel.
                a = self.arm
                actual = a.data.qpos[self.mq[joint]]
                sensed = np.rint((actual + self.rng.normal(0, 0.00025, 2)) / TICK) * TICK
                obs.extend(((u[joint] - sensed) * 1000).tolist())
                if not old:
                    pitch = a.data.qpos[a.joints[2]]
                    obs.append(
                        float(
                            (self.q[2] - np.rint((pitch + self.rng.normal(0, 0.00025)) / TICK) * TICK) * 1000
                        )
                    )
        self.samples.append((key, obs))
        if self.mode == "fixed":
            for i in range(round(0.19 / self.dt) + 1, n + 1):
                x = i / n
                self.step(self.q, start + x * x * (3 - 2 * x) * span)
            self.u = target
            self.move(self.q, target, 0, 0.13)
            return
        self.u = u
        correction = self.policy(key, obs) if self.policy else 0.0
        if not self.mode.endswith("-switch"):
            self.move(self.q, target + correction * span, 0.10, 0.07)
            return
        # Poll switch edges one 10 ms interval late. Stop advancing on any edge,
        # including a wrong key. Limit extra travel to 13 increments and 118% total.
        fraction = 0.82
        requested = 1 + correction
        seen = False
        extra = 0
        for i in range(1, 31):
            prior = len(self.arm.events.events) > before
            if not seen:
                x = min(i / 10, 1.0)
                if i <= 10:
                    fraction = 0.82 + (requested - 0.82) * x * x * (3 - 2 * x)
                elif i > 17:
                    fraction = min(1.18, fraction + 0.015)
                    extra += 1
            self.move(self.q, start + fraction * span, 0.01)
            seen = prior
            if i >= 17 and (seen or fraction >= 1.18):
                break
        if extra:
            self.followups.append(key)
            self.move(self.q, self.u, 0, 0.05)


def collect(case):
    world, dt = case
    t = RandomTrial(world, dt, "teacher")
    report = t.run("0123456789")
    if not report["startup"]["passed"] or any(report["warnings"]):
        raise RuntimeError(report["startup"])
    return {
        "world": world,
        "dt": dt,
        "samples": [
            {"key": k, "obs": obs, "travel": trial["travel_mm"], "passed": trial["passed"]}
            for (k, obs), trial in zip(t.samples, report["trials"], strict=True)
        ],
    }


def train_data():
    cases = [(w, 0.001 if i % 2 == 0 else 0.0005) for i, w in enumerate(worlds(32151, 24))]
    with ProcessPoolExecutor(max_workers=5) as pool:
        data = []
        for sample in pool.map(collect, cases):
            data.append(sample)
            print("Collected", len(data), flush=True)
    (OUT / "train.json").write_text(json.dumps(data) + "\n")


def features(key, observations, model):
    # Subtract each digit's typical free motion. Shared scaling keeps
    # nearly constant channels from magnifying encoder noise.
    diff = np.asarray(observations) - model["center"][key]
    return np.r_[np.eye(10)[int(key)], diff / model["scale"]]


def regress(data, penalty):
    from scipy.optimize import minimize

    records = [r for run in data for r in run["samples"]]
    center = {k: np.mean([r["obs"] for r in records if r["key"] == k], axis=0) for k in "0123456789"}
    scale = np.maximum(1, np.std([r["obs"] - center[r["key"]] for r in records], axis=0))
    model = {"center": {k: v.tolist() for k, v in center.items()}, "scale": scale.tolist()}
    x = np.stack([features(s["key"], s["obs"], model) for s in records])
    # Target in mm of missing travel. Convert to a fraction of the stroke at inference.
    y = np.array([2.75 - r["travel"] for r in records])
    model["linear"] = np.linalg.solve(x.T @ x + 2 * np.eye(x.shape[1]), x.T @ y).tolist()
    units = 12

    def objective(params):
        w, v = params[:-units].reshape(-1, units), params[-units:]
        h = np.tanh(x @ w)
        error = h @ v - y
        grad = x.T @ ((1 - h * h) * error[:, None] * v)
        return 0.5 * (error @ error + penalty * (params @ params)), np.r_[
            grad.ravel(), h.T @ error
        ] + penalty * params

    rng = np.random.default_rng(3215)
    initial = rng.normal(0, 0.1, (x.shape[1] + 1) * units)
    res = minimize(objective, initial, method="L-BFGS-B", jac=True, options={"maxiter": 1500})
    if not res.success:
        raise RuntimeError(res.message)
    model["w"] = res.x[:-units].reshape(-1, units).tolist()
    model["v"] = res.x[-units:].tolist()
    return model


def fit():
    data = json.loads((OUT / "train.json").read_text())
    model = regress(data, 0.55)
    (OUT / "model.json").write_text(json.dumps(model, indent=2) + "\n")


def tune():
    # Group whole setups in folds, including two runs at each timestep.
    data = json.loads((OUT / "train.json").read_text())
    errors = {}
    for penalty in [0.55, 2, 5, 10, 20]:
        residuals = []
        for i in range(0, len(data), 4):
            model = regress(data[:i] + data[i + 4 :], penalty)
            for run in data[i : i + 4]:
                for r in run["samples"]:
                    x = features(r["key"], r["obs"], model)
                    predicted = np.tanh(x @ model["w"]) @ model["v"]
                    residuals.append(abs(2.75 - r["travel"] - np.clip(predicted, -1.17, 1.17)))
        errors[penalty] = float(np.mean(residuals))
    selected = min(errors, key=errors.get)
    print(errors, "Selected", selected, flush=True)
    model = regress(data, selected)
    model.update(cv_mae_mm=errors, penalty=selected)
    (OUT / "tuned.json").write_text(json.dumps(model, indent=2) + "\n")


def controller(mode):
    if mode == "fixed":
        return None
    if mode == "first":
        return make_policy(json.loads((FIRST / "model.json").read_text()), "neural")
    name = "tuned.json" if mode == "tuned" else "model.json"
    model = json.loads((OUT / name).read_text())
    w, v = np.array(model["w"]), np.array(model["v"])

    def predict(key, obs):
        x = features(key, obs, model)
        mm = x @ model["linear"] if mode == "linear" else np.tanh(x @ w) @ v
        return float(np.clip(mm / 6.5, -0.18, 0.18))

    return predict


def evaluate(case):
    world, dt, mode, seq = case
    trial = RandomTrial(world, dt, mode, controller(mode.removesuffix("-switch")))
    report = trial.run(seq)
    if mode.endswith("-switch"):
        report["followups"] = trial.followups
    print(mode, dt, round(world["xyz"][2], 3), report["successful_taps"], "of", len(seq), flush=True)
    return {"world": world, "mode": mode, "report": report}


def benchmark(modes, filename):
    cases = [
        (w, dt, mode, "9071826354") for w in worlds(15321, 5) for dt in (0.001, 0.0005) for mode in modes
    ]
    with ProcessPoolExecutor(max_workers=5) as pool:
        runs = list(pool.map(evaluate, cases))
    (OUT / filename).write_text(json.dumps(runs) + "\n")


def holdout(tuned=False):
    # New worlds and a new sequence reserved for the feedback comparison.
    cases = [
        (w, 0.001 if i % 2 == 0 else 0.0005, mode, "3841059267")
        for i, w in enumerate(worlds(47531, 6))
        for mode in (["tuned-switch"] if tuned else ["fixed-switch", "linear-switch", "neural-switch"])
    ]
    with ProcessPoolExecutor(max_workers=4) as pool:
        runs = list(pool.map(evaluate, cases))
    (OUT / ("tuned_holdout.json" if tuned else "holdout.json")).write_text(json.dumps(runs) + "\n")


def reference(z):
    return {
        "xyz": [0, 0, z],
        "yaw": 0,
        "gain": 1,
        "damping": 1,
        "torque": 1,
        "spring": 1,
        "friction": 0.6,
        "delay": 5,
        "noise_seed": 856,
    }


def verify(mode):
    cases = [(reference(z), 0.001, mode, pair_sequence()) for z in (0, 1)]
    with ProcessPoolExecutor(max_workers=2) as pool:
        runs = list(pool.map(evaluate, cases))
    (OUT / f"{mode}_pairs.json").write_text(json.dumps(runs) + "\n")
    if not all(r["report"]["passed"] for r in runs):
        raise SystemExit("Pair validation failed")


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "action",
        choices=[
            "train",
            "fit",
            "baseline",
            "test",
            "verify",
            "run",
            "switch",
            "holdout",
            "tune",
            "retest",
            "tuned-holdout",
        ],
    )
    parser.add_argument(
        "--mode",
        choices=[
            "fixed",
            "first",
            "linear",
            "neural",
            "neural-switch",
            "linear-switch",
            "fixed-switch",
            "tuned",
            "tuned-switch",
        ],
        default="neural",
    )
    parser.add_argument("--sequence", default="0123456789")
    parser.add_argument("--z", type=float, default=1)
    parser.add_argument("--dt", type=float, choices=[0.001, 0.0005], default=0.001)
    args = parser.parse_args()
    if args.action == "train":
        train_data()
        fit()
    elif args.action == "fit":
        fit()
    elif args.action == "verify":
        verify(args.mode)
    elif args.action == "run":
        if not args.sequence or set(args.sequence) - set("0123456789") or not np.isfinite(args.z):
            parser.error("Expected digits and finite height in mm")
        result = evaluate((reference(args.z), args.dt, args.mode, args.sequence))
        print(json.dumps(result, indent=2))
        if not result["report"]["passed"]:
            raise SystemExit(1)
    elif args.action == "tune":
        tune()
    elif args.action == "retest":
        benchmark(["tuned", "tuned-switch"], "retest.json")
    elif args.action == "tuned-holdout":
        holdout(tuned=True)
    elif args.action == "holdout":
        holdout()
    elif args.action == "switch":
        benchmark(["linear-switch", "neural-switch"], "switch.json")
    elif args.action == "baseline":
        benchmark(["fixed", "first"], "baseline.json")
    else:
        benchmark(["linear", "neural"], "benchmark.json")
