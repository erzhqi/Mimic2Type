"""Train a switch-feedback neural press-depth policy on the compact rotary arm."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
import json
from pathlib import Path

import mujoco
import numpy as np

from probe_rotary_arm import (
    DEPTH, GEOMETRIES, KEYS, TORQUE,
    RotaryTypingArm, hm, position_ik, run_with_viewer,
)

LAYOUT = hm.TYPING_SHELL / "sim-layout.json"
OUTPUT = hm.ROOT / "results" / "m6" / "rotary-arm"
MODEL_ID = "compact-rotary-switch-depth"
PROBES_MM = (-4.4, -6.4, -8.4, -10.4)
DEPTHS_MM = np.arange(-3.5, -11, -1)
APPROACH_Z = 0.008
TIMESTEP = 0.001
TRAIN_SEED, TEST_SEED = 2604, 9137


@dataclass(frozen=True)
class Placement:
    x_mm: float = 0
    y_mm: float = 0
    z_mm: float = 0
    yaw_deg: float = 0


def placements(seed, count):
    rng = np.random.default_rng(seed)
    return [Placement(*row) for row in rng.uniform(
        [-1.0, -1.0, -3.5, -2.0], [1.0, 1.0, 2.5, 2.0], size=(count, 4))]


class TrainingArm(RotaryTypingArm):
    def __init__(self, timestep=TIMESTEP, stock_shell=False):
        super().__init__(json.loads(LAYOUT.read_text()), timestep, TORQUE, True,
                         GEOMETRIES["compact"], cad=True, stock_shell=stock_shell)
        self.pad = self.model.body("numpad").id
        self.strokes = {}

    def place(self, placement):
        self.model.body_pos[self.pad] = np.array([placement.x_mm, placement.y_mm, placement.z_mm]) / 1000
        angle = np.deg2rad(placement.yaw_deg) / 2
        self.model.body_quat[self.pad] = [np.cos(angle), 0, 0, np.sin(angle)]
        # Refresh static-body transforms in MuJoCo's cached model data.
        mujoco.mj_setConst(self.model, self.data)

    def approach(self, key):
        return np.r_[self.raised(key)[:2], APPROACH_Z]

    def start_at_key(self, key):
        """Seed the retracted pose for a single teaching rollout."""
        if not self.seed_at(self.approach(key), 0.06)["passed"]:
            raise RuntimeError(f"Approach pose started in contact at {key}")

    def stroke(self, key, depth_mm):
        """Cache the rate-limited approach/return angles, with a short dwell."""
        cache_key = key, depth_mm
        if cache_key not in self.strokes:
            start = self.approach(key)
            target = np.r_[start[:2], depth_mm / 1000]
            dt = self.model.opt.timestep
            home = position_ik(start, self.tip_reference, self.geometry)
            descent = [home, *self.transition(start, target)]
            angles = [*descent[1:], *[descent[-1]] * round(0.065 / dt),
                      *descent[-2::-1], *[home] * round(0.06 / dt)]
            self.strokes[cache_key] = angles, len(descent) - 1
        return self.strokes[cache_key]

    def tap(self, key, depth_mm, measure_switch=False):
        trajectory, descent_steps = self.stroke(key, depth_mm)
        switch_z = None
        for step, angles in enumerate(trajectory, 1):
            self.advance(angles)
            if measure_switch and switch_z is None and [key, "down"] in self.events.events:
                t = min(step / descent_steps, 1)
                switch_z = APPROACH_Z * 1000 + (depth_mm - APPROACH_Z * 1000) * t * t * (3 - 2 * t)
        result = self.report(key)
        if measure_switch:
            result["switch_command_z_mm"] = switch_z
        return result

    def calibrate(self):
        """Try shallow-to-deep strokes at 5 and keep only the switch event feedback."""
        self.move(self.approach("5"))
        probes = []
        for depth in PROBES_MM:
            result = self.tap("5", depth, measure_switch=True)
            probes.append({"depth_mm": depth, "events": result["events"],
                           "switch_command_z_mm": result["switch_command_z_mm"]})
            if result["passed"] or result["obstacle_contacts"] or self.events.down.any():
                break
        succeeded = probes[-1]["events"] == [["5", "down"], ["5", "up"]] and result["passed"]
        self.move(self.raised("5"))
        raised = self.report(())
        if not raised["passed"] or result["obstacle_contacts"]:
            raise RuntimeError("Calibration did not return to a clear raised pose")
        feedback = (len(probes) - 1, result["switch_command_z_mm"]) if succeeded else (len(PROBES_MM), None)
        return feedback, probes

    def type_with(self, text, choose_depth):
        start = self.data.time
        taps = []
        for key in text:
            self.move(self.raised(key))
            self.move(self.approach(key))
            depth = choose_depth(key)
            result = self.tap(key, depth)
            self.move(self.raised(key))
            clear = self.report(())
            events = result["events"] + clear["events"]
            result["passed"] &= clear["passed"]
            result["obstacle_contacts"] = sorted(set(result["obstacle_contacts"] + clear["obstacle_contacts"]))
            result["saturated_steps"] += clear["saturated_steps"]
            result["events"] = events
            taps.append({"key": key, "depth_mm": float(depth), **result})
            if not result["passed"]:
                break
        return {"passed": len(taps) == len(text) and all(t["passed"] for t in taps),
                "time_s": round(self.data.time - start, 3), "taps": taps}


def features(key, feedback):
    bin_index, switch_z = feedback
    xy = np.array(hm.geo.key_center(key)) / 40
    return np.r_[np.eye(len(PROBES_MM) + 1)[bin_index], (switch_z or 0) / 10, xy]


def rule_depth(feedback):
    """Round 0.9 mm below the commanded height at the first switch closure."""
    _, switch_z = feedback
    if switch_z is None:
        return DEPTHS_MM[-1]
    candidates = DEPTHS_MM[DEPTHS_MM <= switch_z - 0.9]
    return candidates[0] if len(candidates) else DEPTHS_MM[-1]


class QNetwork:
    """Neural one-step Q-learning, with replay of observed MuJoCo rewards."""

    def __init__(self, rng, weights=None):
        if weights is None:
            self.weights = [
                rng.normal(0, 0.25, (len(PROBES_MM) + 4, 32)), np.zeros(32),
                rng.normal(0, 0.1, (32, len(DEPTHS_MM))), np.zeros(len(DEPTHS_MM)),
            ]
        else:
            self.weights = list(map(np.array, weights))

    def forward(self, x):
        w1, b1, w2, b2 = self.weights
        hidden = np.tanh(x @ w1 + b1)
        return hidden, hidden @ w2 + b2

    def choose(self, key, feedback):
        return int(np.argmax(self.forward(features(key, feedback))[1]))

    def update(self, x, actions, rewards, rng, iterations):
        rows = np.arange(64)
        for _ in range(iterations):
            batch = rng.integers(len(x), size=len(rows))
            obs, act, target = x[batch], actions[batch], rewards[batch]
            hidden, predicted = self.forward(obs)
            grad = np.zeros_like(predicted)
            grad[rows, act] = np.clip(predicted[rows, act] - target, -1, 1) / len(rows)
            upstream = (grad @ self.weights[2].T) * (1 - hidden**2)
            gradients = (obs.T @ upstream, upstream.sum(0), hidden.T @ grad, grad.sum(0))
            for weight, derivative in zip(self.weights, gradients):
                weight -= 0.035 * derivative


def reward(key, outcome, depth_mm):
    if outcome["obstacle_contacts"] or any(event_key != key for event_key, _ in outcome["events"]):
        return -2.0
    if not outcome["passed"]:
        return -1.0
    travel = outcome["peak_travel_mm"].get(key, 0)
    return 1.0 - 1.25 * max(travel - 3.45, 0.0) - 0.023 * abs(depth_mm)


_arms = {}


def worker_arm(timestep=TIMESTEP):
    if timestep not in _arms:
        _arms[timestep] = TrainingArm(timestep)
    return _arms[timestep]


def training_batch(task):
    place, seed, count, epsilon, weights = task
    arm = worker_arm()
    rng = np.random.default_rng(seed)
    network = QNetwork(rng, weights)
    arm.place(place)
    arm.start_at_key("5")
    feedback, probes = arm.calibrate()
    rollouts = []
    for _ in range(count):
        key = rng.choice(list(KEYS))
        if rng.random() < epsilon:
            action = rng.integers(len(DEPTHS_MM))
        else:
            action = network.choose(key, feedback)
        depth = DEPTHS_MM[action]
        arm.start_at_key(key)
        outcome = arm.tap(key, depth)
        rollouts.append((features(key, feedback), action, reward(key, outcome, depth),
                         outcome["passed"], key))
    return feedback, len(probes), rollouts


def load_network(path):
    data = json.loads(path.read_text())
    if data["model"] != MODEL_ID or data["depths_mm"] != DEPTHS_MM.tolist() or data["probes_mm"] != list(PROBES_MM):
        raise ValueError("Checkpoint does not match this rotary arm experiment")
    return QNetwork(None, data["weights"])


def evaluate(task):
    place, text, weights, timestep = task
    arm = worker_arm(timestep)
    arm.place(place)
    network = QNetwork(None, weights)
    result = {}
    for name in ("fixed_depth", "switch_rule", "neural_rl"):
        startup = arm.reset()
        if not startup["passed"]:
            raise RuntimeError("Startup was not clear")
        started = arm.data.time
        if name == "fixed_depth":
            feedback, probes = None, []
            choose = lambda key: DEPTH * 1000
        else:
            feedback, probes = arm.calibrate()
            if name == "switch_rule":
                choose = lambda key: rule_depth(feedback)
            else:
                choose = lambda key: DEPTHS_MM[network.choose(key, feedback)]
        time_calibrating = arm.data.time - started
        result[name] = {"feedback": feedback, "probes": probes,
                        "calibration_s": round(time_calibrating, 3), **arm.type_with(text, choose)}
    return {"placement": asdict(place), "sequence": text, "timestep_s": timestep, **result}


def train(pool, args):
    rng = np.random.default_rng(TRAIN_SEED)
    network = QNetwork(rng)
    places = placements(TRAIN_SEED, args.batches * args.scenes_per_batch)
    replay, history = [], []
    for i in range(args.batches):
        epsilon = max(0.30, 1.0 - i * 0.10)
        tasks = [(place, int(rng.integers(2**31)), args.rollouts_per_scene, epsilon, network.weights)
                 for place in places[i * args.scenes_per_batch:(i + 1) * args.scenes_per_batch]]
        rows = list(pool.map(training_batch, tasks))
        batch = [row for _, _, rollouts in rows for row in rollouts]
        replay.extend(batch)
        obs, actions, rewards, _, _ = zip(*replay)
        network.update(np.array(obs), np.array(actions), np.array(rewards), rng, iterations=700)
        entry = {"batch": i + 1, "epsilon": round(epsilon, 2), "rollouts": len(batch),
                 "probe_taps": sum(probes for _, probes, _ in rows),
                 "mean_reward": round(float(np.mean([row[2] for row in batch])), 4),
                 "exact": sum(row[3] for row in batch)}
        history.append(entry)
        print(json.dumps(entry), flush=True)
    checkpoint = {"model": MODEL_ID, "training_seed": TRAIN_SEED, "timestep_s": TIMESTEP,
                  "depths_mm": DEPTHS_MM.tolist(), "probes_mm": list(PROBES_MM),
                  "training_scenes": len(places), "training_rollouts": len(replay),
                  "rollouts_by_key": {key: sum(row[4] == key for row in replay) for key in KEYS},
                  "history": history, "weights": [w.tolist() for w in network.weights]}
    (args.output / "policy.json").write_text(json.dumps(checkpoint, indent=2) + "\n")
    return network


def summarize(rows):
    summary = {}
    for name in ("fixed_depth", "switch_rule", "neural_rl"):
        trials = [row[name] for row in rows]
        summary[name] = {
            "exact_strings": sum(trial["passed"] for trial in trials),
            "strings": len(trials),
            "exact_keys_before_abort": sum(tap["passed"] for trial in trials for tap in trial["taps"]),
            "requested_keys": sum(len(row["sequence"]) for row in rows),
            "bottom_out_taps": sum(max(tap["peak_travel_mm"].values(), default=0) >= 3.95
                                   for trial in trials for tap in trial["taps"]),
            "calibration_taps": sum(len(trial["probes"]) for trial in trials),
        }
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--checkpoint", type=Path, help="Evaluate a trained policy")
    parser.add_argument("--sequence", help="Run one string with a trained policy and live calibration")
    parser.add_argument("--stock-shell", action="store_true", help="Replay --sequence with Pollen's original shells")
    parser.add_argument("--x-mm", type=float, default=0, help="Hidden lateral keypad offset for --sequence")
    parser.add_argument("--y-mm", type=float, default=0, help="Hidden forward keypad offset for --sequence")
    parser.add_argument("--height-mm", type=float, default=0, help="Hidden keypad height error for --sequence")
    parser.add_argument("--yaw-deg", type=float, default=0, help="Hidden in-plane keypad rotation for --sequence")
    parser.add_argument("--view", action="store_true", help="Show --sequence in MuJoCo")
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--batches", type=int, default=10)
    parser.add_argument("--scenes-per-batch", type=int, default=20)
    parser.add_argument("--rollouts-per-scene", type=int, default=12)
    parser.add_argument("--test-scenes", type=int, default=16)
    args = parser.parse_args()
    if min(args.workers, args.batches, args.scenes_per_batch, args.rollouts_per_scene, args.test_scenes) < 1:
        parser.error("Counts must be positive")
    place = Placement(args.x_mm, args.y_mm, args.height_mm, args.yaw_deg)
    if not np.isfinite(list(asdict(place).values())).all():
        parser.error("Keypad offsets must be finite")
    if args.sequence is not None:
        if not args.checkpoint or not args.sequence or any(key not in KEYS for key in args.sequence):
            parser.error("--sequence requires --checkpoint and one or more digits or periods")
        arm = TrainingArm(stock_shell=args.stock_shell)
        arm.place(place)
        network = load_network(args.checkpoint)

        def run():
            startup = arm.reset()
            feedback, probes = arm.calibrate()
            result = arm.type_with(args.sequence, lambda key: DEPTHS_MM[network.choose(key, feedback)])
            print(json.dumps({"placement": asdict(place), "stock_shell": args.stock_shell, "startup": startup,
                              "probes": probes, "typing": result}, indent=2))
            return 0 if startup["passed"] and result["passed"] else 1

        return run_with_viewer(arm, run) if args.view else run()
    if args.view or args.stock_shell or place != Placement():
        parser.error("--view, --stock-shell, and keypad offsets require --sequence")
    args.output.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        network = load_network(args.checkpoint) if args.checkpoint else train(pool, args)
        rng = np.random.default_rng(TEST_SEED + 1)
        tasks = [(place, "".join(rng.permutation(list(KEYS))), network.weights, TIMESTEP)
                 for place in placements(TEST_SEED, args.test_scenes)]
        fine_tasks = [(place, text, weights, 0.0005) for place, text, weights, _ in tasks[:4]]
        tasks = [(Placement(), "0123456789.", network.weights, TIMESTEP), *tasks, *fine_tasks]
        rows = []
        for i, row in enumerate(pool.map(evaluate, tasks), 1):
            rows.append(row)
            print(f"Evaluated {i}/{len(tasks)} keypad placements", flush=True)
    report = {"mujoco": mujoco.__version__, "test_seed": TEST_SEED, "nominal_1ms": summarize(rows[:1]),
              "held_out_1ms": summarize(rows[1:1 + args.test_scenes]),
              "held_out_0_5ms": summarize(rows[1 + args.test_scenes:]), "trials": rows}
    (args.output / "evaluation.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({key: report[key] for key in ("nominal_1ms", "held_out_1ms", "held_out_0_5ms")}, indent=2))
    return int(not rows[0]["neural_rl"]["passed"])


if __name__ == "__main__":
    raise SystemExit(main())
