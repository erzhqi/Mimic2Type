"""Train an XYZ arm's session X correction from switch events alone."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
import json
from pathlib import Path

import numpy as np
from scipy.optimize import minimize
from scipy.special import logsumexp

from arm_yz import TypingArm, hm
from train_arm_policy import LAYOUT, restore, snapshot

CANDIDATES = (0.0, -2.5, 2.5, -5.0, 5.0)
PROBES = (("3", 0.0), ("7", 0.0), (".", 0.0), ("3", -4.0), ("7", 4.0))
TRAIN_KEYS = "1379."
EVAL_KEYS = ("0123456789.", "9.0327")
HIDDEN = 8
SCHEMA = "switch-only-xyz-x-v2"
SWITCH_LABELS = ("NumLock", "/", "*", "-", "7", "8", "9", "+", "4", "5", "6", "1", "2", "3", "Enter", "0", ".")


@dataclass(frozen=True)
class Placement:
    x_mm: float
    y_mm: float
    z_mm: float


def sample_placements(seed, count):
    rng = np.random.default_rng(seed)
    inner = count // 2
    left = (count - inner) // 2
    right = count - inner - left
    offsets = np.concatenate((rng.uniform(-7.0, -4.9, left), rng.uniform(-4.9, 4.9, inner),
                              rng.uniform(4.9, 7.0, right)))
    rng.shuffle(offsets)
    return [Placement(x, y, z) for x, (y, z) in
            zip(offsets, rng.uniform(-0.5, 0.5, size=(count, 2)))]


def features(probes):
    """Use only requested key, issued offsets, and ordered key edges."""
    values = []
    for key, x_mm, events in probes:
        target = [[key, "down"], [key, "up"]]
        values.extend((x_mm / 5, float(events == target),
                       float([key, "down"] in events), float([key, "up"] in events),
                       float(any(observed != key for observed, _ in events)),
                       min(4, len(events)) / 4))
        first_down = next((observed for observed, edge in events if edge == "down"), None)
        values.extend(float(first_down == candidate) for candidate in SWITCH_LABELS)
    return np.array(values)


def needs_correction(probes):
    return any(x_mm == 0 and events != [[key, "down"], [key, "up"]]
               for key, x_mm, events in probes)


def network(weights, inputs, hidden_units, action_count=len(CANDIDATES)):
    first, bias, last, final_bias = unpack(weights, inputs.shape[-1], hidden_units, action_count)
    hidden = np.tanh(inputs @ first + bias)
    return hidden, hidden @ last + final_bias


def unpack(weights, input_count, hidden_units, action_count=len(CANDIDATES)):
    end_first = input_count * hidden_units
    end_bias = end_first + hidden_units
    end_last = end_bias + hidden_units * action_count
    return (weights[:end_first].reshape(input_count, hidden_units), weights[end_first:end_bias],
            weights[end_bias:end_last].reshape(hidden_units, action_count), weights[end_last:])


def fit(inputs, targets, reg=0.025):
    rng = np.random.default_rng(8034)
    action_count = targets.shape[1]
    shape = HIDDEN * (inputs.shape[1] + 1 + action_count) + action_count

    def loss(weights):
        _, _, last, _ = unpack(weights, inputs.shape[1], HIDDEN, action_count)
        hidden, logits = network(weights, inputs, HIDDEN, action_count)
        log_probs = logits - logsumexp(logits, axis=1, keepdims=True)
        errors = (np.exp(log_probs) - targets) / len(targets)
        hidden_error = (errors @ last.T) * (1 - hidden ** 2)
        gradient = np.concatenate(((inputs.T @ hidden_error).ravel(), hidden_error.sum(0),
                                   (hidden.T @ errors).ravel(), errors.sum(0)))
        return (-np.sum(log_probs * targets) / len(targets) + reg * (weights @ weights) / 2,
                gradient + reg * weights)

    return minimize(loss, rng.normal(0, 0.08, shape), jac=True, method="L-BFGS-B",
                    options={"maxiter": 250}).x


def calibrate(tap, checkpoint):
    """The tap callback is the controller's only interface to its surroundings."""
    if checkpoint["schema"] != SCHEMA:
        raise ValueError("Expected an XYZ switch-only calibration checkpoint")
    history = [(key, x_mm, tap(key, x_mm)) for key, x_mm in PROBES]
    if not needs_correction(history):
        return 0.0, history
    _, logits = network(np.array(checkpoint["weights"]), features(history), checkpoint["hidden_units"])
    return CANDIDATES[int(np.argmax(logits))], history


def arm_at(layout, placement):
    mount = layout["mount"].copy()
    for field, value in asdict(placement).items():
        mount[field] += value
    return TypingArm({**layout, "mount": mount}, 0.001, cad_visuals=True, xyz=True)


def trial(arm, home, keys, x_mm):
    restore(arm, home)
    arm.move("x", x_mm / 1000)
    return arm.type(keys)


def tap_callback(arm):
    def tap(key, x_mm):
        arm.move("x", x_mm / 1000)
        return arm.type(key)["events"]

    return tap


def collect(task):
    layout, placement = task
    arm = arm_at(layout, placement)
    if not arm.reset()["passed"]:
        raise RuntimeError("Arm homing produced switch events in a training case")
    home = snapshot(arm)
    tap = tap_callback(arm)
    history = [(key, x_mm, tap(key, x_mm)) for key, x_mm in PROBES]
    if not needs_correction(history):
        return None
    # A teacher evaluates actual key outcomes at each correction. It has no mount coordinates.
    # Use individual trials so one failure cannot hide a later key's outcome.
    scores = [sum(trial(arm, home, key, x_mm)["passed"] for key in TRAIN_KEYS)
              for x_mm in CANDIDATES]
    best = max(scores)
    # Reward every best-performing correction, with a preference for less movement.
    targets = np.array([np.exp(-abs(x_mm) / 2.0) if n == best else 0
                        for x_mm, n in zip(CANDIDATES, scores)])
    return features(history), targets / targets.sum()


def evaluate(task):
    layout, placement, checkpoint = task
    arm = arm_at(layout, placement)
    startup = arm.reset()
    home = snapshot(arm)
    correction, observations = calibrate(tap_callback(arm), checkpoint)
    # Retain live state from the last probe and keep this correction for both strings.
    arm.move("x", correction / 1000)
    calibrated = {sequence: arm.type(sequence) for sequence in EVAL_KEYS}
    restore(arm, home)
    uncalibrated = {sequence: arm.type(sequence) for sequence in EVAL_KEYS}
    matches = {sequence: {"uncalibrated": uncalibrated[sequence],
                          "calibrated": calibrated[sequence]} for sequence in EVAL_KEYS}
    return {"placement": asdict(placement), "startup": startup, "probes": observations,
            "correction_mm": correction, "sequences": matches}


def batches(pool, fn, tasks, label):
    output = []
    for number, row in enumerate(pool.map(fn, tasks), 1):
        output.append(row)
        if number % 4 == 0 or number == len(tasks):
            print(f"{label} {number}/{len(tasks)} placements", flush=True)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=hm.ROOT / "results" / "m5" / "xyz-calibration")
    parser.add_argument("--train-scenes", type=int, default=32)
    parser.add_argument("--test-scenes", type=int, default=16)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--mount-x-mm", type=float, help="Simulate an unseen lateral offset and run one demo")
    args = parser.parse_args()
    if min(args.train_scenes, args.test_scenes, args.workers) < 1:
        parser.error("scene and worker counts must be positive")
    layout = json.loads(LAYOUT.read_text())
    checkpoint = json.loads(args.checkpoint.read_text()) if args.checkpoint else None
    if args.mount_x_mm is not None:
        if checkpoint is None or not -7 <= args.mount_x_mm <= 7:
            parser.error("demo requires a checkpoint and a simulated offset between -7 and 7 mm")
        result = evaluate((layout, Placement(args.mount_x_mm, 0, 0), checkpoint))
        print(json.dumps(result, indent=2))
        return 0 if all(row["calibrated"]["passed"] for row in result["sequences"].values()) else 1

    args.output.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        if checkpoint is None:
            collected = batches(pool, collect, [(layout, p) for p in sample_placements(320, args.train_scenes)],
                                "Collected calibration experience from")
            failures = [row for row in collected if row is not None]
            if not failures:
                raise RuntimeError("Training placements produced no nominal probe failures")
            inputs, targets = map(np.stack, zip(*failures))
            weights = fit(inputs, targets)
            checkpoint = {"schema": SCHEMA, "hidden_units": HIDDEN,
                          "training_placements": len(collected), "correction_examples": len(inputs),
                          "probes": PROBES, "correction_candidates_mm": CANDIDATES, "weights": weights.tolist()}
            (args.output / "policy.json").write_text(json.dumps(checkpoint, indent=2) + "\n")
        placements = sample_placements(1791, args.test_scenes)
        rows = batches(pool, evaluate, [(layout, p, checkpoint) for p in placements], "Evaluated")
    trials = [trial for row in rows for trial in row["sequences"].values()]
    summary = {"trials": len(trials), **{
        name: sum(trial[name]["passed"] for trial in trials) for name in ("uncalibrated", "calibrated")}}
    (args.output / "evaluation.json").write_text(json.dumps({"summary": summary, "cases": rows}, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
