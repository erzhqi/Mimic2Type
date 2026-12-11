"""Train switch-only selection of per-key XY corrections on rotated numpads."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
import itertools
import json
from pathlib import Path

import mujoco
import numpy as np

from arm_yz import ANCHOR, KEYS, PINION_RADIUS, TypingArm, hm, offset
from train_arm_policy import LAYOUT, restore, snapshot
from train_keypad_calibration import HIDDEN, SWITCH_LABELS, batches, fit, network

SCHEMA = "switch-only-xyz-yaw-v2"
# Bounded command profiles relative to the existing scripted tap poses.
PROFILES = tuple(itertools.product((0.0, -8.0, 8.0), (0.0, -2.5, 2.5)))
TEACHER_KEYS = "07913.5"
SEQUENCES = ("0123456789.", "9.13750")
NOMINAL_PROBES = "79135."
NUDGES = ((".", -3.0, 0.0), (".", 3.0, 0.0))


@dataclass(frozen=True)
class Placement:
    x_mm: float
    y_mm: float
    yaw_deg: float


def sampled_placements(seed, count, stress=False):
    rng = np.random.default_rng(seed)
    low, high = (6.5, 11.5) if stress else (3.0, 10.0)
    amplitudes = rng.uniform(low, high, count)
    yaw = amplitudes * np.where(np.arange(count) % 2 == 0, -1, 1)
    x_limit = 3.5 if stress else 2.0
    xy = rng.uniform([-x_limit, -0.8], [x_limit, 0.8], size=(count, 2))
    return [Placement(x, y, angle) for (x, y), angle in zip(xy, yaw)]


def tap_map(profile):
    degrees, translation = profile
    theta = np.deg2rad(degrees)
    c, s = np.cos(theta), np.sin(theta)
    commands = {}
    for key in KEYS:
        # Define an action library using the nominal tap grid, independent of the observed pad pose.
        x = hm.geo.key_center(ANCHOR[key])[0]
        y = hm.geo.key_center(key)[1]
        dx = (c - 1) * x - s * y + translation
        dy = s * x + (c - 1) * y
        row = -1000 * offset(key)
        commands[key] = (float(np.clip(dx, -5, 5)), float(np.clip(dy, -20.8 - row, 40.8 - row)))
    return commands


COMMANDS = tuple(tap_map(profile) for profile in PROFILES)


def exact(key, events):
    return events == [[key, "down"], [key, "up"]]


def probe_trace(tap):
    history = [(key, 0.0, 0.0, tap(key, 0.0, 0.0)) for key in NOMINAL_PROBES]
    failed = [key for key, _, _, events in history if not exact(key, events)]
    if failed:
        history.extend((key, x, y, tap(key, x, y)) for key, x, y in NUDGES)
    return history, failed


def features(history):
    inputs = []
    for key, x, y, events in history:
        first_down = next((name for name, edge in events if edge == "down"), None)
        inputs.extend((x / 5, y / 3, float(exact(key, events)),
                       float([key, "down"] in events), float([key, "up"] in events),
                       min(len(events), 4) / 4))
        inputs.extend(float(first_down == label) for label in SWITCH_LABELS)
    return np.asarray(inputs)


def calibrate(tap, checkpoint):
    """The callback exposes requested commands and switch edges, with no pose input."""
    if checkpoint["schema"] != SCHEMA:
        raise ValueError("Expected a switch-only yaw checkpoint")
    history, failed = probe_trace(tap)
    if not failed:
        return 0, history, []
    _, logits = network(np.array(checkpoint["weights"]), features(history), HIDDEN, len(PROFILES))
    ranked = np.argsort(-logits, kind="stable")
    # Confirm the best-ranked correction on one previously missed key.
    # If it fails, try the next nonzero candidate within the same probe budget.
    key = failed[0]
    confirmation = []
    candidates = [int(i) for i in ranked if i != 0][:2]
    for i in candidates:
        x, y = COMMANDS[i][key]
        events = tap(key, x, y)
        confirmation.append((i, key, x, y, events))
        if exact(key, events):
            return i, history, confirmation
    return candidates[0], history, confirmation


def make_arm(layout, placement):
    hidden_pad_pose = (placement.x_mm, placement.y_mm, placement.yaw_deg)
    return TypingArm(layout, 0.001, cad_visuals=True, xyz=True, keypad_pose=hidden_pad_pose)


def tap_callback(arm):
    def tap(key, x, y):
        return arm.type(key, alignment={key: (x, y)})["events"]
    return tap


def teacher_tap(arm, home, key, xy):
    """Settle the stages at their commanded targets before scoring the simulated contact."""
    restore(arm, home)
    x_mm, y_mm = xy
    for axis, target in (("x", x_mm / 1000), ("y", -offset(key) + y_mm / 1000), ("z", 0)):
        actuator, position, velocity = arm.axes[axis]
        arm.data.qpos[position] = target
        arm.data.qvel[velocity] = 0
        arm.data.ctrl[actuator] = target / PINION_RADIUS
    mujoco.mj_forward(arm.model, arm.data)
    arm.nominal_press(key)
    arm.release(key)
    return arm.events.report(key)["passed"]


def collect(task):
    layout, placement = task
    arm = make_arm(layout, placement)
    if not arm.reset()["passed"]:
        raise RuntimeError("Calibration needs a clean raised home")
    home = snapshot(arm)
    history, failed = probe_trace(tap_callback(arm))
    if not failed:
        return None
    scores = [sum(teacher_tap(arm, home, key, commands[key]) for key in TEACHER_KEYS)
              for commands in COMMANDS]
    finalists = np.flatnonzero(np.array(scores) == max(scores))
    # Break ties by applying small bounded command disturbances and counting clean switch pairs.
    weights = np.zeros(len(COMMANDS))
    for i in finalists:
        commands = COMMANDS[i]
        robust = sum(teacher_tap(arm, home, key, (float(np.clip(commands[key][0] + delta, -5, 5)),
                                                  commands[key][1]))
                     for key in "790." for delta in (-1, 1))
        yaw, x = PROFILES[i]
        weights[i] = np.exp(robust - abs(yaw) / 20 - abs(x) / 10)
    return features(history), weights / weights.sum()


def evaluate(task):
    layout, placement, checkpoint = task
    arm = make_arm(layout, placement)
    startup = arm.reset()
    home = snapshot(arm)
    choice, probes, confirmations = calibrate(tap_callback(arm), checkpoint)
    adaptive = {seq: arm.type(seq, alignment=COMMANDS[choice]) for seq in SEQUENCES}
    restore(arm, home)
    baseline = {seq: arm.type(seq) for seq in SEQUENCES}
    return {"placement": asdict(placement), "startup": startup, "profile": PROFILES[choice],
            "alignment_mm": COMMANDS[choice], "probes": probes, "confirmations": confirmations,
            "sequences": {seq: {"uncalibrated": baseline[seq], "calibrated": adaptive[seq]} for seq in SEQUENCES}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=hm.ROOT / "results" / "m5" / "xyz-yaw-calibration")
    parser.add_argument("--train-scenes", type=int, default=32)
    parser.add_argument("--test-scenes", type=int, default=16)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--yaw-deg", type=float, help="Inject a hidden yaw to demonstrate calibration")
    parser.add_argument("--x-mm", type=float, default=0, help="Hidden X offset for the demo")
    parser.add_argument("--y-mm", type=float, default=0, help="Hidden Y offset for the demo")
    args = parser.parse_args()
    if min(args.train_scenes, args.test_scenes, args.workers) < 1:
        parser.error("scene and worker counts must be positive")
    layout = json.loads(LAYOUT.read_text())
    checkpoint = json.loads(args.checkpoint.read_text()) if args.checkpoint else None
    if args.yaw_deg is not None:
        if checkpoint is None or not np.isfinite([args.x_mm, args.y_mm, args.yaw_deg]).all():
            parser.error("demo requires a checkpoint and a finite pose")
        row = evaluate((layout, Placement(args.x_mm, args.y_mm, args.yaw_deg), checkpoint))
        print(json.dumps(row, indent=2))
        return 0 if all(r["calibrated"]["passed"] for r in row["sequences"].values()) else 1
    args.output.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        if checkpoint is None:
            data = batches(pool, collect, [(layout, p) for p in sampled_placements(3197, args.train_scenes, stress=True)],
                           "Collected yaw calibration experience from")
            failures = [sample for sample in data if sample is not None]
            if not failures:
                raise RuntimeError("Training placements produced no nominal switch failures")
            inputs, targets = map(np.stack, zip(*failures))
            checkpoint = {"schema": SCHEMA, "training_placements": len(data), "correction_examples": len(failures),
                          "hidden_units": HIDDEN, "profiles": PROFILES, "weights": fit(inputs, targets, reg=0.015).tolist()}
            (args.output / "policy.json").write_text(json.dumps(checkpoint, indent=2) + "\n")
        tasks = [(layout, p, checkpoint) for p in sampled_placements(9917, args.test_scenes)]
        rows = batches(pool, evaluate, tasks, "Verified yaw calibration on")
        stress = batches(pool, evaluate, [
            (layout, p, checkpoint) for p in sampled_placements(2846, 12, stress=True)],
            "Stress-tested")

    def summarize(cases):
        results = [result for row in cases for result in row["sequences"].values()]
        return {"trials": len(results), "placements": len(cases), "max_probes": max(
            len(row["probes"]) + len(row["confirmations"]) for row in cases),
            **{name: sum(r[name]["passed"] for r in results) for name in ("uncalibrated", "calibrated")}}

    summary = {"held_out": summarize(rows), "stress": summarize(stress)}
    (args.output / "evaluation.json").write_text(json.dumps(
        {"summary": summary, "cases": rows, "stress_cases": stress}, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
