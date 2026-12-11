"""Learn a bounded press retry for all 11 keys in the CAD-backed Y/Z arm scene."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
import itertools
import json
from pathlib import Path

import mujoco
import numpy as np

from arm_yz import ANCHOR, KEYS, PINION_RADIUS, TypingArm, hm, offset, run_with_viewer
from probe_typing_shell import KeyEvents
from train_typing_policy import HIDDEN, MAX_CORRECTION, METRICS, STATE, fit_policy, neural_policy, score

LAYOUT = hm.TYPING_SHELL / "sim-layout.json"
EXPERIMENT = "sim-arm-yz-0123456789."
CANDIDATES = np.linspace(0, MAX_CORRECTION, 5)
TRAIN_SEED = 1826
TEST_SEED = 4242


@dataclass(frozen=True)
class Placement:
    x_mm: float = 0
    y_mm: float = 0
    z_mm: float = 0
    stiffness: float = 1
    actuation_mm: float = 2
    gain: float = 1


def placements(seed, count):
    rng = np.random.default_rng(seed)
    return [Placement(*sample) for sample in rng.uniform(
        [-1.0, -1.0, -2.2, 0.8, 1.8, 0.85],
        [1.0, 1.0, 4.2, 1.2, 2.25, 1.15],
        size=(count, 6),
    )]


def make_arm(layout, placement):
    mount = layout["mount"].copy()
    for coordinate in ("x_mm", "y_mm", "z_mm"):
        mount[coordinate] += getattr(placement, coordinate)
    arm = TypingArm({**layout, "mount": mount}, 0.001, cad_visuals=True)
    arm.params.key.actuation_mm = placement.actuation_mm
    for key in hm.geo.LAYOUT:
        joint = arm.model.joint(f"key_{key}").id
        arm.model.jnt_stiffness[joint] *= placement.stiffness
    arm.model.actuator_gainprm[arm.motor_ids, 0] *= placement.gain
    arm.model.actuator_biasprm[arm.motor_ids, 1] *= placement.gain
    return arm


def snapshot(arm):
    state = np.empty(mujoco.mj_stateSize(arm.model, STATE))
    mujoco.mj_getState(arm.model, arm.data, state, STATE)
    return state, arm.events.down.copy()


def restore(arm, saved):
    state, down = saved
    mujoco.mj_setState(arm.model, arm.data, state, STATE)
    arm.events = KeyEvents(arm.model, arm.params)
    arm.events.down = down.copy()


def observation(arm, key):
    i = arm.events.keys.index(key)
    tap = arm.taps[ANCHOR[key]]
    motor = 2 * tap["finger"]
    ctrl = arm.data.ctrl[arm.motor_ids]
    measured = arm.data.qpos[hm.motor_qpos_indices(arm.model)]
    error = ctrl - measured
    flex_error = (error[motor] - error[motor + 1]) / 2
    z_drive, z_qpos, _ = arm.axes["z"]
    height_error = arm.data.ctrl[z_drive] * PINION_RADIUS - arm.data.qpos[z_qpos]
    depth = -arm.data.qpos[arm.events.qpos[i]] * 1000
    return np.array([*[float(key == digit) for digit in KEYS],
                     np.clip(depth / 4, 0, 1), np.clip(flex_error / 0.1, -1, 1),
                     np.clip(height_error / 0.001, -1, 1)])


def examples(task):
    layout, placement = task
    arm = make_arm(layout, placement)
    if not arm.reset()["passed"]:
        return []
    home = snapshot(arm)
    row_states = {}
    output = []
    for key in KEYS:
        row = offset(key)
        if row not in row_states:
            restore(arm, home)
            arm.prepare_row(key)
            row_states[row] = None if arm.events.events else snapshot(arm)
        state = row_states[row]
        if state is None:
            continue
        restore(arm, state)
        arm.nominal_press(key)
        if arm.events.events or arm.events.down.any():
            continue
        obs = observation(arm, key)
        pressed = snapshot(arm)
        candidates = []
        for correction in CANDIDATES:
            restore(arm, pressed)
            if correction > 0:
                arm.finger_pose(key, "flex_press", correction)
            arm.release(key)
            result = arm.events.report(key)
            travel = result["peak_travel_mm"].get(key, 0)
            if result["passed"]:
                cost = abs(travel - 2.85) / 4 + 0.18 * correction / MAX_CORRECTION
                candidates.append((cost, correction))
        if candidates:
            output.append((key, obs, min(candidates)[1]))
    return output


def checkpoint_retry(checkpoint):
    if checkpoint["layout_id"] != EXPERIMENT or checkpoint["keys"] != KEYS:
        raise ValueError("Checkpoint does not match the 11-key Y/Z arm")
    policy = neural_policy(checkpoint)
    return lambda arm, key: policy(observation(arm, key))


def trial_row(task):
    layout, placement, sequences, checkpoint, nominal = task
    arm = make_arm(layout, placement)
    startup = arm.reset()
    home = snapshot(arm)
    policies = {"neural": checkpoint_retry(checkpoint)}
    if not nominal:
        policies.update({"scripted": None, "fixed_retry": lambda arm, key: 0.0325})
    trials = []
    for sequence in sequences:
        entry = {"sequence": sequence}
        for name, retry in policies.items():
            restore(arm, home)
            result = arm.type(sequence, retry=retry)
            entry[name] = {**score(result, sequence), "time_s": result["time_s"]}
            if not result["passed"]:
                entry[name]["events"] = result["events"]
        trials.append(entry)
    return {"placement": asdict(placement), "startup": startup, "trials": trials}


def summarize(rows, methods):
    trials = [trial for scene in rows for trial in scene["trials"]]
    return {"trials": len(trials),
            **{name: {metric: sum(trial[name][metric] for trial in trials) for metric in METRICS}
               for name in methods}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=hm.ROOT / "results" / "m5" / "arm-yz")
    parser.add_argument("--checkpoint", type=Path, help="Evaluate an existing arm checkpoint")
    parser.add_argument("--sequence", help="Type a sequence at the nominal mount with --checkpoint")
    parser.add_argument("--height-mm", type=float, default=0, help="Simulated palm-height error for --sequence")
    parser.add_argument("--view", action="store_true", help="Animate the selected sequence")
    parser.add_argument("--train-scenes", type=int, default=36)
    parser.add_argument("--test-scenes", type=int, default=12)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    if min(args.train_scenes, args.test_scenes, args.workers) < 1:
        parser.error("scene and worker counts must be positive")
    if (args.view or args.height_mm) and args.sequence is None:
        parser.error("--view and --height-mm require --sequence")
    if not np.isfinite(args.height_mm):
        parser.error("--height-mm must be finite")
    layout = json.loads(LAYOUT.read_text())
    checkpoint = json.loads(args.checkpoint.read_text()) if args.checkpoint else None
    if args.sequence is not None:
        if checkpoint is None or not args.sequence or any(key not in KEYS for key in args.sequence):
            parser.error("--sequence requires a checkpoint and one or more digits or periods")
        arm = make_arm(layout, Placement(z_mm=args.height_mm))

        def run():
            startup = arm.reset()
            result = arm.type(args.sequence, retry=checkpoint_retry(checkpoint))
            print(json.dumps({"startup": startup, "typing": result}, indent=2))
            return 0 if startup["passed"] and result["passed"] else 1

        return run_with_viewer(arm, run) if args.view else run()

    args.output.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        if checkpoint is None:
            rows = []
            tasks = [(layout, scene) for scene in placements(TRAIN_SEED, args.train_scenes)]
            for i, batch in enumerate(pool.map(examples, tasks), 1):
                rows.extend(batch)
                if i % 6 == 0 or i == len(tasks):
                    print(f"Collected arm rollouts from {i}/{len(tasks)} training placements", flush=True)
            if not rows:
                raise RuntimeError("No successful training corrections were found")
            keys, obs, targets = zip(*rows)
            weights = fit_policy(np.array(obs), np.array(targets))
            checkpoint = {
                "layout_id": EXPERIMENT, "keys": KEYS, "hidden_units": HIDDEN, "input_count": len(obs[0]),
                "max_correction_rad": MAX_CORRECTION, "train_seed": TRAIN_SEED,
                "train_scenes": args.train_scenes, "examples": len(rows),
                "examples_by_key": {key: keys.count(key) for key in KEYS},
                "weights": weights.tolist(),
            }
            (args.output / "policy.json").write_text(json.dumps(checkpoint, indent=2) + "\n")
        rng = np.random.default_rng(TEST_SEED + 1)
        fixed_strings = ["0123456789.", "9.090", "55..11"]
        held_out = []
        for place in placements(TEST_SEED, args.test_scenes):
            strings = ["".join(rng.choice(list(KEYS), size=n)) for n in (3, 5)]
            held_out.append((layout, place, [*KEYS, *strings], checkpoint, False))
        nominal_sequences = [*KEYS, *map("".join, itertools.product(KEYS, repeat=2)), *fixed_strings]
        # Use several nominal jobs so complete pair coverage can run in parallel.
        nominal_tasks = [(layout, Placement(), nominal_sequences[i::args.workers], checkpoint, True)
                         for i in range(args.workers) if nominal_sequences[i::args.workers]]
        results = []
        for i, row in enumerate(pool.map(trial_row, [*held_out, *nominal_tasks]), 1):
            results.append(row)
            print(f"Evaluated {i}/{len(held_out) + len(nominal_tasks)} arm batches", flush=True)
    held_out_rows = results[:len(held_out)]
    nominal = results[len(held_out):]
    summary = {"nominal": summarize(nominal, ["neural"]),
               "held_out": summarize(held_out_rows, ["scripted", "fixed_retry", "neural"])}
    report = {"mujoco": mujoco.__version__, "test_seed": TEST_SEED, "summary": summary,
              "nominal": nominal, "held_out": held_out_rows}
    (args.output / "evaluation.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
