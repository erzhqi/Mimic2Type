"""Train and evaluate a bounded neural press correction in the typing-shell scene."""

import argparse
from dataclasses import asdict, dataclass
import itertools
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import least_squares

import hand_model as hm
from probe_typing_shell import KeyEvents

KEYS = "12345"
MAX_CORRECTION = 0.065
TEACHER_ACTIONS = np.array([0, -0.0325, 0.0325, -MAX_CORRECTION, MAX_CORRECTION])
LAYOUT = hm.TYPING_SHELL / "sim-layout.json"
STATE = mujoco.mjtState.mjSTATE_INTEGRATION
HIDDEN = 8
METRICS = ("exact", "wrong_key_downs", "missing_key_downs", "extra_requested_key_downs",
           "missing_key_ups", "near_bottom_out_trials")


@dataclass(frozen=True)
class Placement:
    x_mm: float = 0
    y_mm: float = 0
    z_mm: float = 0
    spring_scale: float = 1
    actuation_mm: float = 2
    gain_scale: float = 1


def placements(seed, count):
    rng = np.random.default_rng(seed)
    return [Placement(*row) for row in rng.uniform(
        [-1.25, -1.25, -3.5, 0.75, 1.8, 0.8],
        [1.25, 1.25, 3.5, 1.3, 2.25, 1.2],
        size=(count, 6),
    )]


class TypingScene:
    def __init__(self, layout, placement):
        mount = hm.Mount(**layout["mount"])
        mount.x_mm += placement.x_mm
        mount.y_mm += placement.y_mm
        mount.z_mm += placement.z_mm
        params = hm.SimParams()
        params.servo.kp_nm_per_rad *= placement.gain_scale
        spec = hm.build_spec(params, mount, typing_shell=True)
        for key in hm.geo.LAYOUT:
            spec.joint(f"key_{key}").stiffness *= placement.spring_scale
        params.key.actuation_mm = placement.actuation_mm
        self.model = spec.compile()
        self.params = params
        self.data = mujoco.MjData(self.model)
        self.motor_qpos = hm.motor_qpos_indices(self.model)
        self.taps = {tap["key"]: tap for tap in layout["taps"]}
        self.home = np.concatenate([hm.motors_from(layout["homes"][str(f)]["flex"],
                                                   layout["homes"][str(f)]["abd"])
                                    for f in range(hm.FINGERS)])
        self.recorder = KeyEvents(self.model, params)
        hm.zero_state(self.model, self.data)
        self.step(self.home)
        self.startup = self.recorder.report(())

    def state(self):
        state = np.empty(mujoco.mj_stateSize(self.model, STATE))
        mujoco.mj_getState(self.model, self.data, state, STATE)
        return state, self.recorder.down.copy()

    def restore(self, snapshot):
        state, down = snapshot
        mujoco.mj_setState(self.model, self.data, state, STATE)
        self.recorder = KeyEvents(self.model, self.params)
        self.recorder.down = down.copy()

    def step(self, goal, hold=0.45):
        ranges = self.model.actuator_ctrlrange
        self.recorder.step(self.model, self.data, np.clip(goal, ranges[:, 0], ranges[:, 1]), hold)

    def pose(self, key, phase, correction=0):
        tap = self.taps[key]
        i = 2 * tap["finger"]
        flex = tap[phase]
        abd = tap["abd"]
        if phase == "flex_press":
            lo, hi = self.model.actuator_ctrlrange[i:i + 2].T
            lower = max(lo[0] - abd, abd - hi[1])
            upper = min(hi[0] - abd, abd - lo[1])
            flex = np.clip(flex + np.clip(correction, -MAX_CORRECTION, MAX_CORRECTION), lower, upper)
        goal = self.home.copy()
        goal[i:i + 2] = hm.motors_from(flex, abd)
        return goal

    def begin(self, key):
        self.step(self.pose(key, "flex_lift"))
        self.step(self.pose(key, "flex_approach"))
        self.step(self.pose(key, "flex_press"), hold=0.22)
        i = self.recorder.keys.index(key)
        motor = 2 * self.taps[key]["finger"]
        tracking_error = self.data.ctrl - self.data.qpos[self.motor_qpos]
        flex_error = (tracking_error[motor] - tracking_error[motor + 1]) / 2
        travel = -1000 * self.data.qpos[self.recorder.qpos[i]]
        return np.array([*[float(key == k) for k in KEYS],
                         np.clip(travel / 4, 0, 1), np.clip(flex_error / 0.10, -1, 1),
                         float(self.recorder.down[i])])

    def finish(self, key, correction, lift=True):
        self.step(self.pose(key, "flex_press", correction), hold=0.23)
        self.step(self.pose(key, "flex_approach"))
        if lift:
            self.step(self.pose(key, "flex_lift"))

    def trial(self, sequence, policy):
        prior_finger = None
        for key in sequence:
            finger = self.taps[key]["finger"]
            events_before_tap = len(self.recorder.events)
            if prior_finger is not None and finger != prior_finger:
                self.step(self.home)
            observation = self.begin(key)
            correction = policy(observation) if len(self.recorder.events) == events_before_tap else 0
            self.finish(key, correction)
            prior_finger = finger
        self.step(self.home)
        return self.recorder.report(sequence)


def teacher_examples(layout, cases):
    observations, corrections = [], []
    for index, placement in enumerate(cases):
        scene = TypingScene(layout, placement)
        home = scene.state()
        for key in KEYS:
            scene.restore(home)
            observation = scene.begin(key)
            snapshot = scene.state()
            prefix = scene.recorder.events.copy()
            if prefix not in ([], [[key, "down"]]):
                continue
            scores = []
            for correction in TEACHER_ACTIONS:
                scene.restore(snapshot)
                scene.recorder.events = prefix.copy()
                scene.finish(key, correction, lift=False)
                result = scene.recorder.report(key)
                travel = result["peak_travel_mm"].get(key, 0)
                # Favor exact switch events, then adequate travel away from bottom-out.
                loss = 3 * (not result["passed"]) + abs(travel - 2.9) / 4 + 0.15 * abs(correction) / MAX_CORRECTION
                scores.append(loss)
            observations.append(observation)
            corrections.append(TEACHER_ACTIONS[np.argmin(scores)])
        if (index + 1) % 5 == 0:
            print(f"Collected teaching rollouts for {index + 1}/{len(cases)} placements", flush=True)
    return np.array(observations), np.array(corrections)


def network_output(weights, observations, hidden):
    inputs = observations.shape[-1]
    first = weights[:hidden * inputs].reshape(inputs, hidden)
    bias = weights[hidden * inputs:hidden * (inputs + 1)]
    final = weights[hidden * (inputs + 1):-1]
    return np.tanh(np.tanh(observations @ first + bias) @ final + weights[-1])


def fit_policy(observations, corrections):
    def loss(weights):
        prediction = network_output(weights, observations, HIDDEN)
        return np.r_[prediction - corrections / MAX_CORRECTION, 0.12 * weights]

    rng = np.random.default_rng(715)
    initial = rng.normal(0, 0.18, HIDDEN * (observations.shape[1] + 2) + 1)
    return least_squares(loss, initial, max_nfev=240).x


def neural_policy(checkpoint):
    weights = np.array(checkpoint["weights"])
    hidden = checkpoint["hidden_units"]
    bound = checkpoint["max_correction_rad"]

    def predict(obs):
        return float(bound * network_output(weights, obs, hidden))

    return predict


def score(result, sequence):
    expected = set(sequence)
    neighbors = sum(edge == "down" and key not in expected for key, edge in result["events"])
    down = [key for key, edge in result["events"] if edge == "down"]
    up = [key for key, edge in result["events"] if edge == "up"]
    return {"exact": int(result["passed"]), "wrong_key_downs": neighbors,
            "missing_key_downs": sum(max(0, sequence.count(k) - down.count(k)) for k in expected),
            "extra_requested_key_downs": sum(max(0, down.count(k) - sequence.count(k)) for k in expected),
            "missing_key_ups": sum(max(0, down.count(k) - up.count(k)) for k in set(down)),
            "near_bottom_out_trials": int(max(result["peak_travel_mm"].values(), default=0) >= 3.9)}


def evaluate(layout, policy, cases, seed):
    rng = np.random.default_rng(seed)
    policies = {"scripted": lambda obs: 0, "fixed_deeper": lambda obs: 0.0325, "neural": policy}
    nominal = ["".join(seq) for length in (1, 2) for seq in itertools.product(KEYS, repeat=length)]
    rows = []
    for index, placement in enumerate([Placement(), *cases]):
        scene = TypingScene(layout, placement)
        home = scene.state()
        sequences = nominal if index == 0 else [
            *KEYS, *("".join(rng.choice(list(KEYS), size=n)) for n in (3, 4, 5))]
        trials = []
        for text in sequences:
            trial = {"sequence": text}
            for name, strategy in policies.items():
                scene.restore(home)
                result = scene.trial(text, strategy)
                trial[name] = score(result, text)
                if not result["passed"]:
                    trial[name]["events"] = result["events"]
            trials.append(trial)
        rows.append({"placement": asdict(placement), "startup_events": scene.startup["events"],
                     "startup_passed": scene.startup["passed"], "trials": trials})
        if index and index % 4 == 0:
            print(f"Evaluated {index}/{len(cases)} held-out placements", flush=True)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("results/m5/typing-shell"))
    parser.add_argument("--train-scenes", type=int, default=30)
    parser.add_argument("--test-scenes", type=int, default=16)
    parser.add_argument("--checkpoint", type=Path, help="Evaluate an existing checkpoint without retraining")
    parser.add_argument("--sequence", help="Run one sequence of digits 1–5 with --checkpoint at the nominal mount")
    args = parser.parse_args()
    if args.train_scenes < 1 or args.test_scenes < 1:
        parser.error("scene counts must be positive")
    layout = json.loads(LAYOUT.read_text())
    if args.sequence:
        if not args.checkpoint or any(key not in KEYS for key in args.sequence):
            parser.error("--sequence requires --checkpoint and uses digits 1–5")
        checkpoint = json.loads(args.checkpoint.read_text())
        scene = TypingScene(layout, Placement())
        result = scene.trial(args.sequence, neural_policy(checkpoint))
        print(json.dumps({"sequence": args.sequence, "startup": scene.startup, "typing": result}, indent=2))
        return 0 if result["passed"] else 1
    args.output.mkdir(parents=True, exist_ok=True)
    if args.checkpoint:
        checkpoint = json.loads(args.checkpoint.read_text())
    else:
        obs, corrections = teacher_examples(layout, placements(715, args.train_scenes))
        weights = fit_policy(obs, corrections)
        checkpoint = {
            "layout_id": layout["layout_id"], "hidden_units": HIDDEN, "input_count": obs.shape[1],
            "max_correction_rad": MAX_CORRECTION, "train_seed": 715, "train_scenes": args.train_scenes,
            "examples": len(obs), "weights": weights.tolist(),
        }
        (args.output / "policy.json").write_text(json.dumps(checkpoint, indent=2) + "\n")
    rows = evaluate(layout, neural_policy(checkpoint), placements(842, args.test_scenes), 1169)
    summary = {}
    for split, placements_used in (("nominal", rows[:1]), ("held_out", rows[1:])):
        trials = [trial for row in placements_used for trial in row["trials"]]
        summary[split] = {
            "trials": len(trials),
            **{name: {metric: sum(trial[name][metric] for trial in trials)
                      for metric in METRICS}
               for name in ("scripted", "fixed_deeper", "neural")},
        }
    result = {"mujoco": mujoco.__version__, "layout_id": layout["layout_id"], "test_seed": 842,
              "correction_gate": "no switch edges during the current nominal tap",
              "sequence_seed": 1169, "summary": summary, "placements": rows}
    (args.output / "evaluation.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
