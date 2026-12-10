"""Check press/release physics for a provisional stock or typing-shell layout."""

import argparse
import itertools
import json
from pathlib import Path

import mujoco
import numpy as np

import hand_model as hm


class KeyEvents:
    def __init__(self, model, params):
        self.params = params
        self.keys = list(hm.geo.LAYOUT)
        self.qpos = [model.jnt_qposadr[model.joint(f"key_{key}").id] for key in self.keys]
        self.down = np.zeros(len(self.keys), dtype=bool)
        self.events = []
        self.peaks = np.zeros(len(self.keys))

    def step(self, model, data, goal, hold=0.45):
        dt = model.opt.timestep
        increment = self.params.servo.speed_steps_s * 2 * np.pi / 4096 * dt
        ramp_steps = int(np.ceil(np.max(np.abs(goal - data.ctrl)) / increment))
        for _ in range(ramp_steps + int(np.ceil(hold / dt))):
            data.ctrl[:] += np.clip(goal - data.ctrl, -increment, increment)
            mujoco.mj_step(model, data)
            self.observe(data)
        if not np.isfinite(data.qpos).all():
            raise RuntimeError("Non-finite MuJoCo state")

    def observe(self, data):
        depth = -1000 * data.qpos[self.qpos]
        self.peaks = np.maximum(self.peaks, depth)
        threshold = self.params.key.actuation_mm - self.down * self.params.key.hysteresis_mm
        new = depth >= threshold
        self.events.extend([self.keys[i], "down" if new[i] else "up"]
                           for i in np.flatnonzero(new != self.down))
        self.down = new

    def report(self, sequence):
        expected = [[key, edge] for key in sequence for edge in ("down", "up")]
        result = {
            "passed": self.events == expected and not self.down.any(),
            "events": self.events,
            "peak_travel_mm": {key: round(float(peak), 3)
                               for key, peak in zip(self.keys, self.peaks) if peak >= 0.01},
        }
        self.events = []
        self.peaks.fill(0)
        return result


def seed_approach(layout, tap, mount, typing_shell):
    """Follow the pose-grid branch in an unloaded hand before adding the keypad."""
    params = hm.SimParams(gravity=False)
    params.servo = hm.ServoParams(kp_nm_per_rad=60, force_limit_nm=100, damping=0.6,
                                 frictionloss=0)
    model = hm.build_spec(params, mount, numpad=False, typing_shell=typing_shell).compile()
    data = mujoco.MjData(model)
    hm.zero_state(model, data)
    motor_qpos = hm.motor_qpos_indices(model)
    flex = np.array([layout["homes"][str(f)]["flex"] for f in range(hm.FINGERS)])
    abd = np.zeros(hm.FINGERS)
    flex[tap["finger"]] = tap["flex_approach"]
    abd[tap["finger"]] = tap["abd"]
    control = np.zeros(len(hm.MOTORS))
    zeros = np.zeros_like(flex)
    phases = ((zeros, zeros, flex, zeros), (flex, zeros, flex, abd))
    for start_flex, start_abd, end_flex, end_abd in phases:
        span = max(np.max(np.abs(end_flex - start_flex)), np.max(np.abs(end_abd - start_abd)))
        count = int(np.ceil(span / hm.GRID_STEP))
        fractions = np.linspace(0, 1, count + 1)[1:]
        for fraction in fractions:
            current_flex = start_flex + fraction * (end_flex - start_flex)
            current_abd = start_abd + fraction * (end_abd - start_abd)
            control[0::2], control[1::2] = hm.motors_from(current_flex, current_abd)
            hm._settle(model, data, control, motor_qpos)
    return data.qpos.copy(), control


def probe(layout, typing_shell, timestep, cycles):
    mount = hm.Mount(**layout["mount"])
    params = hm.SimParams(timestep_s=timestep)
    model = hm.build_spec(params, mount, typing_shell=typing_shell).compile()
    results = {}
    for tap in layout["taps"]:
        key = tap["key"]
        qpos, approach = seed_approach(layout, tap, mount, typing_shell)
        data = mujoco.MjData(model)
        data.qpos[:len(qpos)] = qpos
        data.ctrl[:] = approach
        mujoco.mj_forward(model, data)
        f = tap["finger"]
        press = approach.copy()
        press[2 * f:2 * f + 2] = hm.motors_from(tap["flex_press"], tap["abd"])
        for pose in (approach, press):
            if np.any(pose < model.actuator_ctrlrange[:, 0]) or np.any(pose > model.actuator_ctrlrange[:, 1]):
                raise ValueError(f"Key {key} exceeds the simulated actuator range")
        # Gravity settles at approach, then each target gets 450 ms after the ramp.
        recorder = KeyEvents(model, params)
        for goal in [approach, *([press, approach] * cycles)]:
            recorder.step(model, data, goal)
        results[key] = recorder.report([key] * cycles)
    return results


def probe_transitions(layout, typing_shell, timestep):
    params = hm.SimParams(timestep_s=timestep)
    model = hm.build_spec(params, hm.Mount(**layout["mount"]), typing_shell=typing_shell).compile()
    data = mujoco.MjData(model)
    hm.zero_state(model, data)
    home = np.concatenate([hm.motors_from(layout["homes"][str(f)]["flex"],
                                          layout["homes"][str(f)]["abd"]) for f in range(hm.FINGERS)])
    phases = ("flex_lift", "flex_approach", "flex_press", "flex_approach", "flex_lift")
    taps = {tap["key"]: tap for tap in layout["taps"]}
    recorder = KeyEvents(model, params)
    recorder.step(model, data, home)
    startup = recorder.report(())
    results = {}
    for sequence in itertools.chain(itertools.product(taps, repeat=1), itertools.product(taps, repeat=2)):
        prior_finger = None
        for key in sequence:
            tap = taps[key]
            finger = tap["finger"]
            if prior_finger is not None and finger != prior_finger:
                recorder.step(model, data, home)
            goal = home.copy()
            for phase in phases:
                goal[2 * finger:2 * finger + 2] = hm.motors_from(tap[phase], tap["abd"])
                recorder.step(model, data, goal)
            prior_finger = finger
        recorder.step(model, data, home)
        results["".join(sequence)] = recorder.report(sequence)
    return {"startup": startup, "trials": results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("layout", type=Path)
    parser.add_argument("--typing-shell", action="store_true")
    parser.add_argument("--timestep", type=float, default=0.001)
    parser.add_argument("--cycles", type=int, default=3)
    parser.add_argument("--transitions", action="store_true", help="Check startup, singles, and all ordered pairs")
    args = parser.parse_args()
    if args.cycles < 1 or args.timestep <= 0:
        parser.error("cycles and timestep must be positive")
    layout = json.loads(args.layout.read_text())
    if args.transitions:
        results = probe_transitions(layout, args.typing_shell, args.timestep)
        passed = results["startup"]["passed"] and all(trial["passed"] for trial in results["trials"].values())
    else:
        results = probe(layout, args.typing_shell, args.timestep, args.cycles)
        passed = all(trial["passed"] for trial in results.values())
    print(json.dumps(results, indent=2))
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
