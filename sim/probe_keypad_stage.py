"""Test a one-axis numpad carriage under the fixed typing-shell hand."""

import argparse
import itertools
import json
from pathlib import Path

import mujoco
import numpy as np

import hand_model as hm
from probe_typing_shell import KeyEvents

KEYS = "0123456789."
STAGE = "keypad_row_slide"
PITCH = hm.geo.PITCH_MM / 1000
STAGE_SPEED = 0.060
POSITION_TOLERANCE = 0.0001
VELOCITY_TOLERANCE = 0.0005

# The same ring-finger taps cover the three keypad columns. The wider zero
# accepts a tap at the first column even though its center lies between columns.
ANCHOR = dict(zip(KEYS, "11231231233"))


def offset(key):
    return (hm.geo.key_center(ANCHOR[key])[1] - hm.geo.key_center(key)[1]) / 1000


class KeypadStage:
    def __init__(self, layout, timestep):
        params = hm.SimParams(timestep_s=timestep)
        spec = hm.build_spec(params, hm.Mount(**layout["mount"]), typing_shell=True)
        carriage = spec.body("numpad")
        plate = spec.geom("numpad_case")
        plate.mass = 0.5
        plate.contype, plate.conaffinity = 2, 1
        carriage.add_joint(name=STAGE, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 1, 0],
                           range=[-2.2 * PITCH, 1.2 * PITCH], limited=1, damping=3, armature=0.15)
        actuator = spec.add_actuator(name=STAGE, target=STAGE, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                                     biastype=mujoco.mjtBias.mjBIAS_AFFINE, forcelimited=1,
                                     forcerange=[-30, 30])
        actuator.gainprm[0] = 2500
        actuator.biasprm[:3] = [0, -2500, -45]
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.params = params
        self.taps = {tap["key"]: tap for tap in layout["taps"]}
        self.actuator = self.model.actuator(STAGE).id
        joint = self.model.joint(STAGE)
        self.qpos = joint.qposadr[0]
        self.qvel = joint.dofadr[0]
        self.motor_ids = [self.model.actuator(name).id for name in hm.MOTORS]
        self.home = np.concatenate([hm.motors_from(layout["homes"][str(f)]["flex"],
                                                   layout["homes"][str(f)]["abd"])
                                    for f in range(hm.FINGERS)])

    def reset(self, offset_m):
        hm.zero_state(self.model, self.data)
        self.data.qpos[self.qpos] = offset_m
        self.data.ctrl[self.actuator] = offset_m
        mujoco.mj_forward(self.model, self.data)
        self.events = KeyEvents(self.model, self.params)
        self.hand(self.home)
        return self.events.report(())

    def hand(self, motors):
        target = self.data.ctrl.copy()
        target[self.motor_ids] = motors
        self.events.step(self.model, self.data, target, hold=0.30)

    def move(self, target):
        if self.events.down.any():
            raise RuntimeError("A key is down. The stage must stay still.")
        current = float(self.data.ctrl[self.actuator])
        distance = target - current
        if abs(distance) <= 1e-9:
            return
        dt = self.model.opt.timestep
        # The cubic profile starts and ends at zero speed and has peak slope 1.5.
        steps = int(np.ceil(1.5 * abs(distance) / STAGE_SPEED / dt))
        for i in range(1, steps + 1):
            t = i / steps
            self.data.ctrl[self.actuator] = current + distance * t * t * (3 - 2 * t)
            mujoco.mj_step(self.model, self.data)
            self.events.observe(self.data)
        for _ in range(int(0.75 / dt)):
            mujoco.mj_step(self.model, self.data)
            self.events.observe(self.data)
            if (abs(self.data.qpos[self.qpos] - target) <= POSITION_TOLERANCE
                    and abs(self.data.qvel[self.qvel]) <= VELOCITY_TOLERANCE):
                return
        raise RuntimeError(f"Stage failed to settle at {1000 * target:.2f} mm")

    def type(self, sequence):
        for key in sequence:
            self.move(offset(key))
            tap = self.taps[ANCHOR[key]]
            i = 2 * tap["finger"]
            for phase in ("flex_lift", "flex_approach", "flex_press", "flex_approach", "flex_lift"):
                goal = self.home.copy()
                goal[i:i + 2] = hm.motors_from(tap[phase], tap["abd"])
                self.hand(goal)
            self.hand(self.home)
        return self.events.report(sequence)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence", action="append", help="Sequence of digits and periods, repeatable")
    parser.add_argument("--pairs", action="store_true", help="Include all 121 ordered pairs")
    parser.add_argument("--timestep", type=float, default=0.001)
    args = parser.parse_args()
    if args.timestep <= 0 or any(not text or any(key not in KEYS for key in text)
                                for text in args.sequence or ()):
        parser.error("use a positive timestep and nonempty sequences of digits and periods")
    layout = json.loads((hm.TYPING_SHELL / "sim-layout.json").read_text())
    stage = KeypadStage(layout, args.timestep)
    start = sorted({offset(key) for key in KEYS})
    startup = {round(position * 1000, 2): stage.reset(position) for position in start}
    # Home with the keypad at the zero detent before any row moves.
    selected_startup = stage.reset(0)
    sequences = args.sequence or [*KEYS, "0123456789.", "9.090"]
    if args.pairs:
        sequences += ["".join(keys) for keys in itertools.product(KEYS, repeat=2)]
    results = {sequence: stage.type(sequence) for sequence in sequences}
    print(json.dumps({"timestep_s": args.timestep,
                      "stage_offsets_mm": {key: round(1000 * offset(key), 2) for key in KEYS},
                      "startup": startup, "trials": results}, indent=2))
    return 0 if selected_startup["passed"] and all(result["passed"] for result in results.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
