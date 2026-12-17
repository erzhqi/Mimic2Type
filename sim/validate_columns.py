"""Continuous three-finger typing with the angled wrist and twin extension springs."""

import argparse
import itertools
import json
from pathlib import Path

import mujoco
import numpy as np
import trimesh
from column_reach import OUT, wrist
from probe_rotary_arm import MAX_JOINT_SPEED, WRIST, hm
from probe_short_so100 import ShortArm
from so100_stock_reach import short_args


class ColumnMount:
    def __init__(self, design):
        self.extension = design["extension_mm"] / 1000
        self.rotation = np.zeros(4)
        mujoco.mju_axisAngle2Quat(self.rotation, np.array([1.0, 0.0, 0.0]), np.deg2rad(design["pitch_deg"]))
        self.mesh = trimesh.load_mesh(OUT / "wrist_adapter.stl")
        # Rotate from horn CAD (Z toward servo) to the roll frame (Y toward hand).
        self.mesh.vertices = self.mesh.vertices[:, [0, 2, 1]] * [0.001, -0.001, 0.001]
        self.mesh.density = 1240
        self.mass = self.mesh.mass
        self.center = self.mesh.center_mass
        self.inertia, axes = np.linalg.eigh(self.mesh.moment_inertia)
        if np.linalg.det(axes) < 0:
            axes[:, 0] *= -1
        self.iquat = np.zeros(4)
        mujoco.mju_mat2Quat(self.iquat, axes.ravel())


class Trial:
    def __init__(self, dt):
        design = json.loads((OUT / "screen.json").read_text())
        self.rows = design["stock"]
        args = short_args(spring=0, timestep=dt)
        args.extensions = True
        self.arm = a = ShortArm(args, column_mount=ColumnMount(design))
        self.dt = dt
        self.tracking = 0.0
        self.moves = 0
        # Only the active finger leaves this park. Three simultaneous approach
        # poses cause inter-finger contact even when isolated taps clear.
        self.home = np.array([-0.86, 0.86] * 3 + [0.0, 0.0])
        self.mount_mass = a.model.body("roll").mass[0]
        self.travel = np.zeros(len(a.events.keys))
        self.min_limit = np.inf
        for info in self.rows.values():
            p, r = wrist(info["arm_deg"], design["extension_mm"], design["pitch_deg"])
            a.data.qpos[a.joints] = np.deg2rad(info["arm_deg"])
            mujoco.mj_forward(a.model, a.data)
            np.testing.assert_allclose(a.data.body(WRIST).xpos * 1000, p, atol=1e-6)
            np.testing.assert_allclose(a.data.body(WRIST).xmat.reshape(3, 3), r, atol=1e-8)
            np.testing.assert_allclose(p, info["wrist_mm"], atol=1e-6)
        self.mq = hm.motor_qpos_indices(a.model)
        self.bounds = a.model.jnt_range[[a.model.joint(n).id for n in hm.MOTORS]]
        self.keys = {a.model.geom(f"keycap_{k}").id: k for k in hm.geo.LAYOUT}
        self.row = "789"
        self.q = self.angles(self.row) + np.deg2rad([0, 15, -15, 0])
        self.u = np.zeros(8)
        hm.zero_state(a.model, a.data)
        a.data.qpos[a.joints] = self.q
        mujoco.mj_forward(a.model, a.data)
        self.bad = set()
        self.contacts = set()
        self.fsat = 0
        self.peak = 0.0
        self.steps = 0
        self.active = None

    def angles(self, row):
        return np.deg2rad(self.rows[row]["arm_deg"])

    def step(self, q, u):
        a = self.arm
        d = a.data
        d.ctrl[a.finger_ids] = u
        a.advance(q)
        self.steps += 1
        actual = d.qpos[self.mq]
        self.tracking = max(self.tracking, max(abs(actual - u)))
        self.min_limit = min(self.min_limit, min(actual - self.bounds[:, 0]), min(self.bounds[:, 1] - actual))
        self.travel = np.maximum(self.travel, -1000 * d.qpos[a.events.qpos])
        torque = max(abs(d.actuator_force[a.finger_ids]))
        self.peak = max(torque, self.peak)
        self.fsat += int(torque >= a.params.servo.force_limit_nm - 1e-6)
        for c in d.contact:
            i, j = c.geom
            if j in self.keys:
                i, j = j, i
            if i in self.keys:
                pair = (self.keys[i], a.model.geom(j).name)
                self.contacts.add(pair)
                if pair != self.active:
                    self.bad.add(pair)
            else:
                self.bad.add((a.model.geom(i).name, a.model.geom(j).name))

    def move(self, q, u, time, hold=0):
        speed = self.arm.params.servo.speed_steps_s * 2 * np.pi / 4096
        duration = max(time, 1.5 * max(abs(q - self.q)) / MAX_JOINT_SPEED, 1.5 * max(abs(u - self.u)) / speed)
        if (u < self.bounds[:, 0]).any() or (u > self.bounds[:, 1]).any():
            raise ValueError(u)
        n = int(np.ceil(duration / self.dt))
        for i in range(1, n + 1):
            x = i / n
            s = x * x * (3 - 2 * x)
            self.step(self.q + s * (q - self.q), self.u + s * (u - self.u))
        self.q, self.u = q, u
        for _ in range(round(hold / self.dt)):
            self.step(q, u)

    def startup(self):
        self.move(self.q, self.home, 0.3, 0.2)
        self.move(self.angles(self.row), self.home, 0.65, 0.15)

    def tap(self, key):
        row = next(k for k in self.rows if key in k)
        if row != self.row:
            self.move(self.angles(row), self.home, 0.45, 0.13)
            self.row = row
            self.moves += 1
        t = self.rows[row]["taps"][key]
        f = t["finger"]
        home = self.u
        target = home.copy()
        target[2 * f : 2 * f + 2] = hm.motors_from(t["flex_approach"], t["abd"])
        self.move(self.q, target, 0.45, 0.14)
        self.active = (key, f"finger{f + 1}_distal_collision")
        hover = self.u
        u = hover.copy()
        u[2 * f : 2 * f + 2] = hm.motors_from(t["flex_press"], t["abd"])
        self.press(key, f, u)
        self.move(self.q, hover, 0.23, 0.12)
        self.active = None
        self.move(self.q, home, 0.45, 0.1)

    def press(self, key, finger, target):
        self.move(self.q, target, 0.23, 0.13)

    def run(self, sequence):
        a = self.arm
        trials = []
        for key in ["", *sequence]:
            start = self.steps
            self.travel.fill(0)
            self.contacts.clear()
            self.bad.clear()
            before = len(a.events.events)
            sat = a.saturated_steps + self.fsat
            if key:
                self.tap(key)
                f = self.rows[self.row]["taps"][key]["finger"]
                expected = {(key, f"finger{f + 1}_distal_collision")}
            else:
                self.startup()
                expected = set()
            observed = a.events.events[before:]
            edges = [[key, "down"], [key, "up"]] if key else []
            saturated = a.saturated_steps + self.fsat - sat
            passed = (
                observed == edges
                and not a.events.down.any()
                and self.contacts == expected
                and not self.bad
                and not saturated
                and max(self.travel) < a.params.key.travel_mm
            )
            trials.append(
                {
                    "key": key or "startup",
                    "passed": bool(passed),
                    "steps": self.steps - start,
                    "travel_mm": round(float(max(self.travel)), 4),
                    "events": observed,
                    "contacts": sorted(self.contacts),
                    "errors": sorted(self.bad),
                    "saturated_steps": saturated,
                }
            )
            if not passed:
                print("Failed", len(trials) - 1, trials[-1], flush=True)
        pairs = {sequence[i : i + 2] for i in range(len(sequence) - 1)}
        startup = trials.pop(0)
        return {
            "passed": bool(
                startup["passed"]
                and all(t["passed"] for t in trials)
                and self.min_limit >= 0
                and not a.collision_names
                and not a.data.warning.number.any()
            ),
            "sequence": sequence,
            "digits": len(set(sequence)),
            "distinct_pairs": len(pairs),
            "successful_taps": sum(t["passed"] for t in trials),
            "time_step_s": self.dt,
            "startup": startup,
            "typing_s": round((self.steps - startup["steps"]) * self.dt, 5),
            "arm_moves": self.moves,
            "arm_peak_nm": dict(zip(a.joint_names, a.peak_torque.round(5).tolist())),
            "arm_error_deg": dict(zip(a.joint_names, np.rad2deg(a.peak_angle).round(4).tolist())),
            "adapter_mass_g": round(self.mount_mass * 1000, 4),
            "finger_peak_nm": round(self.peak, 5),
            "finger_error_rad": round(self.tracking, 5),
            "finger_limit_margin_rad": round(self.min_limit, 5),
            "arm_saturated_steps": a.saturated_steps,
            "finger_saturated_steps": self.fsat,
            "spring_length_mm": (1000 * np.array(a.spring_span)).round(3).tolist(),
            "obstacles": sorted(a.collision_names),
            "warnings": a.data.warning.number.tolist(),
            "trials": trials,
        }


def pair_sequence():
    # Euler tour of the complete directed graph, including ten self-loops.
    remaining = {k: list("9876543210") for k in "0123456789"}
    path = ["0"]
    tour = []
    while path:
        if remaining[path[-1]]:
            path.append(remaining[path[-1]].pop())
        else:
            tour.append(path.pop())
    sequence = "".join(reversed(tour))
    if len(sequence) != 101 or len(set(itertools.pairwise(sequence))) != 100:
        raise RuntimeError("Incomplete pair tour")
    return sequence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timestep", type=float, default=0.001)
    parser.add_argument("--sequence", default=pair_sequence())
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not args.sequence or set(args.sequence) - set("0123456789") or not 0 < args.timestep <= 0.001:
        parser.error("Use digits and a positive time step up to 1 ms")
    report = Trial(args.timestep).run(args.sequence)
    if args.output:
        args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print({k: v for k, v in report.items() if k != "trials"})
    if not report["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
