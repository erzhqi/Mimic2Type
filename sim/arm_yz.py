"""Build the STS3215 Y/Z arm and type on the fixed numpad in MuJoCo."""

import argparse
import itertools
import json
from pathlib import Path
import time

import mujoco
import numpy as np

import hand_model as hm
from probe_keypad_stage import ANCHOR, KEYS, offset
from probe_typing_shell import KeyEvents

ARM = hm.ROOT / "hardware" / "arm_yz"
XYZ_ARM = hm.ROOT / "hardware" / "arm_xyz"
PINION_RADIUS = 0.0125
LIFT = 0.024
AXES = {"x": ([1, 0, 0], [-0.006, 0.006], 0.020),
        "y": ([0, 1, 0], [-0.021, 0.041], 0.040),
        "z": ([0, 0, 1], [-0.001, 0.029], 0.025)}
POSITION_TOLERANCE = 0.0001
VELOCITY_TOLERANCE = 0.0005


def add_axis(parent, spec, axis, mass, inertial_position):
    direction, limits, _ = AXES[axis]
    name = f"arm_{axis}"
    body = parent.add_body(name=name, mass=mass, ipos=inertial_position,
                           inertia=[0.001, 0.001, 0.001], explicitinertial=True)
    body.add_joint(name=name, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=direction,
                   range=limits, limited=1, damping=3, armature=0.05)
    drive = spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                              biastype=mujoco.mjtBias.mjBIAS_AFFINE, forcelimited=1,
                              forcerange=[-0.25, 0.25], gear=[1 / PINION_RADIUS, 0, 0, 0, 0, 0])
    drive.gainprm[0] = 3.9
    drive.biasprm[:3] = [0, -3.9, -0.019]
    return body


def build_arm(layout, params, cad_visuals=True, xyz=False, keypad_pose=None):
    mount = hm.Mount(**layout["mount"])
    hand = hm.build_spec(params, mount, numpad=False, typing_shell=True)
    spec = mujoco.MjSpec()
    spec.option.timestep = params.timestep_s
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    y = add_axis(spec.worldbody, spec, "y", 0.40, mount.position() + [0, -0.09, 0.02])
    x = add_axis(y, spec, "x", 0.23, mount.position() + [0, -0.093, -0.025]) if xyz else None
    z = add_axis(x if xyz else y, spec, "z", 0.25, mount.position() + [0, -0.04, 0])
    spec.attach(hand, frame=z.add_frame(), prefix="", suffix="")
    hm.add_numpad(spec, params)
    if keypad_pose is not None:
        x_mm, y_mm, yaw_deg = keypad_pose
        keypad = spec.body("numpad")
        half_yaw = np.deg2rad(yaw_deg) / 2
        keypad.pos = [x_mm / 1000, y_mm / 1000, 0]
        keypad.quat = [np.cos(half_yaw), 0, 0, np.sin(half_yaw)]
    plate = spec.geom("numpad_case")
    plate.contype, plate.conaffinity = 2, 1
    spec.worldbody.add_light(pos=[-0.15, -0.08, 0.32], dir=[0.25, 0.1, -1])
    if cad_visuals:
        bodies = {"fixed": spec.worldbody, "y": y, "z": z}
        directory = ARM
        if xyz:
            bodies["x"] = x
            bodies["pad"] = spec.body("numpad")
            directory = XYZ_ARM
        colors = {"fixed": [0.25, 0.31, 0.38, 1], "y": [0.16, 0.48, 0.61, 1],
                  "x": [0.20, 0.57, 0.38, 1], "z": [0.79, 0.39, 0.17, 1],
                  "pad": [0.31, 0.34, 0.39, 1]}
        for group, body in bodies.items():
            name = f"cad_{group}"
            spec.add_mesh(name=name, file=str(directory / "meshes" / f"{group}.stl"), scale=[0.001] * 3)
            body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name,
                          pos=[0, 0, 0] if group == "pad" else mount.position(),
                          contype=0, conaffinity=0, mass=0, density=0,
                          rgba=colors[group])
    model = spec.compile()
    # Idealized counterbalance for the lifted assembly, including the hand.
    lifted_mass = model.body_subtreemass[model.body("arm_z").id]
    model.actuator_biasprm[model.actuator("arm_z").id, 0] = 9.81 * lifted_mass * PINION_RADIUS
    return model


class TypingArm:
    def __init__(self, layout, timestep, cad_visuals, viewer=None, xyz=False, keypad_pose=None):
        self.params = hm.SimParams(timestep_s=timestep)
        self.model = build_arm(layout, self.params, cad_visuals, xyz=xyz, keypad_pose=keypad_pose)
        self.data = mujoco.MjData(self.model)
        self.viewer = viewer
        self.taps = {tap["key"]: tap for tap in layout["taps"]}
        self.motor_ids = [self.model.actuator(name).id for name in hm.MOTORS]
        self.home = np.concatenate([hm.motors_from(layout["homes"][str(f)]["flex"],
                                                   layout["homes"][str(f)]["abd"])
                                    for f in range(hm.FINGERS)])
        self.events = KeyEvents(self.model, self.params)
        self.axes = {}
        for axis in ("xyz" if xyz else "yz"):
            name = f"arm_{axis}"
            joint = self.model.joint(name)
            self.axes[axis] = (self.model.actuator(name).id, joint.qposadr[0], joint.dofadr[0])

    def step(self, count, action=None):
        for i in range(count):
            if action:
                action(i)
            mujoco.mj_step(self.model, self.data)
            self.events.observe(self.data)
            if self.viewer and i % 16 == 0:
                self.viewer.sync()
                time.sleep(16 * self.model.opt.timestep)
        if not np.isfinite(self.data.qpos).all():
            raise RuntimeError("Non-finite arm state")

    def reset(self):
        hm.zero_state(self.model, self.data)
        self.events = KeyEvents(self.model, self.params)
        actuator, position, _ = self.axes["z"]
        # Start in the mechanically raised position before moving any finger.
        self.data.qpos[position] = LIFT
        self.data.ctrl[actuator] = LIFT / PINION_RADIUS
        mujoco.mj_forward(self.model, self.data)
        self.hand(self.home)
        return self.events.report(())

    def hand(self, motors):
        dt = self.model.opt.timestep
        current = self.data.ctrl[self.motor_ids].copy()
        travel = motors - current
        rate = self.params.servo.speed_steps_s * 2 * np.pi / 4096
        steps = int(np.ceil(np.max(np.abs(travel)) / (rate * dt)))

        def ramp(i):
            self.data.ctrl[self.motor_ids] = current + travel * min(1, (i + 1) / max(1, steps))

        self.step(steps + int(0.30 / dt), ramp)

    def move(self, axis, target):
        actuator, position, velocity = self.axes[axis]
        if self.events.down.any():
            raise RuntimeError("An arm move was requested while a key was down")
        if axis == "x" and self.data.qpos[self.axes["z"][1]] < LIFT - POSITION_TOLERANCE:
            raise RuntimeError("Raise the hand before moving X")
        _, limits, speed = AXES[axis]
        if not limits[0] <= target <= limits[1]:
            raise ValueError(f"{axis} target exceeds travel limits")
        current = self.data.ctrl[actuator] * PINION_RADIUS
        distance = target - current
        dt = self.model.opt.timestep
        steps = int(np.ceil(1.5 * abs(distance) / speed / dt))

        def ramp(i):
            t = (i + 1) / steps
            self.data.ctrl[actuator] = (current + distance * t * t * (3 - 2 * t)) / PINION_RADIUS

        self.step(steps, ramp)
        for _ in range(75):
            if (abs(self.data.qpos[position] - target) <= POSITION_TOLERANCE
                    and abs(self.data.qvel[velocity]) <= VELOCITY_TOLERANCE):
                return
            self.step(max(1, round(0.01 / dt)))
        raise RuntimeError(f"{axis} failed to settle at {1000 * target:g} mm")

    def prepare_row(self, key, correction=None):
        x_mm, y_mm = correction if correction is not None else (0, 0)
        if correction is not None:
            self.move("x", x_mm / 1000)
        self.move("y", -offset(key) + y_mm / 1000)
        self.move("z", 0)

    def finger_pose(self, key, phase, correction=0):
        tap = self.taps[ANCHOR[key]]
        motor = 2 * tap["finger"]
        abd = tap["abd"]
        flex = tap[phase]
        if phase == "flex_press":
            low, high = self.model.actuator_ctrlrange[self.motor_ids[motor:motor + 2]].T
            flex = np.clip(flex + np.clip(correction, 0, 0.065),
                           max(low[0] - abd, abd - high[1]), min(high[0] - abd, abd - low[1]))
        target = self.home.copy()
        target[motor:motor + 2] = hm.motors_from(flex, abd)
        self.hand(target)

    def nominal_press(self, key):
        for phase in ("flex_lift", "flex_approach", "flex_press"):
            self.finger_pose(key, phase)

    def release(self, key):
        for phase in ("flex_approach", "flex_lift"):
            self.finger_pose(key, phase)
        self.hand(self.home)

    def type(self, sequence, retry=None, alignment=None):
        before = self.data.time
        retries = []
        for key in sequence:
            first_edge = len(self.events.events)
            self.prepare_row(key, alignment[key] if alignment is not None else None)
            self.nominal_press(key)
            if retry is not None and len(self.events.events) == first_edge and not self.events.down.any():
                correction = retry(self, key)
                if correction > 0:
                    self.finger_pose(key, "flex_press", correction)
                    retries.append({"key": key, "flex_rad": float(correction)})
            self.release(key)
            if self.events.down.any():
                break
            self.move("z", LIFT)
        result = self.events.report(sequence)
        result["time_s"] = round(self.data.time - before, 3)
        result["retries"] = retries
        return result


def run_with_viewer(arm, run):
    from mujoco import viewer

    with viewer.launch_passive(arm.model, arm.data) as handle:
        arm.viewer = handle
        handle.cam.lookat[:] = [-0.015, -0.135, 0.025]
        handle.cam.distance = 0.66
        handle.cam.azimuth, handle.cam.elevation = 140, -36
        return run()


def export_glb(arm, path):
    """Export the assembled arm, parked hand and keypad for a CAD preview."""
    import trimesh

    model, data = arm.model, arm.data
    scene = trimesh.Scene()
    # glTF uses metres and Y-up. Map MuJoCo's Z-up scene into that convention.
    up = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
    for geom in range(model.ngeom):
        if model.geom_group[geom] == 3 or model.geom_rgba[geom, 3] == 0:
            continue
        geom_type = model.geom_type[geom]
        if geom_type == mujoco.mjtGeom.mjGEOM_MESH:
            asset = model.geom_dataid[geom]
            v, f = model.mesh_vertadr[asset], model.mesh_faceadr[asset]
            vertices = model.mesh_vert[v:v + model.mesh_vertnum[asset]]
            faces = model.mesh_face[f:f + model.mesh_facenum[asset]]
            shape = trimesh.Trimesh(vertices=vertices, faces=faces, process=False)
        elif geom_type == mujoco.mjtGeom.mjGEOM_BOX:
            shape = trimesh.creation.box(2 * model.geom_size[geom])
        else:
            continue
        material = model.geom_matid[geom]
        rgba = model.mat_rgba[material] if material >= 0 else model.geom_rgba[geom]
        shape.visual.face_colors = (255 * rgba).astype(np.uint8)
        transform = np.eye(4)
        transform[:3, :3] = up @ data.geom_xmat[geom].reshape(3, 3)
        transform[:3, 3] = up @ data.geom_xpos[geom]
        name = model.geom(geom).name or f"hand_geom_{geom}"
        scene.add_geometry(shape, geom_name=name, transform=transform)
    scene.export(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence", action="append", help="Sequence of digits and periods")
    parser.add_argument("--pairs", action="store_true", help="Include all 121 ordered pairs")
    parser.add_argument("--timestep", type=float, default=0.001)
    parser.add_argument("--view", action="store_true", help="Animate in the passive viewer")
    parser.add_argument("--no-cad", action="store_true", help="Skip the arm's display meshes")
    parser.add_argument("--xyz", action="store_true", help="Use the three-axis arm")
    parser.add_argument("--x-mm", type=float, default=0, help="Commanded X correction on the XYZ arm")
    parser.add_argument("--mount-x-mm", type=float, default=0, help="Simulated lateral mounting error")
    parser.add_argument("--export-glb", type=Path, help="Export the parked assembly (requires Trimesh)")
    args = parser.parse_args()
    if args.timestep <= 0 or any(not text or any(key not in KEYS for key in text)
                                for text in args.sequence or ()):
        parser.error("use a positive timestep and nonempty sequences of digits and periods")
    if (not np.isfinite([args.x_mm, args.mount_x_mm]).all() or abs(args.x_mm) > 5
            or (args.x_mm and not args.xyz)):
        parser.error("X correction requires --xyz and a value from -5 to 5 mm")
    layout = json.loads((hm.TYPING_SHELL / "sim-layout.json").read_text())
    layout["mount"]["x_mm"] += args.mount_x_mm
    arm = TypingArm(layout, args.timestep, not args.no_cad, xyz=args.xyz)
    if args.export_glb:
        startup = arm.reset()
        export_glb(arm, args.export_glb)
        return 0 if startup["passed"] else 1
    sequences = args.sequence or [*KEYS, "0123456789.", "9.090"]
    if args.pairs:
        sequences += ["".join(keys) for keys in itertools.product(KEYS, repeat=2)]

    def run():
        startup = arm.reset()
        if args.xyz:
            arm.move("x", args.x_mm / 1000)
        trials = {sequence: arm.type(sequence) for sequence in sequences}
        print(json.dumps({"timestep_s": args.timestep, "startup": startup, "trials": trials}, indent=2))
        return 0 if startup["passed"] and all(row["passed"] for row in trials.values()) else 1

    return run_with_viewer(arm, run) if args.view else run()


if __name__ == "__main__":
    raise SystemExit(main())
