"""Test a three-hinge arm with a rigid Amazing Hand wrist in MuJoCo."""

import argparse
import itertools
import json
import time
from dataclasses import dataclass
from functools import lru_cache

import hand_model as hm
import mujoco
import numpy as np
from arm_yz import LIFT, TypingArm, run_with_viewer
from probe_keypad_stage import KEYS
from probe_typing_shell import KeyEvents

JOINTS = ("base_yaw", "shoulder", "elbow")
LIMITS = np.deg2rad([[-30, 30], [-105, 30], [5, 150]])
# Feetech C001 rated torque at 7.4 V is 5 kgf·cm.
TORQUE = 0.49
KP = 55.0
MAX_JOINT_SPEED = 1.8
TRANSIT_Z = LIFT
DEPTH = -0.0065
TCP_SPEED = 0.060
WRIST = "r_wrist_interface"
TIP = "finger3_typing_tip"
STOCK_TIP = "finger3_distal_collision"
CAD = hm.ROOT / "hardware" / "arm_3r"
INVERTED_CAD = hm.ROOT / "hardware" / "arm_3r_inverted"
EDGE_FIXTURES = ("tabletop_20mm", "left_c_clamp", "right_c_clamp")


@dataclass(frozen=True)
class ArmGeometry:
    base: tuple[float, float, float]
    links: tuple[float, float]
    spring_rates: tuple[float, float, float]
    elbow_servo_mass: float = 0.0
    yaw_mass: float = 0.10
    yaw_com: tuple[float, float, float] = (0, 0, 0)
    yaw_inertia: tuple[float, float, float] = (0.00012, 0.00004, 0.00012)


GEOMETRIES = {
    "original": ArmGeometry((-0.0365, -0.320, 0.130), (0.120, 0.125), (0.0, 0.37, 0.25)),
    "compact": ArmGeometry((-0.0365, -0.215, 0.110), (0.100, 0.050), (0.0, 0.18, 0.0), 0.055),
    "inverted": ArmGeometry((-0.0365, -0.215, 0.110), (0.100, 0.050), (0.0, 0.18, 0.0), 0.055,
                            0.32, (-0.048, 0, -0.089), (0.0016, 0.0020, 0.0010)),
}
SPRING_REFS = np.array([0.0, 0.10, 2.85])


def rotation_x(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def pitch_joints(y, z, first, second):
    cosine = (y * y + z * z - first * first - second * second) / (2 * first * second)
    if abs(cosine) > 1:
        raise ValueError(f"Target is outside arm reach (cosine {cosine:.3f})")
    bend = np.arccos(cosine)
    shoulder = np.arctan2(z, y) - np.arctan2(second * np.sin(bend), first + second * cosine)
    return shoulder, bend


def position_ik(target, fingertip, geometry):
    """Solve for the tip point with the wrist fixed to the rotating forearm."""
    dx, dy, dz = np.asarray(target) - geometry.base
    tip_x, tip_y, tip_z = fingertip
    radius_squared = dx * dx + dy * dy - tip_x * tip_x
    if radius_squared <= 0:
        raise ValueError("Target is inside the yaw axis's lateral reach limit")
    radial = np.sqrt(radius_squared)
    yaw = np.arctan2(dy, dx) - np.arctan2(radial, tip_x)
    first, second = geometry.links
    forearm_y = second + tip_y
    shoulder, bend = pitch_joints(radial, dz, first, np.hypot(forearm_y, tip_z))
    angles = np.array([yaw, shoulder, bend - np.arctan2(tip_z, forearm_y)])
    if (angles < LIMITS[:, 0]).any() or (angles > LIMITS[:, 1]).any():
        raise ValueError(f"IK exceeds joint limits: {np.round(np.rad2deg(angles), 1)} deg")
    return angles


@lru_cache(maxsize=2)
def arm_cad(inverted):
    """Recover body-local meshes from the assembled CAD preview over key 5."""
    import trimesh

    directory = INVERTED_CAD if inverted else CAD
    scene = trimesh.load_scene(directory / "combined_arm_and_hand.glb")
    raised = json.loads((directory / "typing_poses.json").read_text())["raised_deg"]["5"]
    yaw, shoulder, elbow = np.deg2rad(raised)
    c, s = np.cos(yaw), np.sin(yaw)
    rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    rs = rz @ rotation_x(shoulder)
    geom = GEOMETRIES["inverted" if inverted else "compact"]
    base = np.array(geom.base)
    fixed = ("clamp_base", "yaw_bearing_lower", *EDGE_FIXTURES) if inverted else (
        "base_plate", "overhead_stand", "yaw_cradle")
    swivel = "yaw_bearing_upper" if inverted else "shoulder_cradle"
    upper = ("upper_link", "shoulder_horn", "elbow_servo")
    frames = (
        ("world", np.zeros(3), np.eye(3), (*fixed, "yaw_servo")),
        ("base_yaw", base, rz, ("yaw_carriage", swivel, "yaw_horn", "shoulder_servo")),
        ("shoulder", base, rs, upper if inverted else (*upper, "elbow_cradle")),
        ("elbow", base + rs @ [0, geom.links[0], 0], rs @ rotation_x(elbow),
         ("forearm_with_wrist_mount", "elbow_horn")),
    )
    gltf_up = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
    shapes = []
    for parent, origin, rotation, names in frames:
        for name in names:
            transform, mesh_name = scene.graph[name]
            mesh = scene.geometry[mesh_name]
            vertices = trimesh.transform_points(mesh.vertices, transform)
            local = (vertices @ gltf_up - origin) @ rotation
            rgba = mesh.visual.vertex_colors[0] / 255
            shapes.append((parent, name, local.ravel(), mesh.faces.ravel(), rgba))
    return shapes


def add_arm_cad(spec, inverted):
    # MuJoCo uses convex hulls for mesh contacts. Keep them out of self-collision.
    moving = {"yaw_carriage", "upper_link",
              "elbow_cradle", "elbow_servo", "forearm_with_wrist_mount"}
    for parent, name, vertices, faces, rgba in arm_cad(inverted):
        asset = f"cad_{name}"
        spec.add_mesh(name=asset, uservert=vertices, userface=faces, maxhullvert=64)
        contact_type = 8 if name in EDGE_FIXTURES else 4 if name in moving else 0
        spec.body(parent).add_geom(name=asset, type=mujoco.mjtGeom.mjGEOM_MESH,
                                  meshname=asset, contype=contact_type,
                                  conaffinity=0, mass=0, rgba=rgba)
    for name in ("desk", "numpad_case", *(f"keycap_{key}" for key in hm.geo.LAYOUT)):
        spec.geom(name).conaffinity |= 4
    for name in ("pedestal", "link_shoulder", "link_elbow"):
        spec.geom(name).rgba[3] = 0
    if inverted:
        desk = spec.geom("desk")
        desk.contype = desk.conaffinity = 0
        desk.rgba[3] = 0
        for geom in spec.geoms:
            if geom.contype in (1, 4):
                geom.conaffinity |= 8


def hand_reference(layout, params, hand, stock_shell):
    # Use the known linkage branch from the XYZ arm's raised, collision-free motion.
    reference = TypingArm(layout, params.timestep_s, cad_visuals=False)
    reference.reset()
    reference.nominal_press("2")
    if not reference.events.report(())["passed"]:
        raise RuntimeError("Raised reference tap unexpectedly contacted the keypad")
    sample_model, sample = reference.model, reference.data
    # The reference pose also contains the stock distal collider.
    tip = sample_model.geom(STOCK_TIP if stock_shell else TIP).id
    tip_body = sample_model.geom_bodyid[tip]
    local = hm.geom_hull(sample_model, tip)
    world = sample.xpos[tip_body] + local @ sample.xmat[tip_body].reshape(3, 3).T
    contact = world[np.argmin(world[:, 2])]
    contact_body = (contact - sample.body(WRIST).xpos) @ sample.body(WRIST).xmat.reshape(3, 3)

    seeded = {j.name: sample.joint(j.name).qpos.copy() for j in hand.joints}
    return seeded, sample.ctrl[reference.motor_ids].copy(), contact_body


def build_scene(layout, params, torque, spring_rates, geometry, cad=False, stock_shell=False):
    mount = hm.Mount(**layout["mount"])
    hand = hm.build_spec(params, mount, numpad=False, typing_shell=not stock_shell)
    seeded, controls, contact_body = hand_reference(layout, params, hand, stock_shell)
    # A fixed wedge sets nominal wrist pitch. It does not move relative to the forearm.
    relative = mount.position() - geometry.base
    shoulder, elbow = pitch_joints(relative[1], relative[2], *geometry.links)
    wrist_rotation = rotation_x(-shoulder - elbow) @ mount.rotation()
    wrist_quat = np.zeros(4)
    mujoco.mju_mat2Quat(wrist_quat, wrist_rotation.ravel())
    hand.body(WRIST).pos = [0, geometry.links[1], 0]
    hand.body(WRIST).quat = wrist_quat

    spec = mujoco.MjSpec()
    spec.compiler.degree = False
    spec.option.timestep = params.timestep_s
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    parent = spec.worldbody
    for i, (name, pos, axis, mass) in enumerate(zip(
        JOINTS, (geometry.base, [0, 0, 0], [0, geometry.links[0], 0]),
        ([0, 0, 1], [1, 0, 0], [1, 0, 0]),
        (geometry.yaw_mass, 0.080, 0.065),
    )):
        length = 0 if i == 0 else geometry.links[i - 1]
        center = [0, length / 2, 0] if i else geometry.yaw_com
        inertia = [0.00012, 0.00004, 0.00012] if i else geometry.yaw_inertia
        body = parent.add_body(name=name, pos=pos, mass=mass, ipos=center,
                               inertia=inertia, explicitinertial=True)
        body.add_joint(name=name, type=mujoco.mjtJoint.mjJNT_HINGE, axis=axis,
                       range=LIMITS[i], limited=1, damping=0.035, armature=0.004,
                       stiffness=spring_rates[i], springref=SPRING_REFS[i])
        motor = spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                                  biastype=mujoco.mjtBias.mjBIAS_AFFINE,
                                  forcelimited=1, forcerange=[-torque, torque])
        motor.gainprm[0] = KP
        motor.biasprm[:3] = [0, -KP, -0.65]
        if length:
            body.add_geom(name=f"link_{name}", type=mujoco.mjtGeom.mjGEOM_CAPSULE,
                          fromto=[0, 0, 0, 0, length, 0], size=[0.009, 0, 0],
                          contype=1, conaffinity=2, mass=0, rgba=[0.2, 0.49, 0.6, 1])
        if i == 1 and geometry.elbow_servo_mass:
            # The elbow servo housing rides at the end of the upper link.
            body.add_body(name="elbow_servo", pos=[0, length, 0], mass=geometry.elbow_servo_mass,
                          inertia=[0.000015, 0.000015, 0.000015], explicitinertial=True)
        parent = body

    x, y, z = geometry.base
    spec.worldbody.add_geom(name="pedestal", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                            pos=[x, y, (z - 0.030) / 2], size=[0.035, (z + 0.030) / 2, 0],
                            contype=0, conaffinity=0, rgba=[0.25, 0.29, 0.35, 1])
    spec.worldbody.add_geom(name="desk", type=mujoco.mjtGeom.mjGEOM_PLANE, pos=[0, 0, -0.030],
                            size=[0.55, 0.55, 0.01], contype=2, conaffinity=1,
                            rgba=[0.19, 0.22, 0.27, 1])
    spec.worldbody.add_light(pos=[-0.16, -0.08, 0.43], dir=[0.25, 0.1, -1])
    spec.attach(hand, frame=parent.add_frame(), prefix="", suffix="")
    hm.add_numpad(spec, params)
    spec.geom("numpad_case").contype, spec.geom("numpad_case").conaffinity = 2, 1
    if cad:
        add_arm_cad(spec, geometry == GEOMETRIES["inverted"])
    model = spec.compile()
    return model, seeded, controls, wrist_rotation @ contact_body


class RotaryTypingArm:
    def __init__(self, layout, timestep, torque, counterbalance=False, geometry=GEOMETRIES["original"],
                 cad=False, stock_shell=False):
        if cad and geometry == GEOMETRIES["original"]:
            raise ValueError("CAD meshes are available for the compact and inverted geometries")
        inverted = geometry == GEOMETRIES["inverted"]
        self.params = hm.SimParams(timestep_s=timestep)
        self.geometry = geometry
        self.spring_rates = np.array(geometry.spring_rates) if counterbalance else np.zeros(len(self.joint_names))
        self.model, self.seeded, self.finger_ctrl, self.tip_reference = build_scene(
            layout, self.params, torque, self.spring_rates, geometry, cad or inverted, stock_shell)
        self.setup(torque, inverted)

    speed = TCP_SPEED
    press_z = DEPTH
    joint_names = JOINTS
    spring_refs = SPRING_REFS

    def ik(self, position):
        return position_ik(position, self.tip_reference, self.geometry)

    def setup(self, torque, inverted=False):
        self.data = mujoco.MjData(self.model)
        self.viewer = None
        self.events = KeyEvents(self.model, self.params)
        self.motor_ids = [self.model.actuator(name).id for name in self.joint_names]
        self.joints = [self.model.joint(name).qposadr[0] for name in self.joint_names]
        self.dofs = [self.model.joint(name).dofadr[0] for name in self.joint_names]
        self.finger_ids = [self.model.actuator(name).id for name in hm.MOTORS]
        obstacle_names = ("desk", "numpad_case")
        if inverted:
            obstacle_names += tuple(f"cad_{name}" for name in EDGE_FIXTURES)
        self.obstacles = {self.model.geom(name).id for name in obstacle_names}
        self.key_caps = {self.model.geom(f"keycap_{key}").id for key in hm.geo.LAYOUT}
        self.collision_names = set()
        self.key_contact_geoms = set()
        self.peak_torque = np.zeros(len(self.joint_names))
        self.peak_angle = np.zeros(len(self.joint_names))
        self.limit = torque
        self.saturated_steps = 0

    def spring_torque(self):
        return self.spring_rates * (self.spring_refs - self.data.qpos[self.joints])

    def advance(self, angles):
        # The bias term offsets modeled gravity via the same capped motors.
        spring = self.spring_torque()
        self.data.ctrl[self.motor_ids] = angles + (self.data.qfrc_bias[self.dofs] - spring) / KP
        mujoco.mj_step(self.model, self.data)
        if not np.isfinite(self.data.qpos).all():
            raise RuntimeError("Non-finite MuJoCo state")
        self.events.observe(self.data)
        torque = np.abs(self.data.actuator_force[self.motor_ids])
        self.peak_torque = np.maximum(self.peak_torque, torque)
        self.peak_angle = np.maximum(self.peak_angle, np.abs(self.data.qpos[self.joints] - angles))
        self.saturated_steps += int(np.any(torque >= self.limit - 1e-6))
        for contact in self.data.contact:
            left, right = contact.geom
            for first, second in ((left, right), (right, left)):
                if first in self.obstacles:
                    self.collision_names.add(self.model.geom(first).name)
                if first in self.key_caps:
                    self.key_contact_geoms.add(self.model.geom(second).name)
        if self.viewer and round(self.data.time / self.model.opt.timestep) % 16 == 0:
            self.viewer.sync()
            time.sleep(16 * self.model.opt.timestep)

    def seed_at(self, position, settle):
        hm.zero_state(self.model, self.data)
        self.events = KeyEvents(self.model, self.params)
        self.position = position
        angles = self.ik(self.position)
        self.data.qpos[self.joints] = angles
        for name, value in self.seeded.items():
            self.data.joint(name).qpos[:] = value
        self.data.ctrl[self.finger_ids] = self.finger_ctrl
        mujoco.mj_forward(self.model, self.data)
        self.hold(settle)
        return self.report(())

    def reset(self):
        return self.seed_at(self.raised("5"), 0.30)

    @staticmethod
    def raised(key):
        return np.r_[np.array(hm.geo.key_center(key)) / 1000, TRANSIT_Z]

    def hold(self, seconds):
        angles = self.ik(self.position)
        for _ in range(round(seconds / self.model.opt.timestep)):
            self.advance(angles)

    def transition(self, start, position):
        distance = position - start
        dt = self.model.opt.timestep
        # Validate the complete path before moving and cap the peak joint speed.
        points = np.linspace(0, 1, 17)
        waypoints = np.stack([self.ik(start + distance * t * t * (3 - 2 * t))
                              for t in points])
        duration = max(1.5 * np.linalg.norm(distance) / self.speed,
                       16 * np.abs(np.diff(waypoints, axis=0)).max() / MAX_JOINT_SPEED)
        steps = int(np.ceil(duration / dt))
        for i in range(1, steps + 1):
            t = i / steps
            target = start + distance * t * t * (3 - 2 * t)
            yield self.ik(target)

    def move(self, position):
        for angles in self.transition(self.position, position):
            self.advance(angles)
        self.position = position

    def report(self, sequence):
        result = self.events.report(sequence)
        result["obstacle_contacts"] = sorted(self.collision_names)
        result["key_contact_geoms"] = sorted(self.key_contact_geoms)
        result["passed"] &= not self.collision_names
        result["peak_torque_nm"] = dict(zip(self.joint_names, self.peak_torque.round(3).tolist()))
        result["peak_tracking_error_deg"] = dict(zip(self.joint_names, np.rad2deg(self.peak_angle).round(2).tolist()))
        result["saturated_steps"] = self.saturated_steps
        self.collision_names.clear()
        self.key_contact_geoms.clear()
        self.peak_torque.fill(0)
        self.peak_angle.fill(0)
        self.saturated_steps = 0
        return result

    def type(self, sequence):
        start = self.data.time
        for key in sequence:
            first_edge = len(self.events.events)
            raised = self.raised(key)
            self.move(raised)
            self.move(np.r_[raised[:2], self.press_z])
            self.hold(0.15)
            self.move(raised)
            self.hold(0.10)
            if (self.events.down.any() or self.collision_names
                    or self.events.events[first_edge:] != [[key, "down"], [key, "up"]]):
                break
        result = self.report(sequence)
        result["time_s"] = round(self.data.time - start, 3)
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence", action="append")
    parser.add_argument("--pairs", action="store_true")
    parser.add_argument("--view", action="store_true")
    parser.add_argument("--geometry", choices=GEOMETRIES, default="original")
    parser.add_argument("--cad", action="store_true", help="Use prototype CAD meshes (automatic for inverted)")
    parser.add_argument("--stock-shell", action="store_true", help="Use Pollen's original finger shells")
    parser.add_argument("--timestep", type=float, default=0.001)
    parser.add_argument("--torque-nm", type=float, default=TORQUE)
    parser.add_argument("--counterbalance", action="store_true", help="Use the selected geometry's torsion springs")
    args = parser.parse_args()
    if args.cad and args.geometry == "original":
        parser.error("--cad requires --geometry compact or --geometry inverted")
    sequences = args.sequence or [*KEYS, "0123456789.", "9.090"]
    if args.pairs:
        sequences += ["".join(pair) for pair in itertools.product(KEYS, repeat=2)]
    if (not np.isfinite([args.timestep, args.torque_nm]).all() or min(args.timestep, args.torque_nm) <= 0
            or any(not text or any(key not in KEYS for key in text) for text in sequences)):
        parser.error("Use a positive step and torque limit and nonempty digit/period sequences")
    layout = json.loads((hm.TYPING_SHELL / "sim-layout.json").read_text())
    arm = RotaryTypingArm(layout, args.timestep, args.torque_nm, args.counterbalance,
                         GEOMETRIES[args.geometry], args.cad, args.stock_shell)

    def run():
        startup = arm.reset()
        trials = {text: arm.type(text) for text in sequences} if startup["passed"] else {}
        print(json.dumps({"geometry": args.geometry, "stock_shell": args.stock_shell,
                          "torque_limit_nm": args.torque_nm, "timestep_s": args.timestep,
                          "counterbalance": args.counterbalance, "startup": startup, "trials": trials}, indent=2))
        return 0 if startup["passed"] and all(trial["passed"] for trial in trials.values()) else 1

    return run_with_viewer(arm, run) if args.view else run()


if __name__ == "__main__":
    raise SystemExit(main())
