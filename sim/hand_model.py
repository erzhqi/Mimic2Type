"""Build the M4a MuJoCo scene: Pollen's right hand mounted palm-down over a numpad.

World frame = keypad frame in metres: origin at the center of the `5` keycap
top, x toward `6`, y toward `8`, z up (the same frame as capture/m2_geometry.py,
which uses millimetres).

Everything numeric here is provisional (M4a). Values come from datasheets, the
pinned Pollen model and upstream firmware, or are marked as assumptions in
DEFAULTS. M4b replaces them with values fitted to M3 bench data.
"""

from dataclasses import dataclass, field, asdict
import hashlib
import json
from pathlib import Path
import sys

import mujoco
import numpy as np
from scipy.spatial import ConvexHull

import m1_ik

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "capture"))
import m2_geometry as geo  # noqa: E402

CACHE = ROOT / ".m4a"
FINGERS = 4
MOTORS = m1_ik.MOTOR_JOINTS
DISTAL = "parallel_pin_2_x_10__fee063fca0c8b40e46bbc4ffff61d999"
PROXIMAL = "parallel_pin_2_x_16__da4b7ddbe9d803fe3fbc70f2e822b99b"
SHELLS = {"distal": ("distal_shell", DISTAL), "proximal": ("proximal_shell", PROXIMAL)}
FINGER_NAMES = ["index", "middle", "ring", "thumb"]  # finger1..finger4 in Pollen's model
TYPING_SHELL = ROOT / "hardware" / "typing_finger"
TYPING_FINGERS = (1, 2)  # middle and ring


def finger_body(base, finger):
    return base if finger == 0 else f"{base}_{finger + 1}"


@dataclass
class ServoParams:
    # STS3032 stall torque 4.5 kg.cm at 6 V (Feetech listing) = 0.441 N m.
    force_limit_nm: float = 0.441
    # Assumption: proportional gain that saturates at ~0.11 rad (6 deg) of error.
    kp_nm_per_rad: float = 4.0
    # Assumptions, to be fitted in M4b from the M3 step response.
    damping: float = 0.1
    armature: float = 0.002
    frictionloss: float = 0.01
    # Upstream firmware goal speed 1500 steps/s and acceleration 50; the STS
    # acceleration register is taken as 100 steps/s^2 per unit (assumption).
    speed_steps_s: float = 1500.0
    accel_steps_s2: float = 5000.0


@dataclass
class KeyParams:
    # Cherry MX Red datasheet: 45 cN at 2.0 mm pre-travel, 4.0 mm total travel,
    # bounce typically < 1 ms.
    actuation_force_n: float = 0.45
    actuation_mm: float = 2.0
    travel_mm: float = 4.0
    # Assumptions: 30 cN preload at rest (linear spring), 0.1 mm release hysteresis.
    preload_n: float = 0.30
    hysteresis_mm: float = 0.1
    mass_kg: float = 0.004
    damping: float = 0.3
    # Keycap: 1u base 18.0 mm (19.05 mm pitch minus ~1 mm gap), flat 13 mm top, 8 mm tall.
    gap_mm: float = 1.05
    top_inset_mm: float = 2.5
    height_mm: float = 8.0

    @property
    def stiffness(self):
        return (self.actuation_force_n - self.preload_n) / (self.actuation_mm / 1000)


@dataclass
class TimingParams:
    # Placeholders until M2/M3 measure them.
    command_delay_ms: float = 5.0
    usb_poll_ms: float = 8.0
    debounce_ms: float = 0.0
    control_interval_ms: float = 10.0


@dataclass
class Mount:
    """Palm origin in the keypad frame (mm) and extra rotations (deg).

    At zero yaw and pitch the palm faces down (-z), the fingers point toward
    `8` (+y), and the index finger is to the left (-x) of the ring finger.
    """
    x_mm: float = 0.0
    y_mm: float = -150.0
    z_mm: float = 60.0
    yaw_deg: float = 0.0
    pitch_deg: float = 0.0

    def rotation(self):
        base = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]])
        yaw, pitch = np.radians(self.yaw_deg), np.radians(self.pitch_deg)
        rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
        rx = np.array([[1, 0, 0], [0, np.cos(pitch), -np.sin(pitch)], [0, np.sin(pitch), np.cos(pitch)]])
        return rz @ rx @ base

    def position(self):
        return np.array([self.x_mm, self.y_mm, self.z_mm]) / 1000

    def quat(self):
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, self.rotation().reshape(-1))
        return q


@dataclass
class SimParams:
    timestep_s: float = 0.001
    servo: ServoParams = field(default_factory=ServoParams)
    key: KeyParams = field(default_factory=KeyParams)
    timing: TimingParams = field(default_factory=TimingParams)
    gravity: bool = True
    contact_friction: float = 0.6

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, data):
        data = dict(data)
        return cls(servo=ServoParams(**data.pop("servo", {})), key=KeyParams(**data.pop("key", {})),
                   timing=TimingParams(**data.pop("timing", {})), **data)


def robot_xml(worktree=None):
    worktree = Path(worktree or m1_ik.DEFAULT_WORKTREE).expanduser().resolve()
    error = m1_ik.check_worktree(worktree)
    if error:
        raise SystemExit(error)
    return m1_ik.demo_dir(worktree) / "AHSimulation" / "AHSimulation" / "AH_Right" / "mjcf" / "robot.xml"


def keycap_vertices(key, params):
    """Frustum vertices (m) in the key body frame, top face at z = 0."""
    x_min, x_max, y_min, y_max = geo.key_cell(key)
    cx, cy = geo.key_center(key)
    half_x = (x_max - x_min - params.gap_mm) / 2
    half_y = (y_max - y_min - params.gap_mm) / 2
    inset = params.top_inset_mm
    corners = []
    for z, hx, hy in ((0.0, half_x - inset, half_y - inset), (-params.height_mm, half_x, half_y)):
        corners += [(sx * hx, sy * hy, z) for sx in (-1, 1) for sy in (-1, 1)]
    return np.array(corners) / 1000, (cx / 1000, cy / 1000)


def set_hand_dynamics(spec, params):
    servo = params.servo
    for joint in spec.joints:
        if joint.name in MOTORS:
            joint.damping = servo.damping
            joint.armature = servo.armature
            joint.frictionloss = servo.frictionloss
        else:
            # Pollen's CAD defaults give every passive joint 0.1 N m friction and
            # 0.005 armature, which dominate the tiny linkage parts.
            joint.damping = 1e-4
            joint.armature = 1e-6
            joint.frictionloss = 0.0
    for actuator in spec.actuators:
        actuator.gainprm[0] = servo.kp_nm_per_rad
        actuator.biasprm[0] = 0.0
        actuator.biasprm[1] = -servo.kp_nm_per_rad
        actuator.biasprm[2] = 0.0
        actuator.forcelimited = 1
        actuator.forcerange = [-servo.force_limit_nm, servo.force_limit_nm]


def add_finger_collision(spec, params):
    """Duplicate each finger's distal and proximal shell mesh as a collision geom."""
    for finger in range(FINGERS):
        for part, (mesh, base) in SHELLS.items():
            body = spec.body(finger_body(base, finger))
            visual = next(g for g in body.geoms if g.meshname == mesh)
            geom = body.add_geom()
            geom.name = f"finger{finger + 1}_{part}_collision"
            geom.type = mujoco.mjtGeom.mjGEOM_MESH
            geom.meshname = mesh
            geom.pos = visual.pos
            geom.quat = visual.quat
            geom.contype = 1
            geom.conaffinity = 2
            geom.group = 3
            geom.condim = 3
            geom.friction = [params.contact_friction, 0.005, 0.0001]
            geom.mass = 0
            geom.density = 0


def add_numpad(spec, params):
    key = params.key
    base = spec.worldbody.add_body(name="numpad")
    plate = base.add_geom(name="numpad_case", type=mujoco.mjtGeom.mjGEOM_BOX,
                          size=[0.045, 0.057, 0.005], pos=[0.0095, 0.0, -0.016],
                          contype=0, conaffinity=0, rgba=[0.15, 0.15, 0.17, 1])
    plate.group = 1
    for name in geo.LAYOUT:
        vertices, (cx, cy) = keycap_vertices(name, key)
        mesh = spec.add_mesh()
        mesh.name = f"keycap_{name}"
        mesh.uservert = vertices.reshape(-1).tolist()
        body = base.add_body(name=f"key_{name}", pos=[cx, cy, 0.0])
        joint = body.add_joint(name=f"key_{name}", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1])
        joint.range = [-key.travel_mm / 1000, 0.0]
        joint.limited = 1
        # Stiff stops so the key bottoms out at its travel and rests at the top.
        joint.solref_limit = [2 * params.timestep_s, 1.0]
        joint.solimp_limit = [0.99, 0.999, 0.0001, 0.5, 2]
        joint.stiffness = key.stiffness
        joint.springref = key.preload_n / key.stiffness
        joint.damping = key.damping
        joint.armature = 0.0
        geom = body.add_geom(name=f"keycap_{name}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=mesh.name,
                             contype=2, conaffinity=1, condim=3, rgba=[0.85, 0.85, 0.82, 1])
        geom.friction = [params.contact_friction, 0.005, 0.0001]
        geom.mass = key.mass_kg
    return base


def add_typing_shells(spec, params):
    """Replace the visual shell and add the tip collider in the stock shell frame."""
    for name in ("typing_shell", "typing_tip"):
        spec.add_mesh(name=name, file=str(TYPING_SHELL / f"{name}.stl"), scale=[0.001] * 3)
    for finger in TYPING_FINGERS:
        body = spec.body(finger_body(DISTAL, finger))
        visual = next(g for g in body.geoms if g.meshname == "distal_shell" and g.contype == 0)
        visual.meshname = "typing_shell"
        body.add_geom(
            name=f"finger{finger + 1}_typing_tip", type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname="typing_tip", pos=visual.pos, quat=visual.quat, group=3,
            contype=1, conaffinity=2, condim=3, mass=0, density=0,
            friction=[params.contact_friction, 0.005, 0.0001],
        )


def build_spec(params=None, mount=None, worktree=None, numpad=True, typing_shell=False):
    params = params or SimParams()
    mount = mount or Mount()
    spec = mujoco.MjSpec.from_file(str(robot_xml(worktree)))
    spec.option.timestep = params.timestep_s
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.gravity = [0, 0, -9.81 if params.gravity else 0.0]
    root = spec.body("r_wrist_interface")
    root.pos = mount.position()
    root.quat = mount.quat()
    set_hand_dynamics(spec, params)
    add_finger_collision(spec, params)
    if typing_shell:
        add_typing_shells(spec, params)
    if numpad:
        add_numpad(spec, params)
        light = spec.worldbody.add_light()
        light.pos = [0, -0.1, 0.4]
        light.dir = [0, 0.2, -1]
    return spec


def motor_qpos_indices(model):
    return np.array([model.jnt_qposadr[model.joint(name).id] for name in MOTORS])


def zero_state(model, data):
    """Pollen's `zero` keyframe pose: every joint at rest on the intended branch."""
    mujoco.mj_resetData(model, data)
    data.qpos[:] = model.qpos0
    mujoco.mj_forward(model, data)


# ---------------------------------------------------------------------------
# Kinematic grid. Each finger has two motors, so its shells move on a 2-D
# family of poses. The grid stores those poses in the hand frame once, so a
# mount search only needs rigid transforms.

GRID_STEP = 0.02
FLEX_RANGE = (-1.2, 1.4)
ABD_RANGE = (-1.2, 1.2)


def shell_hulls(model):
    """Convex-hull vertices of each finger's shells in their body frames, (finger, part) -> (N, 3)."""
    hulls = {}
    for finger in range(FINGERS):
        for part, (mesh, base) in SHELLS.items():
            body = model.body(finger_body(base, finger)).id
            geom = next(g for g in range(model.ngeom)
                        if model.geom_bodyid[g] == body and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
                        and model.mesh(model.geom_dataid[g]).name == mesh)
            hulls[(finger, part)] = geom_hull(model, geom)
        tip = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"finger{finger + 1}_typing_tip")
        if tip >= 0:
            # Keep both components for clearance. Never take a hull of their union.
            hulls[(finger, "distal")] = np.vstack((hulls[(finger, "distal")], geom_hull(model, tip)))
    return hulls


def geom_hull(model, geom):
    mesh = model.geom_dataid[geom]
    start = model.mesh_vertadr[mesh]
    vertices = model.mesh_vert[start:start + model.mesh_vertnum[mesh]]
    rotation = np.zeros(9)
    mujoco.mju_quat2Mat(rotation, model.geom_quat[geom])
    return vertices[ConvexHull(vertices).vertices] @ rotation.reshape(3, 3).T + model.geom_pos[geom]


def grid_axes():
    flex = np.round(np.arange(FLEX_RANGE[0], FLEX_RANGE[1] + 1e-9, GRID_STEP), 6)
    abd = np.round(np.arange(ABD_RANGE[0], ABD_RANGE[1] + 1e-9, GRID_STEP), 6)
    return flex, abd


def motors_from(flex, abd):
    """Motor angles of one finger from flexion and abduction (rad): m1 = abd + flex, m2 = abd - flex."""
    return abd + flex, abd - flex


def _settle(model, data, ctrl, motor_q, max_steps=400):
    data.ctrl[:] = ctrl
    for step in range(max_steps):
        mujoco.mj_step(model, data)
        if step >= 10 and np.abs(data.qpos[motor_q] - ctrl).max() < 2e-4 and np.abs(data.qvel).max() < 1e-3:
            return True
    return False


def compute_grid(worktree=None, progress=True):
    """Walk the (flex, abd) grid continuously from the keyframe and record shell body poses."""
    params = SimParams(gravity=False, timestep_s=0.001)
    params.servo = ServoParams(kp_nm_per_rad=60.0, force_limit_nm=100.0, damping=0.6,
                               armature=0.002, frictionloss=0.0)
    model = build_spec(params, Mount(x_mm=0, y_mm=0, z_mm=0, yaw_deg=0, pitch_deg=0), worktree,
                       numpad=False)
    root = model.body("r_wrist_interface")
    root.pos = [0, 0, 0]
    root.quat = [1, 0, 0, 0]
    model = model.compile()
    data = mujoco.MjData(model)
    zero_state(model, data)
    motor_q = motor_qpos_indices(model)
    lo, hi = model.jnt_range[[model.joint(n).id for n in MOTORS]].T
    flex, abd = grid_axes()
    bodies = [[model.body(finger_body(base, f)).id for f in range(FINGERS)] for _, base in SHELLS.values()]
    shape = (len(flex), len(abd), FINGERS)
    pos = np.full(shape + (2, 3), np.nan)
    quat = np.full(shape + (2, 4), np.nan)
    valid = np.zeros(shape, dtype=bool)

    def record(i, j):
        for f in range(FINGERS):
            m1, m2 = motors_from(flex[i], abd[j])
            inside = lo[2 * f] <= m1 <= hi[2 * f] and lo[2 * f + 1] <= m2 <= hi[2 * f + 1]
            error = max(abs(data.qpos[motor_q[2 * f]] - m1), abs(data.qpos[motor_q[2 * f + 1]] - m2))
            if inside and error < 1e-3:
                valid[i, j, f] = True
                for p, ids in enumerate(bodies):
                    pos[i, j, f, p] = data.xpos[ids[f]]
                    quat[i, j, f, p] = data.xquat[ids[f]]

    def move(i, j):
        ctrl = np.empty(8)
        m1, m2 = motors_from(flex[i], abd[j])
        ctrl[0::2] = np.clip(m1, lo[0::2], hi[0::2])
        ctrl[1::2] = np.clip(m2, lo[1::2], hi[1::2])
        _settle(model, data, ctrl, motor_q)
        record(i, j)

    i0 = int(np.argmin(np.abs(flex))); j0 = int(np.argmin(np.abs(abd)))
    for direction in (1, -1):
        zero_state(model, data)
        rows = range(i0, len(flex)) if direction > 0 else range(i0 - 1, -1, -1)
        for i in rows:
            move(i, j0)
            row_state = (data.qpos.copy(), data.qvel.copy())
            for side in (range(j0 + 1, len(abd)), range(j0 - 1, -1, -1)):
                data.qpos[:], data.qvel[:] = row_state[0], row_state[1]
                mujoco.mj_forward(model, data)
                for j in side:
                    move(i, j)
            data.qpos[:], data.qvel[:] = row_state[0], 0
            mujoco.mj_forward(model, data)
            if progress and i % 10 == 0:
                print(f"  grid row flex={flex[i]:+.2f}", flush=True)
    return {"flex": flex, "abd": abd, "pos": pos, "quat": quat, "valid": valid,
            "motor_lo": lo, "motor_hi": hi}


def grid_key(worktree=None):
    text = json.dumps({"pollen": m1_ik.POLLEN_REVISION, "step": GRID_STEP, "flex": FLEX_RANGE,
                       "abd": ABD_RANGE, "version": 1})
    return hashlib.sha1(text.encode()).hexdigest()[:12]


def load_grid(worktree=None):
    path = CACHE / f"fk_grid_{grid_key(worktree)}.npz"
    if not path.exists():
        print(f"Computing the finger pose grid (cached in {path}) ...", flush=True)
        CACHE.mkdir(exist_ok=True)
        np.savez_compressed(path, **compute_grid(worktree))
    return dict(np.load(path))
