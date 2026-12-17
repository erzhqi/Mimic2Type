"""Direct-mounted Amazing Hand on the four-axis shortened SO100 follower."""

import argparse
import itertools
import json

import mujoco
import numpy as np
from probe_rotary_arm import (
    KEYS,
    KP,
    STOCK_TIP,
    TORQUE,
    WRIST,
    RotaryTypingArm,
    hand_reference,
    hm,
    run_with_viewer,
)

MESHES = hm.ROOT / "hardware/short_so100/meshes.npz"
LENGTH = 0.116004
OFFSET = 0.0306
ROLL_FACE = 0.061096
ADAPTER = 0.0098
LIMITS = np.deg2rad([[-45, 45], [-10, 115], [-143, 20], [-90, 90]])


# Two mirrored eye pairs, relative to the shoulder in pan and lift frames.
FIXED = np.array([-0.050, 0.035])
MOVING = np.array([0.060, 0.015])
RATE = 170.0  # N/m per side
ZERO_FORCE = 0.045  # extrapolated zero of the loaded force curve, metres


def printed_mesh(name, meshes):
    """Return the two new STL prints to their joint frames, in metres."""
    if name not in ("pan4", "lift9"):
        return meshes[name], meshes[name + "_faces"]
    import trimesh

    filename = "rotation_pitch_spring.stl" if name == "pan4" else "upper_arm_spring.stl"
    part = trimesh.load(MESHES.parent / "print" / filename)
    # Undo the print rotation. Both designs are symmetric in eye X.
    # Lower Z and front Y are unchanged from the pinned source mesh.
    xyz = part.vertices[:, [2, 1, 0]] * [-0.001, 0.001, 0.001]
    xyz[:, 0] += 0.042
    xyz[:, 1] += meshes[name][:, 1].max() - xyz[:, 1].max()
    xyz[:, 2] += meshes[name][:, 2].min() - xyz[:, 2].min()
    return xyz, part.faces


def add_extension_pair(spec):
    for side, x in (("left", -0.048), ("right", 0.048)):
        tendon = spec.add_tendon(
            name=f"assist_{side}",
            stiffness=RATE,
            springlength=[0.0, ZERO_FORCE],
            width=0.003,
            rgba=[1.0, 0.62, 0.12, 1.0],
        )
        for body, (y, z) in (("pan", FIXED + [OFFSET, 0.119]), ("lift", MOVING)):
            site = f"{body}_{side}_eye"
            spec.body(body).add_site(name=site, pos=[x, y, z], size=[0.004, 0, 0])
            tendon.wrap_site(site)
    # Lumped allowances for brackets, springs and fasteners, no bracket collisions.
    for body, mass, pos in (("pan", 0.050, [0, -0.015, 0.107]), ("lift", 0.030, [0, *MOVING])):
        spec.body(body).add_body(
            name=body + "_hardware",
            pos=pos,
            mass=mass,
            ipos=[0, 0, 0],
            inertia=[0.00004, 0.00004, 0.00004],
            explicitinertial=True,
        )


class ShortArm(RotaryTypingArm):
    joint_names = ("pan", "lift", "pitch", "roll")
    spring_refs = np.array([0.0, 2.3, 0.0, 0.0])

    def __init__(self, args, *, column_mount=None):
        self.extensions = args.extensions
        self.spring_span = [np.inf, 0.0]
        self.speed = args.speed_mm_s / 1000
        self.press_z = args.press_mm / 1000
        self.offset = args.aim_mm / 1000
        self.lift = args.lift_mm / 1000
        self.params = hm.SimParams(timestep_s=args.timestep)
        self.origin = np.array([-0.022, -args.distance_mm / 1000, 0.089])
        self.spring_rates = np.array([0.0, args.spring, 0.0, 0.0])
        layout = json.loads((hm.TYPING_SHELL / "sim-layout.json").read_text())
        hand = hm.build_spec(self.params, hm.Mount(), numpad=False)
        self.seeded, self.finger_ctrl, local = hand_reference(layout, self.params, hand, True)
        hand.body(WRIST).pos = [0, ADAPTER, 0]
        if column_mount is not None:
            hand.body(WRIST).pos = [0, ADAPTER + column_mount.extension, 0]
            quat = np.zeros(4)
            mujoco.mju_mulQuat(quat, column_mount.rotation, hand.body(WRIST).quat)
            hand.body(WRIST).quat = quat
            # Distinct bits enable inter-finger contacts without collisions
            # between adjacent links of the same finger.
            for f in range(hm.FINGERS):
                for part in hm.SHELLS:
                    g = hand.geom(f"finger{f + 1}_{part}_collision")
                    bit = 16 << f
                    g.contype |= bit
                    g.conaffinity |= 240 ^ bit
            # Fixed palm meshes also need to see the desk, keys and case.
            for geom in hand.body(WRIST).geoms:
                if geom.meshname:
                    geom.contype = 1
                    geom.conaffinity = 2
        roll = np.deg2rad(args.roll_deg)
        self.roll = roll
        x, y, z = hm.Mount().rotation() @ local
        self.tip_reference = np.array(
            [
                x * np.cos(roll) + z * np.sin(roll),
                y + ROLL_FACE + ADAPTER,
                z * np.cos(roll) - x * np.sin(roll),
            ]
        )
        spec = mujoco.MjSpec()
        spec.compiler.degree = False
        spec.option.timestep = args.timestep
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        base = spec.worldbody.add_body(
            name="base",
            ipos=[0, 0, 0],
            mass=1,
            inertia=[0.01] * 3,
            explicitinertial=True,
            pos=self.origin - [0, 0, 0.119],
        )
        # SO100 URDF retained link masses and diagonal inertia estimates.
        links = [
            ([0, 0, 0], [0, 0, 1], 0.119226, [0, 0.03109, 0.0756], [59.43, 31.37, 59.0]),
            ([0, OFFSET, 0.119], [1, 0, 0], 0.162409, [0, 0.06885, 0.01393], [213.3, 167.2, 70.15]),
            ([0, LENGTH, 0], [1, 0, 0], 0.066132, [0.00853, 0.03523, 0], [34.54, 23.9, 19.47]),
            ([0, ROLL_FACE, 0], [0, 1, 0], 0.006, [0, 0.003, 0], [1, 2, 1]),
        ]
        parent = base
        for i, (name, (pos, axis, mass, center, inertia)) in enumerate(zip(self.joint_names, links)):
            parent = parent.add_body(
                name=name,
                pos=pos,
                mass=mass,
                ipos=center,
                inertia=np.array(inertia) * 1e-6,
                explicitinertial=True,
            )
            if column_mount is not None and name == "roll":
                parent.mass = column_mount.mass
                parent.ipos = column_mount.center
                parent.inertia = column_mount.inertia
                parent.iquat = column_mount.iquat
            parent.add_joint(
                name=name,
                type=mujoco.mjtJoint.mjJNT_HINGE,
                axis=axis,
                range=LIMITS[i],
                limited=1,
                damping=0.035,
                armature=0.004,
                stiffness=self.spring_rates[i],
                springref=self.spring_refs[i],
            )
            motor = spec.add_actuator(
                name=name,
                target=name,
                trntype=mujoco.mjtTrn.mjTRN_JOINT,
                biastype=mujoco.mjtBias.mjBIAS_AFFINE,
                forcelimited=1,
                forcerange=[-TORQUE, TORQUE],
            )
            motor.gainprm[0] = KP
            motor.biasprm[:3] = [0, -KP, -0.65]
        with np.load(MESHES) as meshes:
            for name in meshes.files:
                if name.endswith("_faces"):
                    continue
                body = name.split("_")[0].rstrip("0123456789")
                if column_mount is not None and name == "roll_adapter":
                    vertices, faces = column_mount.mesh.vertices, column_mount.mesh.faces
                elif self.extensions:
                    vertices, faces = printed_mesh(name, meshes)
                else:
                    vertices, faces = meshes[name], meshes[name + "_faces"]
                spec.add_mesh(
                    name=name,
                    uservert=vertices.ravel(),
                    userface=faces.ravel(),
                    maxhullvert=64,
                )
                dark = name in ("base7", "pan8", "lift15", "pitch18")
                # Nonadjacent arm/hand collision masks. Adjacent fork and
                # servo convex hulls overlap at the pivot by construction.
                mask = {"base": 12, "pan": 12, "lift": 5, "pitch": 1, "roll": 1}[body]
                affinity = 8 if body in ("pitch", "roll") else 0
                if column_mount is not None and body in ("lift", "pitch", "roll"):
                    affinity |= 2  # moving links against keys, case and desk
                spec.body(body).add_geom(
                    name=name,
                    type=mujoco.mjtGeom.mjGEOM_MESH,
                    meshname=name,
                    mass=0,
                    contype=mask,
                    conaffinity=affinity,
                    rgba=[0.15, 0.17, 0.19, 1] if dark else [0.22, 0.51, 0.65, 1],
                )
        if self.extensions:
            add_extension_pair(spec)
        spec.worldbody.add_geom(
            name="desk",
            type=mujoco.mjtGeom.mjGEOM_PLANE,
            pos=[0, 0, -0.030],
            size=[0.55, 0.55, 0.01],
            contype=2,
            conaffinity=1,
            rgba=[0.2, 0.22, 0.27, 1],
        )
        spec.worldbody.add_light(pos=[-0.16, -0.08, 0.43], dir=[0.25, 0.1, -1])
        for g in hand.geoms:
            g.conaffinity |= 4
        spec.attach(hand, frame=parent.add_frame(), prefix="", suffix="")
        hm.add_numpad(spec, self.params)
        spec.geom("numpad_case").contype, spec.geom("numpad_case").conaffinity = 2, 1
        self.model = spec.compile()
        self.setup(TORQUE)

        self.obstacles.update(
            self.model.geom(n).id
            for n in meshes.files
            if n.startswith(("base", "pan", "lift")) and not n.endswith("_faces")
        )

    def spring_torque(self):
        if not self.extensions:
            return super().spring_torque()
        # Straight eye-to-eye line. Recompute from the current angle because
        # mj_step leaves tendon positions at the previous integration point.
        q = self.data.qpos[self.joints[1]]
        c, s = np.cos(q), np.sin(q)
        y = c * MOVING[0] - s * MOVING[1]
        z = s * MOVING[0] + c * MOVING[1]
        length = np.hypot(y - FIXED[0], z - FIXED[1])
        self.spring_span = [min(length, self.spring_span[0]), max(length, self.spring_span[1])]
        force = RATE * max(length - ZERO_FORCE, 0.0)
        moment = 2 * force * (y * FIXED[1] - z * FIXED[0]) / length
        return np.array([0.0, moment, 0.0, 0.0])

    def raised(self, key):
        x, y = hm.geo.key_center(key)
        return np.array([x / 1000, y / 1000 + self.offset, self.lift])

    def ik(self, position):
        dx, dy, dz = position - self.origin
        x, y, z = self.tip_reference
        if dx * dx + dy * dy <= x * x:
            raise ValueError("target inside pan offset")
        radius = np.sqrt(dx * dx + dy * dy - x * x)
        yaw = np.arctan2(dy, dx) - np.arctan2(radius, x)
        r = radius - OFFSET
        reach = np.hypot(y, z)
        cosine = (r * r + dz * dz - LENGTH**2 - reach**2) / (2 * LENGTH * reach)
        if not abs(cosine) <= 1:
            raise ValueError("outside reach")
        bend = -np.arccos(cosine)
        lift = np.arctan2(dz, r) - np.arctan2(reach * np.sin(bend), LENGTH + reach * cosine)
        angles = np.array([yaw, lift, bend - np.arctan2(z, y), self.roll])
        if np.any(angles < LIMITS[:, 0]) or np.any(angles > LIMITS[:, 1]):
            raise ValueError(f"joint limit at {np.rad2deg(angles).round(1)}")
        return angles

    def report(self, sequence):
        result = super().report(sequence)
        result["switches_and_contacts_ok"] = result["passed"]
        result["passed"] &= not result["saturated_steps"] and (
            not result["key_contact_geoms"] or result["key_contact_geoms"] == [STOCK_TIP]
        )
        return result

    def evaluate(self, key):
        raised = self.raised(key)
        trial = {}
        for phase, point in (("raised", raised), ("press", np.r_[raised[:2], self.press_z])):
            q = self.ik(point)
            hm.zero_state(self.model, self.data)
            self.data.qpos[self.joints] = q
            for name, value in self.seeded.items():
                self.data.joint(name).qpos[:] = value
            mujoco.mj_forward(self.model, self.data)
            trial[phase] = {
                "deg": np.rad2deg(q).round(3).tolist(),
                "gravity_nm": self.data.qfrc_bias[self.dofs].round(4).tolist(),
            }
        trial["startup"] = self.seed_at(raised, 0.30)
        trial["typing"] = self.type(key)
        trial["passed"] = trial["startup"]["passed"] and trial["typing"]["passed"]
        return trial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--speed-mm-s", type=float, default=60)
    parser.add_argument("--distance-mm", type=float, default=295)
    parser.add_argument("--aim-mm", type=float, default=-5)
    parser.add_argument("--press-mm", type=float, default=-3)
    parser.add_argument("--lift-mm", type=float, default=24)
    parser.add_argument("--roll-deg", type=float, default=0)
    assist = parser.add_mutually_exclusive_group()
    assist.add_argument("--spring", type=float, default=0)
    assist.add_argument("--extensions", action="store_true", help="Two shoulder extension springs")
    parser.add_argument("--timestep", type=float, default=0.001)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--sequence")
    group.add_argument("--pairs", action="store_true", help="Continuous sequence covering all ordered pairs")
    parser.add_argument("--view", action="store_true")
    args = parser.parse_args()
    if not all(np.isfinite(v) for v in vars(args).values() if isinstance(v, float)) or (
        min(args.speed_mm_s, args.distance_mm, args.timestep) <= 0
        or args.spring < 0
        or args.lift_mm <= args.press_mm
    ):
        parser.error("check distances, timestep, speed and spring rate")
    if args.sequence is not None and (not args.sequence or set(args.sequence) - set(KEYS)):
        parser.error("expected digits and periods")
    if args.pairs:
        # Order-two de Bruijn cycle, closed with its first symbol.
        args.sequence = (
            "".join(k + "".join(k + j for j in KEYS[i + 1 :]) for i, k in enumerate(KEYS)) + KEYS[0]
        )
        assert set(zip(args.sequence, args.sequence[1:])) == set(itertools.product(KEYS, repeat=2))
    arm = ShortArm(args)

    def run():
        result = {"settings": vars(args), "joints": arm.joint_names, "torque_limit_nm": TORQUE}
        if args.sequence:
            for k in set(args.sequence):
                raised = arm.raised(k)
                for point in (raised, np.r_[raised[:2], arm.press_z]):
                    try:
                        arm.ik(point)
                    except ValueError as error:
                        parser.error(f"key {k}: {error}")
            result["startup"] = arm.reset()
            result["typing"] = arm.type(args.sequence)
            passed = result["startup"]["passed"] and result["typing"]["passed"]
        else:
            trials = result["trials"] = {}
            for key in KEYS:
                try:
                    trials[key] = arm.evaluate(key)
                except ValueError as error:
                    trials[key] = {"passed": False, "error": str(error)}
            passed = all(t["passed"] for t in trials.values())
        if arm.extensions and np.isfinite(arm.spring_span[0]):
            span = np.array(arm.spring_span)
            result["spring_span_mm"] = (1000 * span).round(3).tolist()
            result["force_each_n"] = (RATE * np.maximum(span - ZERO_FORCE, 0)).round(3).tolist()
        result["passed"] = passed
        print(json.dumps(result, indent=2))
        return int(not passed)

    return run_with_viewer(arm, run) if args.view else run()


if __name__ == "__main__":
    raise SystemExit(main())
