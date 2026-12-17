"""Check column pose transforms and static gravity loads with the two extension springs."""

import json

import mujoco
import numpy as np
import trimesh
from column_reach import OUT, wrist
from probe_short_so100 import ADAPTER, TORQUE, WRIST, ShortArm
from so100_stock_reach import short_args


def main():
    design = json.loads((OUT / "poses.json").read_text())
    ext, pitch = design["extension_mm"], design["pitch_deg"]
    args = short_args(spring=0)
    args.extensions = True
    arm = ShortArm(args)
    model, data = arm.model, arm.data
    hand = model.body(WRIST)
    hand.pos[:] = [0, ADAPTER + ext / 1000, 0]
    # Apply pitch in roll-face coordinates, before the hand's frame rotation.
    quat = np.zeros(4)
    mujoco.mju_axisAngle2Quat(quat, np.array([1.0, 0.0, 0.0]), np.deg2rad(pitch))
    mujoco.mju_mulQuat(hand.quat, quat, hand.quat.copy())
    part = trimesh.load_mesh(OUT / "wrist_adapter.stl")
    roll = model.body("roll")
    roll.mass[0] = part.volume * 1.24e-6  # solid PLA assumption, kg/mm³
    x, y, z = part.center_mass / 1000
    roll.ipos[:] = [x, -z, y]
    mujoco.mj_setConst(model, data)
    print("Assumed adapter mass (g)", roll.mass[0] * 1000)
    for name, value in arm.seeded.items():
        data.joint(name).qpos[:] = value
    for row, q in design["arm_deg"].items():
        data.qpos[arm.joints] = np.deg2rad(q)
        mujoco.mj_forward(model, data)
        p, r = wrist(q, ext, pitch)
        np.testing.assert_allclose(data.body(WRIST).xpos * 1000, p, atol=1e-6)
        np.testing.assert_allclose(data.body(WRIST).xmat.reshape(3, 3), r, atol=1e-8)
        load = data.qfrc_bias[arm.joints] - arm.spring_torque()
        print(row, "static Nm", load.round(4), "margin Nm", round(TORQUE - max(abs(load)), 4))
        if max(abs(load)) >= TORQUE:
            raise ValueError("static torque exceeds model budget")


if __name__ == "__main__":
    main()
