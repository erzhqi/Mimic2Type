"""Export the MuJoCo working poses and optionally add the hand and keypad to the CAD preview."""

import argparse
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "sim"))
from arm_yz import export_glb  # noqa: E402
from probe_rotary_arm import DEPTH, GEOMETRIES, KEYS, TORQUE, RotaryTypingArm, hm, position_ik  # noqa: E402


def export_poses(arm, output):
    raised = {key: arm.raised(key) for key in KEYS}
    pressed = {key: np.r_[point[:2], DEPTH] for key, point in raised.items()}

    def angles(point):
        return np.rad2deg(position_ik(point, arm.tip_reference, arm.geometry)).round(4).tolist()

    # Check approach/retract and straight raised transfers, including interior samples.
    poses = {tuple(angles(p)) for key in KEYS for p in np.linspace(raised[key], pressed[key], 3)}
    for index, left in enumerate(KEYS):
        for right in KEYS[index + 1:]:
            poses.add(tuple(angles((raised[left] + raised[right]) / 2)))
    output.write_text(json.dumps({
        "raised_deg": {key: angles(point) for key, point in raised.items()},
        "pressed_deg": {key: angles(point) for key, point in pressed.items()},
        "cad_check_deg": sorted(poses),
    }, indent=2) + "\n")


def combine_preview(arm, cad_path, output):
    import trimesh

    cad = trimesh.load_scene(cad_path)
    arm.reset()
    with TemporaryDirectory() as temp:
        hand_path = Path(temp) / "hand_and_keypad.glb"
        export_glb(arm, hand_path)
        hand = trimesh.load_scene(hand_path)
    trimesh.scene.scene.append_scenes([cad, hand]).export(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--poses", type=Path, default=HERE / "typing_poses.json")
    parser.add_argument("--stock-shell", action="store_true", help="Use the original Pollen fingertip")
    parser.add_argument("--arm-preview", type=Path, help="Arm-only GLB from the CAD generator")
    parser.add_argument("--preview", type=Path, default=HERE / "combined_arm_and_hand.glb")
    args = parser.parse_args()
    layout = json.loads((hm.TYPING_SHELL / "sim-layout.json").read_text())
    arm = RotaryTypingArm(layout, 0.001, TORQUE, True, GEOMETRIES["compact"], stock_shell=args.stock_shell)
    export_poses(arm, args.poses)
    if args.arm_preview:
        combine_preview(arm, args.arm_preview, args.preview)


if __name__ == "__main__":
    main()
