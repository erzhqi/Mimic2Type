"""Replay an M1 recording offline and compare the IK output with the live run.

Starting from the `zero` keyframe, the replay applies each recorded mocap
target and runs the IK solves in the recorded order with the recorded step
size. It then compares the eight motor angles of every solve in radians.
Exit status is 0 when the largest error is within the tolerance.
"""

import argparse
import json
from pathlib import Path
import sys

import numpy as np

import m1_ik


def read_records(path):
    with open(path, encoding="utf-8") as file:
        for number, line in enumerate(file, 1):
            if line.strip():
                try:
                    yield json.loads(line)
                except json.JSONDecodeError as error:
                    # A run stopped mid-write can leave a partial last line.
                    print(f"Stopping at line {number}: {error}", file=sys.stderr)
                    return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path,
                        help=f"Recording directory or its {m1_ik.SIMULATION_LOG}")
    parser.add_argument("--pollen", type=Path, default=m1_ik.DEFAULT_WORKTREE)
    parser.add_argument("--tolerance", type=float, default=1e-6,
                        help="Largest allowed joint error in radians (default: 1e-6)")
    parser.add_argument("--report", type=Path, help="Write the comparison as JSON")
    args = parser.parse_args()

    path = args.recording
    if path.is_dir():
        path = path / m1_ik.SIMULATION_LOG
    worktree = args.pollen.expanduser().resolve()
    error = m1_ik.check_worktree(worktree)
    if error:
        parser.error(error)

    records = read_records(path)
    header = next(records, None)
    if header is None or header.get("src") != "header" or header.get("schema") != m1_ik.SCHEMA:
        parser.error(f"{path} does not start with a {m1_ik.SCHEMA} header")
    if header["pollen_revision"] != m1_ik.POLLEN_REVISION:
        parser.error(f"Recorded with Pollen {header['pollen_revision']}, expected {m1_ik.POLLEN_REVISION}")
    if header["joint_names"] != m1_ik.MOTOR_JOINTS or header["mocap_bodies"] != m1_ik.MOCAP_BODIES:
        parser.error("Recorded joint or mocap names differ from this replay")
    dt = header["ik"]["dt"]

    client = m1_ik.load_simulator(worktree, offline=True).Client("pos")
    m1_ik.reset(client)

    errors = []
    target_seq = -1
    last_solve = None
    out_mismatches = 0
    outs = 0
    for record in records:
        src = record["src"]
        if src == "target":
            m1_ik.set_mocap_state(client.data, record["mocap_pos"], record["mocap_quat"])
            target_seq = record["seq"]
        elif src == "ik":
            if record["target_seq"] != target_seq or record["solve"] != len(errors):
                parser.error(f"Solve {record['solve']} is out of order in {path}")
            joints = m1_ik.solve(client, dt)
            last_solve = record["joints"]
            errors.append(np.abs(np.subtract(joints, record["joints"])))
        elif src == "out":
            outs += 1
            if record["joints"] != last_solve:
                out_mismatches += 1

    if not errors:
        parser.error(f"{path} contains no IK solves")
    errors = np.array(errors)
    largest = float(errors.max())
    worst = np.unravel_index(int(errors.argmax()), errors.shape)
    passed = largest <= args.tolerance and out_mismatches == 0
    report = {
        "recording": str(path), "solves": len(errors), "outputs": outs,
        "outputs_not_matching_last_solve": out_mismatches,
        "max_abs_error_rad": largest,
        "max_abs_error_rad_by_joint": dict(zip(m1_ik.MOTOR_JOINTS, errors.max(axis=0).tolist())),
        "worst_solve": int(worst[0]), "worst_joint": m1_ik.MOTOR_JOINTS[worst[1]],
        "tolerance_rad": args.tolerance, "passed": passed,
        "recorded_environment": header.get("environment"), "replay_environment": m1_ik.environment(),
    }
    if args.report:
        args.report.write_text(json.dumps(report, indent=2) + "\n")
    print(f"{len(errors)} solves, max error {largest:.3g} rad at solve {report['worst_solve']} "
          f"({report['worst_joint']}), tolerance {args.tolerance:g} rad")
    if out_mismatches:
        print(f"{out_mismatches} of {outs} emitted outputs differ from the preceding solve")
    print("PASS" if passed else "FAIL")
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
