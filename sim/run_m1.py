"""Run Pollen's right-hand simulation using Mimic2Type's local environment.

Each run records fingertips and IK solves under captures/m1/<timestamp>/.
Check a recording with sim/replay_m1.py.
"""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shlex
import sys

ROOT = Path(__file__).resolve().parents[1]
POLLEN_REVISION = "eb78a9dfa67b1cbba288a021eb21d2b939508b18"
DEFAULT_WORKTREE = Path(os.environ.get("MIMIC2TYPE_POLLEN", ROOT.parent / "AmazingHand-enhanced-demo"))


def check_worktree(worktree):
    # Imported here so --help works before the environment is installed.
    sys.path.insert(0, str(ROOT / "sim"))
    import m1_ik
    assert m1_ik.POLLEN_REVISION == POLLEN_REVISION
    return m1_ik.check_worktree(worktree)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pollen", type=Path, default=DEFAULT_WORKTREE)
    parser.add_argument("--output", type=Path,
                        help="Recording directory (default: captures/m1/<UTC timestamp>)")
    args = parser.parse_args()
    worktree = args.pollen.expanduser().resolve()
    error = check_worktree(worktree)
    if error:
        parser.error(error)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    output = (args.output or ROOT / "captures" / "m1" / stamp).expanduser().resolve()
    if output.exists() and any(output.iterdir()):
        parser.error(f"{output} already contains files")

    bin_dir = Path(sys.executable).parent
    dora = bin_dir / "dora"
    simulation_python = bin_dir / "mjpython" if sys.platform == "darwin" else Path(sys.executable)
    for executable in (dora, simulation_python):
        if not executable.is_file():
            parser.error(f"{executable} missing. Install sim/requirements-m1.txt in .venv.")

    demo = worktree / "AmazingHand_Enhanced" / "Demo"
    tracker = demo / "HandTracking" / "HandTracking" / "main.py"
    right_tracker = ROOT / "sim" / "track_right_hand.py"
    simulator = ROOT / "sim" / "simulate_right_hand.py"
    graph = {
        "nodes": [
            {
                "id": "hand_tracker",
                "path": "shell",
                "args": shlex.join([
                    "exec", sys.executable, "-B", "-u", str(right_tracker), str(tracker),
                    "--output", str(output),
                ]),
                "inputs": {"tick": "dora/timer/millis/50"},
                "outputs": ["r_hand_pos"],
            },
            {
                "id": "r_hand_simulation",
                "path": "shell",
                "args": shlex.join([
                    "exec", str(simulation_python), "-u", str(simulator),
                    "--pollen", str(worktree), "--output", str(output),
                ]),
                "inputs": {
                    "r_hand_pos": "hand_tracker/r_hand_pos",
                    "tick": "dora/timer/millis/2",
                    "tick_ctrl": "dora/timer/millis/10",
                },
                "outputs": ["mj_r_joints_pos", "end"],
            },
        ],
    }

    run_dir = ROOT / ".m1"
    run_dir.mkdir(exist_ok=True)
    dataflow = run_dir / "dataflow.yml"
    dataflow.write_text(json.dumps(graph, indent=2) + "\n")
    output.mkdir(parents=True, exist_ok=True)
    print(f"Recording to {output}")
    os.chdir(run_dir)
    os.execv(dora, [str(dora), "run", dataflow.name])


if __name__ == "__main__":
    main()
