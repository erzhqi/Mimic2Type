"""Run Pollen's right-hand simulation using Mimic2Type's local environment."""

import argparse
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
POLLEN_REVISION = "eb78a9dfa67b1cbba288a021eb21d2b939508b18"
DEFAULT_WORKTREE = ROOT.parent / "AmazingHand-enhanced-demo"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pollen", type=Path, default=DEFAULT_WORKTREE)
    args = parser.parse_args()
    worktree = args.pollen.expanduser().resolve()
    try:
        revision = subprocess.check_output(
            ["git", "-C", str(worktree), "rev-parse", "HEAD"],
            text=True,
            stderr=subprocess.DEVNULL,
        ).strip()
    except subprocess.CalledProcessError:
        parser.error(f"Pollen worktree not found at {worktree}")
    if revision != POLLEN_REVISION:
        parser.error(f"Expected Pollen revision {POLLEN_REVISION}, found {revision}")

    bin_dir = Path(sys.executable).parent
    dora = bin_dir / "dora"
    simulation_python = bin_dir / "mjpython" if sys.platform == "darwin" else Path(sys.executable)
    for executable in (dora, simulation_python):
        if not executable.is_file():
            parser.error(f"{executable} missing. Install sim/requirements-m1.txt in .venv.")

    demo = worktree / "AmazingHand_Enhanced" / "Demo"
    tracker = demo / "HandTracking" / "HandTracking" / "main.py"
    right_tracker = ROOT / "sim" / "track_right_hand.py"
    simulator = demo / "AHSimulation" / "AHSimulation" / "mj_mink_right.py"
    graph = {
        "nodes": [
            {
                "id": "hand_tracker",
                "path": "shell",
                "args": shlex.join([
                    "exec", sys.executable, "-B", "-u", str(right_tracker), str(tracker),
                ]),
                "inputs": {"tick": "dora/timer/millis/50"},
                "outputs": ["r_hand_pos"],
            },
            {
                "id": "r_hand_simulation",
                "path": "shell",
                "args": shlex.join(["exec", str(simulation_python), "-u", str(simulator)]),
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
    os.chdir(run_dir)
    os.execv(dora, [str(dora), "run", dataflow.name])


if __name__ == "__main__":
    main()
