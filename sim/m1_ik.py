"""Shared IK setup for the M1 recorder and offline replay.

Both use Pollen's right-hand `Client` for the model and IK tasks, and the same
solve step as the upstream `tick` handler, so a replay repeats the live solves.
"""

from importlib.metadata import PackageNotFoundError, version
from importlib.util import module_from_spec, spec_from_file_location
import os
from pathlib import Path
import platform
import subprocess
import sys

import mink
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
POLLEN_REVISION = "eb78a9dfa67b1cbba288a021eb21d2b939508b18"
# MIMIC2TYPE_POLLEN overrides the default sibling worktree.
DEFAULT_WORKTREE = Path(os.environ.get("MIMIC2TYPE_POLLEN", ROOT.parent / "AmazingHand-enhanced-demo"))
SCHEMA = "mimic2type.m1.v1"
SIMULATION_LOG = "simulation.jsonl"
TRACKER_LOG = "tracker.jsonl"

# Upstream constants from mj_mink_right.py at POLLEN_REVISION.
KEYFRAME = "zero"
IK_FREQUENCY = 1000.0
IK_DAMPING = 1e-5
MOCAP_BODIES = [f"finger{i}_target" for i in range(1, 5)]
TIP_SITES = [f"tip{i}" for i in range(1, 5)]
MOTOR_JOINTS = [f"finger{f}_motor{m}" for f in range(1, 5) for m in (1, 2)]
FINGER_INDICES = {f"r_finger{f}": [2 * f - 2, 2 * f - 1] for f in range(1, 5)}


def _git_head(path):
    """Resolve HEAD in `path`. Returns (revision, error); exactly one is non-None.

    `error` distinguishes a missing or non-repo directory from git refusing to
    read an existing one (dubious ownership, a stale GIT_DIR, a half-created
    clone). The old code swallowed git's stderr and collapsed every failure to
    None, so `check_worktree` could only ever say "not found".
    """
    try:
        result = subprocess.run(
            ["git", "-C", str(path), "rev-parse", "HEAD"],
            capture_output=True, text=True,
        )
    except FileNotFoundError:
        return None, "git executable not found on PATH"
    if result.returncode == 0:
        return result.stdout.strip(), None
    stderr = result.stderr.strip()
    if not Path(path).exists():
        return None, f"directory does not exist: {path}"
    if not (Path(path) / ".git").exists():
        return None, f"directory is not a git repository (no .git): {path}"
    return None, stderr or f"git rev-parse HEAD failed in {path} (exit {result.returncode})"


def git_revision(path):
    """HEAD revision string of `path`, or None if it cannot be read."""
    revision, _error = _git_head(path)
    return revision


def git_dirty(path):
    try:
        status = subprocess.check_output(
            ["git", "-C", str(path), "status", "--porcelain", "--untracked-files=no"],
            text=True, stderr=subprocess.DEVNULL,
        )
    except (subprocess.CalledProcessError, FileNotFoundError):
        return None
    return bool(status.strip())


def check_worktree(worktree):
    """Return an error message if the Pollen worktree is missing or not pinned.

    The message names the real cause (missing directory, not a repo, or a git
    error such as dubious ownership) instead of a blanket "not found".
    """
    revision, error = _git_head(worktree)
    if revision is None:
        return f"Pollen worktree unavailable at {worktree}: {error}"
    if revision != POLLEN_REVISION:
        return f"Expected Pollen revision {POLLEN_REVISION}, found {revision}"
    return None


def demo_dir(worktree):
    return Path(worktree) / "AmazingHand_Enhanced" / "Demo"


def simulator_path(worktree):
    return demo_dir(worktree) / "AHSimulation" / "AHSimulation" / "mj_mink_right.py"


def load_simulator(worktree, offline=False):
    """Import Pollen's right-hand simulation module.

    With `offline`, the module's dora `Node` is replaced so `Client` can be built
    outside a dataflow.
    """
    path = simulator_path(worktree)
    spec = spec_from_file_location("pollen_mj_mink_right", path)
    module = module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    if offline:
        module.Node = lambda: None
    return module


def reset(client):
    """Repeat the upstream start of `Client.run`."""
    client.configuration.update_from_keyframe(KEYFRAME)
    client.posture_task.set_target_from_configuration(client.configuration)
    for body, site in zip(MOCAP_BODIES, TIP_SITES):
        mink.move_mocap_to_frame(client.model, client.data, body, site, "site")


def solve(client, dt):
    """Run one upstream IK step and return the eight motor angles in radians."""
    tasks = (client.task1, client.task2, client.task3, client.task4)
    for task, body in zip(tasks, MOCAP_BODIES):
        task.set_target(mink.SE3.from_mocap_name(client.model, client.data, body))
    velocity = mink.solve_ik(client.configuration, client.tasks, dt, client.solver, IK_DAMPING)
    client.configuration.integrate_inplace(velocity, dt)
    return [float(client.data.joint(name).qpos[0]) for name in MOTOR_JOINTS]


def mocap_state(data):
    return data.mocap_pos.tolist(), data.mocap_quat.tolist()


def set_mocap_state(data, pos, quat):
    data.mocap_pos[:] = np.asarray(pos, dtype=np.float64)
    data.mocap_quat[:] = np.asarray(quat, dtype=np.float64)


def environment():
    packages = {}
    for name in ("mujoco", "mink", "numpy", "quadprog", "qpsolvers"):
        try:
            packages[name] = version(name)
        except PackageNotFoundError:
            packages[name] = None
    return {"python": platform.python_version(), "platform": platform.platform(), **packages}
