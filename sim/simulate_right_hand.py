"""Run Pollen's right-hand IK simulation and record every IK solve.

The loop matches `Client.run` in the pinned `mj_mink_right.py`. It also writes
`simulation.jsonl`: received fingertips, the mocap targets used by each solve,
each solve's eight motor angles, and each emitted `mj_r_joints_pos`. The
solve-level records let `replay_m1.py` repeat the run offline in the same order.
"""

import argparse
import json
from pathlib import Path
import time

from loop_rate_limiters import RateLimiter
import pyarrow as pa

import m1_ik


FLUSH_INTERVAL_NS = 1_000_000_000


class Recorder:
    def __init__(self, path):
        self.file = open(path, "w", encoding="utf-8")
        self.last_mocap = None
        self.last_flush = time.monotonic_ns()
        self.solve = 0
        self.target = -1
        self.tips = -1

    def write(self, record):
        self.file.write(json.dumps(record, separators=(",", ":")) + "\n")

    def header(self, worktree, dt):
        self.write({
            "src": "header", "schema": m1_ik.SCHEMA, "t_ns": time.monotonic_ns(),
            "t_wall_ns": time.time_ns(),
            "mimic2type_commit": m1_ik.git_revision(m1_ik.ROOT),
            "mimic2type_dirty": m1_ik.git_dirty(m1_ik.ROOT),
            "pollen_revision": m1_ik.git_revision(worktree),
            "model": "AH_Right/mjcf/scene.xml", "keyframe": m1_ik.KEYFRAME,
            "ik": {
                "solver": "quadprog", "frequency_hz": m1_ik.IK_FREQUENCY, "dt": dt,
                "damping": m1_ik.IK_DAMPING,
            },
            "mocap_bodies": m1_ik.MOCAP_BODIES, "joint_names": m1_ik.MOTOR_JOINTS,
            "joint_units": "rad", "environment": m1_ik.environment(),
        })

    def received_tips(self, value, metadata):
        """Log processed, calibrated fingertips as received from the tracker."""
        self.tips += 1
        hand = value[0].as_py()
        self.write({
            "src": "tips", "t_ns": time.monotonic_ns(), "seq": self.tips,
            "frame": metadata.get("frame"), "t_capture_ns": metadata.get("t_capture_ns"),
            "tips": {name: hand[name] for name in sorted(hand)},
        })

    def before_solve(self, data):
        """Log the mocap targets if they changed since the previous solve."""
        state = m1_ik.mocap_state(data)
        if state != self.last_mocap:
            self.target += 1
            self.last_mocap = state
            self.write({
                "src": "target", "t_ns": time.monotonic_ns(), "seq": self.target,
                "tips_seq": self.tips, "mocap_pos": state[0], "mocap_quat": state[1],
            })

    def solved(self, joints):
        self.write({
            "src": "ik", "t_ns": time.monotonic_ns(), "solve": self.solve,
            "target_seq": self.target, "joints": joints,
        })
        self.solve += 1

    def emitted(self, joints):
        now = time.monotonic_ns()
        self.write({"src": "out", "t_ns": now, "solve": self.solve - 1, "joints": joints})
        if now - self.last_flush > FLUSH_INTERVAL_NS:
            self.file.flush()
            self.last_flush = now

    def close(self, reason):
        self.write({"src": "end", "t_ns": time.monotonic_ns(), "reason": reason,
                    "solves": self.solve, "targets": self.target + 1, "tips": self.tips + 1})
        self.file.close()


def run(client, recorder, viewer, worktree):
    rate = RateLimiter(frequency=m1_ik.IK_FREQUENCY)
    dt = rate.dt
    m1_ik.reset(client)
    recorder.header(worktree, dt)
    motor_pos = None
    metadata = {}
    for event in client.node:
        if event["type"] == "ERROR":
            raise ValueError("An error occurred in the dataflow: " + event["error"])
        if event["type"] != "INPUT":
            continue
        event_id = event["id"]
        if event_id == "tick":
            if viewer is not None and not viewer.is_running():
                return "viewer_closed"
            step_start = time.time()
            recorder.before_solve(client.data)
            motor_pos = m1_ik.solve(client, dt)
            recorder.solved(motor_pos)
            metadata = dict(event["metadata"], **m1_ik.FINGER_INDICES)
            if viewer is not None:
                viewer.sync()
            remaining = client.model.opt.timestep - (time.time() - step_start)
            if remaining > 0:
                time.sleep(remaining)
        elif event_id == "tick_ctrl":
            if motor_pos is not None:
                client.node.send_output("mj_r_joints_pos", pa.array(motor_pos), metadata)
                recorder.emitted(motor_pos)
        elif event_id == "r_hand_pos":
            client.write_mocap_pos(event["value"])
            recorder.received_tips(event["value"], event["metadata"])
        elif event_id == "end":
            return "end"
    return "stopped"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pollen", type=Path, default=m1_ik.DEFAULT_WORKTREE)
    parser.add_argument("--output", type=Path, required=True, help="Recording directory")
    parser.add_argument("--no-viewer", action="store_true", help="Run without the MuJoCo viewer")
    args = parser.parse_args()
    worktree = args.pollen.expanduser().resolve()
    error = m1_ik.check_worktree(worktree)
    if error:
        parser.error(error)

    module = m1_ik.load_simulator(worktree)
    client = module.Client("pos")
    args.output.mkdir(parents=True, exist_ok=True)

    def record(viewer):
        recorder = Recorder(args.output / m1_ik.SIMULATION_LOG)
        reason = "error"
        try:
            reason = run(client, recorder, viewer, worktree)
        finally:
            recorder.close(reason)
            print(f"Recorded {recorder.solve} IK solves to {args.output / m1_ik.SIMULATION_LOG}")

    if args.no_viewer:
        record(None)
    else:
        import mujoco.viewer
        with mujoco.viewer.launch_passive(client.model, client.data) as viewer:
            record(viewer)
    client.node.send_output("end", pa.array([]))


if __name__ == "__main__":
    main()
