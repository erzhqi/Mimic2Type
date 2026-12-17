"""Repeat the ten-digit trial under independent mounting offsets, without retuning."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np
from probe_rotary_arm import WRIST
from validate_columns import Trial


def measure(axis, mm):
    trial = Trial(0.001)
    a = trial.arm
    # Isolate wrist datum error by translating the hand only. Keep bracket
    # inertia fixed. The other offsets move the whole arm relative to the pad.
    original = a.data.body(WRIST).xpos.copy()
    if axis == "datum":
        direction = a.data.body("roll").xmat.reshape(3, 3)[:, 1].copy()
        a.model.body(WRIST).pos[1] += mm / 1000
    else:
        direction = np.eye(3)["xyz".index(axis)]
        a.model.body("base").pos["xyz".index(axis)] += mm / 1000
    mujoco.mj_setConst(a.model, mujoco.MjData(a.model))
    mujoco.mj_forward(a.model, a.data)
    np.testing.assert_allclose(a.data.body(WRIST).xpos, original + direction * mm / 1000, atol=1e-8)
    report = trial.run("0123456789")
    return {
        "axis": axis,
        "offset_mm": mm,
        "passed": report["passed"],
        "startup": report["startup"]["passed"],
        "clean_taps": report["successful_taps"],
        "failed_keys": [t["key"] for t in report["trials"] if not t["passed"]],
        "travel_mm": [t["travel_mm"] for t in report["trials"]],
        "unexpected_contacts": sorted({tuple(e) for t in report["trials"] for e in t["errors"]}),
        "arm_saturated_steps": report["arm_saturated_steps"],
        "finger_saturated_steps": report["finger_saturated_steps"],
    }


if __name__ == "__main__":
    cases = [
        (axis, mm)
        for axis in ("datum", "z", "x", "y")
        for mm in ([-3.8, 3.8] if axis == "datum" else [-1, 1])
    ]
    with ProcessPoolExecutor(max_workers=2) as pool:
        results = list(pool.map(measure, *zip(*cases)))
    Path(sys.argv[1]).write_text(json.dumps(results, indent=2) + "\n")
