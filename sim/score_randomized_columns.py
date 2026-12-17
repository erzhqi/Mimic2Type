"""Audit saved column trials and summarize accuracy, depth, and timing by controller."""

import json
from itertools import groupby, pairwise, product
from operator import itemgetter
from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / "results/column_randomized"


def score(items, suite):
    reports = [w["report"] for w in items]
    trials = []
    for r in reports:
        if suite == "pairs":
            assert r["distinct_pairs"] == 100 and len(r["sequence"]) == 101
            assert set(pairwise(r["sequence"])) == set(product("0123456789", repeat=2))
        assert r["successful_taps"] == sum(t["passed"] for t in r["trials"])
        for k, t in zip(r["sequence"], r["trials"], strict=True):
            assert k == t["key"]
            if t["passed"]:
                f = next(i for i, col in enumerate(("0147", "258", "369"), 1) if k in col)
                assert t["contacts"] == [[k, f"finger{f}_distal_collision"]]
                assert t["events"] == [[k, "down"], [k, "up"]]
                assert not t["errors"] and not t["saturated_steps"]
            trials.append(t)
    return {
        "clean": sum(t["passed"] for t in trials),
        "taps": len(trials),
        "complete": sum(r["passed"] for r in reports),
        "sequences": len(reports),
        "unexpected_contacts": sum(bool(t["errors"]) for t in trials),
        "misses": sum(not t["events"] for t in trials),
        "bottom_outs": sum(t["travel_mm"] >= 4 for t in trials),
        "followups": sum(len(r.get("followups", [])) for r in reports),
        "depth_mae_mm": round(sum(abs(t["travel_mm"] - 2.75) for t in trials) / len(trials), 4),
        "seconds_per_tap": round(sum(r["typing_s"] for r in reports) / len(trials), 4),
        "peak_arm_nm": max(max(r["arm_peak_nm"].values()) for r in reports),
        "saturated_steps": sum(r["finger_saturated_steps"] + r["arm_saturated_steps"] for r in reports),
    }


if __name__ == "__main__":
    result = {}
    for suite, files in (
        ("comparison", ["baseline", "benchmark", "switch", "retest"]),
        ("holdout", ["holdout", "tuned_holdout"]),
        ("pairs", ["neural_pairs", "neural-switch_pairs", "tuned-switch_pairs", "fixed-switch_pairs"]),
    ):
        items = [r for file in files for r in json.loads((OUT / (file + ".json")).read_text())]
        result[suite] = {}
        matching = None
        for name, group in groupby(sorted(items, key=itemgetter("mode")), key=itemgetter("mode")):
            runs = list(group)
            cases = [(r["world"], r["report"]["sequence"], r["report"]["time_step_s"]) for r in runs]
            if matching is not None and matching != cases:
                raise ValueError(f"Unmatched test conditions in {suite} for {name}")
            matching = cases
            result[suite][name] = score(runs, suite)
    print(json.dumps(result, indent=2))
