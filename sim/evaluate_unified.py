"""Evaluate the saved actor and matched zero-residual controller in MuJoCo."""

import argparse
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from randomized_columns import reference, worlds
from train_unified import OUT, forward
from unified_columns import ACTIONS, episode
from validate_columns import pair_sequence


def evaluate(job):
    net, w, seq, dt, noise = job
    trial = episode(dt)

    def action(x):
        return np.tanh(forward(net, x)[0]) if net else np.zeros(ACTIONS)

    result = trial.play(w, seq, action, noise)
    taps = result.pop("trials")
    result.update(
        world=w,
        pose=trial.pose.tolist(),
        followups=len(trial.followups),
        travel_mm=[min(a["travel_mm"] for a in taps), max(a["travel_mm"] for a in taps)],
        failures=[dict(index=i, **a) for i, a in enumerate(taps) if not a["passed"]],
    )
    return result


def summarize(runs):
    n = sum(len(r["sequence"]) for r in runs)
    ok = sum(r["successful_taps"] for r in runs)
    peak = max(max(r["arm_peak_nm"].values()) for r in runs)
    sat = sum(r["finger_saturated_steps"] + r["arm_saturated_steps"] for r in runs)
    bad = sum(bool(a["errors"]) for r in runs for a in [r["startup"], *r["failures"]])
    seconds = sum(r["typing_s"] for r in runs) / n
    safe = all(
        r["startup"]["passed"]
        and not any(r["warnings"])
        and not r["obstacles"]
        and r["finger_limit_margin_rad"] >= 0
        for r in runs
    )
    return {
        "taps": n,
        "clean": ok,
        "clean_runs": sum(r["passed"] for r in runs),
        "runs": len(runs),
        "peak_nm": peak,
        "saturation_steps": sat,
        "unexpected_contact_trials": bad,
        "seconds_per_key": seconds,
        "followups": sum(r["followups"] for r in runs),
        "safe_start_and_limits": safe,
        "passed": bool(
            safe
            and peak < 0.45
            and not sat
            and not bad
            and seconds < 2
            and ok / n >= (0.995 if n >= 1000 else 1)
        ),
    }


def cases(group):
    if group == "pairs":
        yield reference(0), pair_sequence(), 0.001, 0
        yield reference(1), pair_sequence(), 0.001, 0
        return
    rng = np.random.default_rng(89251)
    for i, w in enumerate(worlds(71102, 50)):
        seq = "".join(map(str, rng.permutation(np.arange(20) % 10)))
        if group == "holdout" or i < 5:
            yield w, seq, 0.001 if group == "holdout" else 0.0005, 0.12


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=5)
    parser.add_argument("--zero", action="store_true")
    parser.add_argument("--sequence", help="Run one nominal string of digits without writing benchmark files")
    parser.add_argument(
        "--groups", nargs="+", choices=["holdout", "pairs", "fine"], default=["holdout", "pairs", "fine"]
    )
    args = parser.parse_args()
    net = None
    digest = None
    if not args.zero:
        data = (OUT / "policy.json").read_bytes()
        digest = hashlib.sha256(data).hexdigest()
        net = list(map(np.array, json.loads(data)["actor"]))
    if args.sequence is not None:
        if not args.sequence or set(args.sequence) - set("0123456789"):
            parser.error("Expected one or more digits")
        run = evaluate((net, reference(0), args.sequence, 0.001, 0))
        print(json.dumps(run, indent=2))
        raise SystemExit(0 if run["passed"] else 1)
    passed = True
    OUT.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(args.workers) as pool:
        # Start long pair tours first so the other workers can score shorter sequences.
        pending = {
            group: [pool.submit(evaluate, (net, *case)) for case in cases(group)]
            for group in ("pairs", "fine", "holdout")
            if group in args.groups
        }
        for group in args.groups:
            runs = []
            for future in pending[group]:
                runs.append(future.result())
                if len(runs) % 10 == 0:
                    print(group, len(runs), summarize(runs), flush=True)
            summary = summarize(runs)
            print(group, summary, flush=True)
            passed &= summary["passed"]
            path = OUT / (("zero_" if args.zero else "ppo_") + group + ".json")
            path.write_text(
                json.dumps({"sha256": digest, "summary": summary, "runs": runs}, allow_nan=False, indent=2)
                + "\n"
            )
    raise SystemExit(0 if passed else 1)


if __name__ == "__main__":
    main()
