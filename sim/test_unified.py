"""Regression checks for the column controller and its scoring rules."""

import itertools
import unittest

import numpy as np
from evaluate_unified import cases, summarize
from randomized_columns import reference
from train_unified import forward, grad, network
from unified_columns import ACTIONS, episode


class ControllerTests(unittest.TestCase):
    def test_continuous_lookahead(self):
        trial = episode()
        result = trial.play(reference(0), "0773", lambda _: np.zeros(ACTIONS))
        self.assertTrue(result["passed"])
        self.assertEqual(len(trial.decisions), 4)
        for (x, _), current, following in zip(trial.decisions, [0, 7, 7, 3], [7, 7, 3, 10], strict=True):
            self.assertEqual(x.shape, (47,))
            self.assertEqual(np.argmax(x[:11]), current)
            self.assertEqual(np.argmax(x[11:22]), following)
        self.assertEqual([x[-1] for x, _ in trial.decisions], [0, 1, 1, 1])
        # Copying a template must not transfer servo state or event history.
        self.assertEqual(episode().steps, 0)
        self.assertEqual(len(episode().arm.events.events), 0)

    def test_network_gradient(self):
        rng = np.random.default_rng(91)
        x = rng.normal(size=(4, 47))
        net = network(rng, ACTIONS)
        g = rng.normal(size=(4, ACTIONS))
        _, h = forward(net, x)
        direction = [rng.normal(size=p.shape) for p in net]

        def loss(scale):
            params = [p + scale * d for p, d in zip(net, direction, strict=True)]
            return (forward(params, x)[0] * g).sum()

        analytic = sum((a * b).sum() for a, b in zip(grad(net, x, h, g), direction, strict=True))
        self.assertAlmostEqual(analytic, (loss(1e-6) - loss(-1e-6)) / 2e-6, places=6)

    def test_holdout(self):
        jobs = list(cases("holdout"))
        self.assertEqual(len(jobs), 50)
        self.assertEqual(len({w["noise_seed"] for w, *_ in jobs}), 50)
        for _, seq, _, _ in jobs:
            self.assertEqual("".join(sorted(seq)), "00112233445566778899")
        for _, seq, _, _ in cases("pairs"):
            self.assertEqual(len(set(itertools.pairwise(seq))), 100)

    def test_contact_veto(self):
        run = {
            "sequence": "0" * 1000,
            "passed": False,
            "successful_taps": 999,
            "typing_s": 1700,
            "arm_peak_nm": {"pitch": 0.41},
            "arm_saturated_steps": 0,
            "finger_saturated_steps": 0,
            "startup": {"passed": True, "errors": []},
            "warnings": [],
            "obstacles": [],
            "finger_limit_margin_rad": 0.02,
            "followups": 0,
            "failures": [{"errors": []}],
        }
        self.assertTrue(summarize([run])["passed"])
        run["failures"][0]["errors"].append(("3", "other"))
        self.assertFalse(summarize([run])["passed"])


if __name__ == "__main__":
    unittest.main()
