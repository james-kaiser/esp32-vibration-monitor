#!/usr/bin/env python3

import unittest

import numpy as np

from fan_detector_sweep import simulate_a, simulate_b, score_run


def stream(levels, fs=400.0):
    """levels: list of (duration_s, magnitude_g) -> (mag, t_us)."""
    mag, t = [], []
    now = 0.0
    for duration_s, level in levels:
        n = int(round(duration_s * fs))
        mag.extend([level] * n)
        t.extend(now + np.arange(n) / fs)
        now += duration_s
    return np.asarray(mag, dtype=float), np.asarray(t, dtype=float) * 1e6


class SimulateBTest(unittest.TestCase):
    def test_confirm_one_detects_a_step(self):
        mag, t = stream([(0.5, 0.002), (1.0, 0.10)])
        state, events, _, _ = simulate_b(mag, t, 0.05, 0.05, 0.10, 1)
        self.assertEqual(state, "running")
        self.assertTrue(any(e["to"] == "running" for e in events))

    def test_confirm_two_requires_two_windows(self):
        mag, t = stream([(0.5, 0.002), (0.25, 0.10), (1.0, 0.002)])
        # A single 0.25 s high burst with a 0.10 s window gives 2 high windows,
        # so confirm=2 should still catch it; confirm=3 should not.
        two, e2, _, _ = simulate_b(mag, t, 0.05, 0.05, 0.10, 2)
        three, e3, _, _ = simulate_b(mag, t, 0.05, 0.05, 0.10, 3)
        self.assertTrue(any(e["to"] == "running" for e in e2))
        self.assertFalse(any(e["to"] == "running" for e in e3))

    def test_no_false_start_below_threshold(self):
        mag, t = stream([(2.0, 0.002)])
        state, events, _, _ = simulate_b(mag, t, 0.05, 0.05, 0.10, 1)
        self.assertEqual(state, "off")
        self.assertFalse(any(e["to"] == "running" for e in events))

    def test_hysteresis_holds_through_a_mid_band(self):
        mag, t = stream([(0.5, 0.002), (1.0, 0.10), (1.0, 0.03), (1.0, 0.002)])
        state, events, _, _ = simulate_b(mag, t, 0.05, 0.02, 0.10, 1)
        running_events = [e for e in events if e["to"] == "running"]
        off_events = [e for e in events if e["to"] == "off" and e["from"] == "running"]
        self.assertEqual(len(running_events), 1)
        self.assertEqual(len(off_events), 1)

    def test_short_transient_is_rejected(self):
        mag, t = stream([(0.5, 0.002), (0.05, 0.5), (1.0, 0.002)])
        state, events, _, _ = simulate_b(mag, t, 0.05, 0.05, 0.10, 1)
        self.assertFalse(any(e["to"] == "running" for e in events))


class SimulateATest(unittest.TestCase):
    def test_confirm_two_commits_after_two_windows(self):
        mag, t = stream([(0.5, 0.002), (1.0, 0.10)])
        state, events, _, _ = simulate_a(mag, t, 0.05, 0.05, 0.25, 2)
        self.assertEqual(state, "running")
        first = next(e for e in events if e["to"] == "running")
        # Two 0.25 s windows must elapse before the commit; allow one window slack.
        self.assertLessEqual((first["t_us"] - t[0]) / 1e6, 1.0)
        self.assertGreaterEqual((first["t_us"] - t[0]) / 1e6, 0.25)


class ScoreTest(unittest.TestCase):
    def test_off_run_false_start(self):
        mag, t = stream([(1.0, 0.10)])
        state, events, decisions, step = simulate_b(mag, t, 0.05, 0.05, 0.10, 1)
        scored = score_run(events, decisions, step, "off", t, 1)
        self.assertTrue(scored["false_start"])
        self.assertFalse(scored["missed_start"])

    def test_running_run_missed_start(self):
        mag, t = stream([(1.0, 0.002)])
        state, events, decisions, step = simulate_b(mag, t, 0.05, 0.05, 0.10, 1)
        scored = score_run(events, decisions, step, "low", t, 1)
        self.assertEqual(scored["truth"], "running")
        self.assertTrue(scored["missed_start"])
        self.assertIsNone(scored["start_latency_s"])


if __name__ == "__main__":
    unittest.main()
