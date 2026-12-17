#!/usr/bin/env python3

import unittest

from fan_latency import score_latency


def press(state, at):
    return {"state": state, "press_monotonic": at}


def event(state, at, reason="state_change"):
    return {"to_state": state, "arrival_monotonic": at, "reason": reason,
            "from_state": "off"}


class LatencyTest(unittest.TestCase):
    def test_matched_delay(self):
        result = score_latency([press("low", 100.0)], [event("low", 101.5)], 15)
        self.assertEqual(result["matched"], 1)
        self.assertEqual(result["median_delay_seconds"], 1.5)

    def test_missed_transition(self):
        result = score_latency([press("low", 100.0)], [event("low", 200.0)], 15)
        self.assertEqual(result["missed"], 1)
        self.assertIsNone(result["median_delay_seconds"])

    def test_false_transition(self):
        result = score_latency([press("low", 100.0)],
                               [event("low", 101.0), event("high", 102.0)], 15)
        self.assertEqual(result["false_transitions"], 1)


if __name__ == "__main__":
    unittest.main()
