#!/usr/bin/env python3

import unittest

from fan_disturbance import score_disturbance


def running_event(at):
    return {"to_state": "low", "arrival_monotonic": at, "reason": "state_change"}


class DisturbanceTest(unittest.TestCase):
    def test_handling_creates_no_running_event(self):
        interval = {"label": "touch housing", "start_monotonic": 100.0,
                    "end_monotonic": 200.0}
        result = score_disturbance([interval], [])
        self.assertTrue(result["pass"])
        self.assertEqual(result["false_transitions"], 0)

    def test_false_running_event_fails(self):
        interval = {"label": "bump bench", "start_monotonic": 100.0,
                    "end_monotonic": 200.0}
        result = score_disturbance([interval], [running_event(150.0)])
        self.assertFalse(result["pass"])
        self.assertEqual(result["false_transitions"], 1)


if __name__ == "__main__":
    unittest.main()
