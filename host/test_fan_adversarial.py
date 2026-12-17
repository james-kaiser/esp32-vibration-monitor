#!/usr/bin/env python3

import unittest

from fan_adversarial import truth_events, match_latency


class TruthEventsTest(unittest.TestCase):
    def test_collapses_low_high_to_running(self):
        t = [0, 1, 2, 3, 4]
        labels = ["off", "off", "low", "high", "off"]
        events = truth_events(t, labels)
        self.assertEqual([e["to"] for e in events], ["running", "off"])
        self.assertEqual(events[0]["t_us"], 2.0)

    def test_leading_state_does_not_emit(self):
        self.assertEqual(truth_events([0, 1], ["off", "off"]), [])


class MatchLatencyTest(unittest.TestCase):
    def test_matches_start_and_stop(self):
        truth = [{"t_us": 1e6, "from": "off", "to": "running"},
                 {"t_us": 3e6, "from": "running", "to": "off"}]
        detected = [{"t_us": 0.1e6, "from": "unknown", "to": "off"},
                    {"t_us": 1.2e6, "from": "off", "to": "running"},
                    {"t_us": 3.1e6, "from": "running", "to": "off"}]
        latencies, missed, false = match_latency(truth, detected, timeout_s=2.0)
        self.assertAlmostEqual(latencies["running"][0], 0.2)
        self.assertAlmostEqual(latencies["off"][0], 0.1)
        self.assertEqual(missed["running"], [])
        self.assertEqual(missed["off"], [])
        # The acquisition event is ignored, so no false transitions remain.
        self.assertEqual(false, [])

    def test_missed_and_false(self):
        truth = [{"t_us": 1e6, "from": "off", "to": "running"}]
        # Event arrives 4 s late: outside the 0.5 s timeout, so the truth
        # transition is missed and the late event is counted as false.
        detected = [{"t_us": 5e6, "from": "off", "to": "running"}]
        latencies, missed, false = match_latency(truth, detected, timeout_s=0.5)
        self.assertEqual(len(missed["running"]), 1)
        self.assertEqual(len(false), 1)


if __name__ == "__main__":
    unittest.main()
