#!/usr/bin/env python3

import unittest

from fan_soak import analyze_soak


def metric(second, state, rms, hz=45.0):
    return {
        "received_at": "2026-01-01T00:00:%02dZ" % second,
        "stable": state,
        "rms_g": str(rms),
        "dominant_hz": str(hz),
    }


class SoakTest(unittest.TestCase):
    def test_clean_soak(self):
        metrics = [metric(second, "low", 0.06) for second in range(10)]
        events = [{"reason": "state_change", "to_state": "low"}]
        result = analyze_soak(metrics, events, 10, "low")
        self.assertEqual(result["missing_samples"], 0)
        self.assertEqual(result["false_transitions"], 0)
        self.assertTrue(result["clean"])

    def test_false_transition_and_missing(self):
        metrics = [metric(second, "low", 0.06) for second in range(5)]
        events = [{"reason": "state_change", "to_state": "high"},
                  {"reason": "boot", "to_state": "low"}]
        result = analyze_soak(metrics, events, 10, "low")
        self.assertEqual(result["missing_samples"], 5)
        self.assertEqual(result["false_transitions"], 1)
        self.assertEqual(result["resets"], 1)
        self.assertFalse(result["clean"])

    def test_runstate_split_ignores_speed_changes(self):
        metrics = [metric(second, "low", 0.06) for second in range(10)]
        events = [{"reason": "state_change", "from_state": "low", "to_state": "high"},
                  {"reason": "state_change", "from_state": "high", "to_state": "low"}]
        result = analyze_soak(metrics, events, 10, "low")
        self.assertEqual(result["speed_changes"], 2)
        self.assertEqual(result["runstate_false_transitions"], 0)
        self.assertTrue(result["clean"])

    def test_runstate_false_transition_fails(self):
        metrics = [metric(second, "low", 0.06) for second in range(10)]
        events = [{"reason": "state_change", "from_state": "low", "to_state": "off"}]
        result = analyze_soak(metrics, events, 10, "low")
        self.assertEqual(result["runstate_false_transitions"], 1)
        self.assertFalse(result["clean"])

    def test_start_stop_causes_count_as_run_boundaries(self):
        metrics = [metric(second, "low", 0.06) for second in range(10)]
        events = [{"reason": "start", "from_state": "off", "to_state": "low"},
                  {"reason": "stop", "from_state": "low", "to_state": "off"}]
        result = analyze_soak(metrics, events, 10, "low")
        # The stop leaves RUNNING while LOW was expected -> one runstate failure.
        self.assertEqual(result["runstate_false_transitions"], 1)

    def test_annotation_causes_are_ignored(self):
        metrics = [metric(second, "low", 0.06) for second in range(10)]
        events = [{"reason": "periodic", "from_state": "low", "to_state": "low"},
                  {"reason": "short_run", "from_state": "low", "to_state": "off"},
                  {"reason": "activity_threshold", "from_state": "off", "to_state": "low"}]
        result = analyze_soak(metrics, events, 10, "low")
        self.assertEqual(result["false_transitions"], 0)
        self.assertEqual(result["runstate_false_transitions"], 0)

    def test_sensor_error_counted_as_fault(self):
        metrics = [metric(second, "low", 0.06) for second in range(10)]
        events = [{"reason": "sensor_error", "from_state": "low", "to_state": "unknown"}]
        result = analyze_soak(metrics, events, 10, "low")
        self.assertEqual(result["sensor_faults"], 1)
        self.assertFalse(result["clean"])

    def test_frequency_confidence_and_host_alerts(self):
        metrics = [dict(metric(second, "low", 0.06), freq_confidence="0.70")
                   for second in range(10)]
        alerts = [{"type": "device_silent"}, {"type": "device_reset"}]
        result = analyze_soak(metrics, [], 10, "low", alerts)
        self.assertEqual(result["frequency_confidence"]["median"], 0.7)
        self.assertEqual(result["host_alerts"],
                         {"device_silent": 1, "device_reset": 1})
        self.assertFalse(result["clean"])

    def test_host_receipt_gap_not_counted_as_device_loss(self):
        metrics = [metric(0, "off", 0.003), metric(4, "off", 0.003),
                   metric(5, "off", 0.003)]
        result = analyze_soak(metrics, [], 6, "off")
        self.assertEqual(result["host_receipt_gaps"], 3)
        self.assertEqual(result["device_gap_missing_samples"], 0)
        self.assertTrue(result["clean"])

    def test_device_uptime_gap_counted(self):
        def with_uptime(second, uptime_ms):
            row = metric(second, "off", 0.003)
            row["boot_id"] = "abc"
            row["uptime_ms"] = str(uptime_ms)
            return row
        metrics = [with_uptime(0, 1000), with_uptime(4, 5000),
                   with_uptime(5, 6000)]
        result = analyze_soak(metrics, [], 6, "off")
        self.assertEqual(result["device_gap_missing_samples"], 3)
        self.assertFalse(result["clean"])


if __name__ == "__main__":
    unittest.main()
