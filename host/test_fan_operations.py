#!/usr/bin/env python3

import datetime as dt
import unittest

from fan_operations import summarize


def event(sequence, when, old, new):
    return {
        "boot_id": "abc",
        "event_sequence": str(sequence),
        "received_at": "2026-01-01T00:%02d:%02dZ" % divmod(when, 60),
        "from_state": old,
        "to_state": new,
    }


class OperationsTest(unittest.TestCase):
    def test_speed_split_and_completed_cycle(self):
        events = [event(1, 0, "unknown", "off"),
                  event(2, 10, "off", "low"),
                  event(3, 30, "low", "high"),
                  event(4, 50, "high", "off")]
        result = summarize(events, 10, 100, 5)
        self.assertEqual(result["completed_cycles"], 1)
        self.assertEqual(result["total_completed_runtime_seconds"], 40)
        self.assertEqual(result["runs"][0]["seconds_by_state"],
                         {"low": 20.0, "high": 20.0})
        self.assertEqual(result["alerts"], [])

    def test_short_cycle_and_event_gap(self):
        events = [event(1, 0, "unknown", "off"),
                  event(2, 10, "off", "low"),
                  event(3, 15, "high", "off")]
        result = summarize(events, 10, 100, 5)
        self.assertEqual([item["type"] for item in result["alerts"]],
                         ["event_gap", "short_cycle"])

    def test_active_max_runtime(self):
        events = [event(1, 0, "unknown", "off"),
                  event(2, 10, "off", "high")]
        as_of = dt.datetime.fromisoformat("2026-01-01T00:01:00+00:00")
        result = summarize(events, 10, 30, 5, as_of=as_of)
        self.assertFalse(result["runs"][0]["complete"])
        self.assertEqual(result["runs"][0]["seconds"], 50)
        self.assertEqual(result["alerts"][0]["type"], "max_runtime_active")

    def test_boot_resumes_partial_run(self):
        boot = {"boot_id": "abc", "event_sequence": "1",
                "received_at": "2026-01-01T00:00:00Z", "from_state": "low",
                "to_state": "low", "reason": "boot", "health": "brownout"}
        events = [boot, event(2, 20, "low", "off")]
        result = summarize(events, 10, 100, 5)
        self.assertEqual(result["alerts"][0]["type"], "boot")
        self.assertTrue(result["alerts"][0]["partial_run"])
        self.assertTrue(result["runs"][0]["partial_start"])
        self.assertEqual(result["runs"][0]["seconds"], 20)

    def test_daily_runtime(self):
        events = [event(1, 0, "unknown", "off"),
                  event(2, 10, "off", "low"), event(3, 50, "low", "off"),
                  event(4, 70, "off", "low"), event(5, 90, "low", "off")]
        result = summarize(events, 10, 100, 5)
        self.assertEqual(result["daily_runtime_seconds"], {"2026-01-01": 60.0})

    def test_offline_drain_uses_device_uptime(self):
        stamp = "2026-01-01T00:05:00Z"
        def drained(sequence, uptime_ms, old, new):
            return {"boot_id": "abc", "event_sequence": str(sequence),
                    "received_at": stamp, "from_state": old, "to_state": new,
                    "reason": "state_change", "uptime_ms": str(uptime_ms)}
        events = [drained(7, 41384, "off", "low"),
                  drained(8, 53435, "low", "high"),
                  drained(9, 60467, "high", "off")]
        result = summarize(events, 5, 100, 5)
        self.assertEqual(result["runs"][0]["seconds"], 19.083)
        self.assertEqual(result["runs"][0]["seconds_by_state"],
                         {"low": 12.051, "high": 7.032})
        self.assertEqual(result["alerts"], [])

    def test_did_not_start(self):
        events = [event(1, 0, "unknown", "off")]
        result = summarize(events, 10, 100, 5, expect_running=True)
        self.assertEqual([item["type"] for item in result["alerts"]],
                         ["did_not_start"])


if __name__ == "__main__":
    unittest.main()
