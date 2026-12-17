#!/usr/bin/env python3

import unittest

from fan_commission import commission, mode_stats


class CommissionTest(unittest.TestCase):
    def test_accepts_clear_two_speed_machine(self):
        off = [0.003] * 12
        running = [0.06] * 12
        hz = [45.0] * 6 + [60.0] * 6
        result = commission(off, running, hz)
        self.assertEqual(result["decision"], "accepted")
        settings = result["settings"]
        self.assertLess(settings["run_off_g"], settings["run_on_g"])
        self.assertTrue(44 < settings["low_high_hz"] < 61)
        self.assertEqual(settings["change_windows"], 5)

    def test_rejects_overlap(self):
        result = commission([0.05] * 12, [0.04] * 12, [45.0] * 12)
        self.assertEqual(result["decision"], "rejected")
        self.assertIn("overlap", result["reason"])

    def test_rejects_too_few_windows(self):
        result = commission([0.003] * 3, [0.06] * 3, [45.0] * 3, min_windows=10)
        self.assertEqual(result["decision"], "rejected")

    def test_mode_stats(self):
        stats = mode_stats([0.01, 0.02, 0.03], [45.0, 45.0, 46.0], [0.6, 0.7])
        self.assertEqual(stats["windows"], 3)
        self.assertEqual(stats["rms_g_median"], 0.02)
        self.assertEqual(stats["rms_g_max"], 0.03)
        self.assertEqual(stats["dominant_hz_median"], 45.0)
        self.assertEqual(mode_stats([], [], [])["windows"], 0)

    def test_single_speed_uses_default_split(self):
        result = commission([0.003] * 12, [0.06] * 12, [45.0] * 12,
                            default_low_high_hz=52.0)
        self.assertEqual(result["settings"]["low_high_hz"], 52.0)
        self.assertEqual(result["observed"]["speed_split"], "single-speed-default")


if __name__ == "__main__":
    unittest.main()
