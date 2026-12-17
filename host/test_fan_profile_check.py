#!/usr/bin/env python3

import csv
import json
import os
import tempfile
import unittest

from fan_profile_check import check_profile


def write_csv(path, field, values, mount="fan-m2"):
    col = "rms_g" if "rms" in field else field
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=["mount_id", col])
        w.writeheader()
        for v in values:
            w.writerow({"mount_id": mount, col: v})


def profile_doc(mount="fan-m2"):
    return {
        "schema": 2,
        "identity": {"device_id": "esp32-a", "asset_id": "ryobi-fan",
                     "mount_id": mount, "session_id": "s1"},
        "sensor": {"range_g": 4, "rate_hz": 400},
        "firmware": {"fingerprint": "fan-node v5 abc123"},
        "created_at": "2026-09-21T00:00:00Z",
        "evidence": [],
        "settings": {
            "a": {"run_on_g": 0.008, "run_off_g": 0.0065,
                  "change_windows": 2, "enter_windows": 2},
            "b": {"on_g": 0.030, "off_g": 0.015,
                  "persistence_ms": 50, "confirm": 1},
        },
    }


class Args:
    mount_id = "fan-m2"
    cfg = None
    min_gap_g = 0.005
    min_ratio = 2.0
    min_b_margin_ratio = 1.25
    max_handling_cross = 0.01


class ProfileCheckTest(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        # A: off max 0.004, running min 0.012 -> fit ok.
        # fit gives on = guard+0.3*gap, off = guard+0.15*gap; craft values
        # to match checker tolerance by computing from fit directly.
        import sys
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from fan_fit_config import fit_run_thresholds
        off = [0.002, 0.0025, 0.003] * 8
        run = [0.020, 0.03, 0.05] * 8
        fit = fit_run_thresholds(off, run, 0.005, 2.0)
        self.assertTrue(fit["ok"])
        self.doc = profile_doc()
        self.doc["settings"]["a"]["run_on_g"] = round(fit["run_on_g"], 6)
        self.doc["settings"]["a"]["run_off_g"] = round(fit["run_off_g"], 6)
        self.p = {
            "off_metrics": os.path.join(self.d, "off-m.csv"),
            "running_metrics": os.path.join(self.d, "run-m.csv"),
            "off_nmetrics": os.path.join(self.d, "off-n.csv"),
            "running_nmetrics": os.path.join(self.d, "run-n.csv"),
            "handling_nmetrics": os.path.join(self.d, "h-n.csv"),
        }
        write_csv(self.p["off_metrics"], "rms_g", off)
        write_csv(self.p["running_metrics"], "rms_g", run)
        write_csv(self.p["off_nmetrics"], "activity_peak_g", [0.005] * 20)
        write_csv(self.p["running_nmetrics"], "activity_peak_g", [0.06] * 20)
        write_csv(self.p["handling_nmetrics"], "activity_peak_g", [0.005] * 100)

    def args(self, **kw):
        a = Args()
        for k, v in {**self.p, **kw}.items():
            setattr(a, k, v)
        return a

    def test_pass(self):
        ok, results = check_profile(self.doc, self.args())
        self.assertTrue(ok, json.dumps(results, indent=2))

    def test_rejects_320mg(self):
        self.doc["settings"]["b"]["on_g"] = 0.320
        ok, results = check_profile(self.doc, self.args())
        self.assertFalse(ok)
        self.assertFalse([r for r in results if r["check"] == "no-320mg-default"][0]["pass"])

    def test_rejects_handling_cross(self):
        write_csv(self.p["handling_nmetrics"], "activity_peak_g", [0.06] * 50)
        ok, _ = check_profile(self.doc, self.args())
        self.assertFalse(ok)

    def test_rejects_mount_mismatch(self):
        a = self.args()
        a.mount_id = "fan-m9"
        ok, _ = check_profile(self.doc, a)
        self.assertFalse(ok)

    def test_rejects_cfg_mismatch(self):
        a = self.args()
        a.cfg = ("CFG run_on_g=0.99999 run_off_g=0.006 low_high_hz=52.5 "
                 "frequency_hysteresis_hz=2.0 frequency_confidence=0.0 "
                 "enter_windows=2 change_windows=2 "
                 "CFG2 detector=both ncd_on_g=0.030 ncd_off_g=0.015 "
                 "ncd_persistence_ms=50 ncd_confirm=1")
        ok, results = check_profile(self.doc, a)
        self.assertFalse(ok)
        row = [r for r in results if r["check"] == "firmware.apply_matches"][0]
        self.assertFalse(row["pass"])
        self.assertIn("run_on_g", row["detail"])

    def test_accepts_matching_cfg(self):
        import json as _json
        a = self.args()
        on = self.doc["settings"]["a"]["run_on_g"]
        off = self.doc["settings"]["a"]["run_off_g"]
        a.cfg = ("CFG run_on_g=%.6f run_off_g=%.6f low_high_hz=52.5 "
                 "frequency_hysteresis_hz=2.0 frequency_confidence=0.0 "
                 "enter_windows=2 change_windows=2 "
                 "CFG2 detector=both ncd_on_g=0.030 ncd_off_g=0.015 "
                 "ncd_persistence_ms=50 ncd_confirm=1" % (on, off))
        ok, results = check_profile(self.doc, a)
        row = [r for r in results if r["check"] == "firmware.apply_matches"][0]
        self.assertTrue(row["pass"], _json.dumps(results, indent=1))

    def test_rejects_b_release_overlap(self):
        # OFF peaks above the release threshold: B can never go quiet.
        write_csv(self.p["off_nmetrics"], "activity_peak_g", [0.020] * 20)
        ok, results = check_profile(self.doc, self.args())
        self.assertFalse(ok)
        row = [r for r in results if r["check"] == "b.release_reachable"][0]
        self.assertFalse(row["pass"])

    def test_rejects_b_thin_margin(self):
        # Running min barely above OFF max: distributions overlap the margin.
        write_csv(self.p["off_nmetrics"], "activity_peak_g", [0.028] * 20)
        write_csv(self.p["running_nmetrics"], "activity_peak_g", [0.031] * 20)
        ok, results = check_profile(self.doc, self.args())
        self.assertFalse(ok)
        row = [r for r in results if r["check"] == "b.margin"][0]
        self.assertFalse(row["pass"])

    def test_rejects_enter_above_3(self):
        self.doc["settings"]["a"]["enter_windows"] = 4
        ok, results = check_profile(self.doc, self.args())
        self.assertFalse(ok)
        row = [r for r in results if r["check"] == "a.enter_2_or_3"][0]
        self.assertFalse(row["pass"])


if __name__ == "__main__":
    unittest.main()
