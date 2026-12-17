#!/usr/bin/env python3

import csv
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))


def write_metrics(path, triples):
    """triples: (rms_g, conf)."""
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=["rms_g", "freq_confidence"])
        w.writeheader()
        for rms, conf in triples:
            w.writerow({"rms_g": rms, "freq_confidence": conf})


class ValidateTest(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.off = os.path.join(self.d, "off.csv")
        self.run = os.path.join(self.d, "run.csv")
        write_metrics(self.off, [(0.003, 0.06)] * 10)
        write_metrics(self.run, [(0.016, 0.15)] * 10)

    def run_tool(self, *extra):
        cmd = [sys.executable, os.path.join(HERE, "fan_validate.py"),
               "--off", self.off, "--running", self.run,
               "--on-g", "0.005887", "--off-g", "0.004738"] + list(extra)
        return subprocess.run(cmd, capture_output=True, text=True)

    def test_clean_passes(self):
        proc = self.run_tool()
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("PASS", proc.stdout)

    def test_knock_fails(self):
        write_metrics(self.off, [(0.003, 0.06)] * 5 + [(0.4, 0.20)] * 4 +
                      [(0.003, 0.06)] * 5)
        proc = self.run_tool()
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("fail", proc.stdout)

    def test_stream_short_run(self):
        stream = os.path.join(self.d, "stream.csv")
        write_metrics(stream, [(0.003, 0.06)] * 5 + [(0.016, 0.15)] * 5 +
                      [(0.003, 0.06)] * 5)
        proc = self.run_tool("--stream", stream, "--truth", "off,5;low,5;off,5")
        self.assertIn("stream.csv", proc.stdout)

    def test_stream_false_extras_fail(self):
        # Extra transitions beyond truth (knock blip after the run) fail.
        stream = os.path.join(self.d, "stream2.csv")
        write_metrics(stream, [(0.003, 0.06)] * 5 + [(0.016, 0.15)] * 5 +
                      [(0.003, 0.06)] * 3 + [(0.016, 0.15)] * 3 +
                      [(0.003, 0.06)] * 5)
        proc = self.run_tool("--stream", stream, "--truth", "off,5;low,5;off,11")
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("fail", proc.stdout)

    def test_stream_merged_restart_fails(self):
        # One-window OFF gap merges two runs: second START missed -> fail.
        stream = os.path.join(self.d, "restart.csv")
        write_metrics(stream, [(0.003, 0.06)] * 8 + [(0.016, 0.15)] * 5 +
                      [(0.003, 0.06)] * 1 + [(0.016, 0.15)] * 9 +
                      [(0.003, 0.06)] * 7)
        proc = self.run_tool("--stream", stream, "--truth",
                             "off,8;low,5;off,1;low,9;off,7")
        self.assertNotEqual(proc.returncode, 0)

    def test_profile_mismatch_refuses(self):
        prof = os.path.join(self.d, "prof.json")
        import json as _json
        with open(prof, "w") as fh:
            _json.dump({"settings": {"a": {"run_on_g": 0.999,
                                           "run_off_g": 0.998}}}, fh)
        proc = self.run_tool("--profile", prof)
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("mismatch", proc.stdout + proc.stderr)

    def test_b_persistence_replayed_from_raw(self):
        import csv as _csv
        raw = os.path.join(self.d, "raw.csv")
        with open(raw, "w", newline="") as fh:
            w = _csv.DictWriter(fh, fieldnames=["run_id", "state", "t_us",
                                                "ax_raw", "ay_raw", "az_raw"])
            w.writeheader()
            t = 0
            for i in range(800):
                loud = i >= 400
                w.writerow({"run_id": "r1", "state": "low", "t_us": t,
                            "ax_raw": 8192 + (600 if loud else 20),
                            "ay_raw": 0, "az_raw": 8192})
                t += 2500
        proc = self.run_tool("--raw", raw, "--off-nmetrics", self.off,
                             "--b-persist", "10", "50")
        self.assertIn("replay=raw-streaming", proc.stdout)
        # 10 ms and 50 ms persistence must not print identical rows.
        import re as _re
        rows = _re.findall(r"B persist=(\d+)ms replay=(\S+) cross=(\d+)/(\d+) rate=(\S+)",
                           proc.stdout)
        by_persist = {r[0]: r[2:] for r in rows}
        self.assertNotEqual(by_persist["10"], by_persist["50"])


if __name__ == "__main__":
    unittest.main()
