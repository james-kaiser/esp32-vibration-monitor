#!/usr/bin/env python3
"""Replay the firmware-v2 one-second classifier over preserved raw captures."""

import argparse
import csv
import json
import os
from collections import Counter, defaultdict

import numpy as np


def classify(segment, settings):
    xyz = segment.astype(float) / 8192.0
    xyz -= xyz.mean(axis=0)
    rms_g = float(np.sqrt(np.mean(np.sum(xyz * xyz, axis=1))))
    if rms_g < settings["run_on_g"]:
        return "off", rms_g, 0.0
    spectrum = np.fft.rfft(xyz, axis=0)
    power = np.sum(np.abs(spectrum) ** 2, axis=1)
    dominant_hz = float(30 + np.argmax(power[30:91]))
    state = "low" if dominant_hz < settings["low_high_hz"] else "high"
    return state, rms_g, dominant_hz


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw", required=True)
    parser.add_argument("--calibration", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    if os.path.exists(args.output):
        raise SystemExit("refusing to overwrite: " + args.output)
    with open(args.calibration, encoding="utf-8") as fh:
        settings = json.load(fh)["settings"]

    runs = defaultdict(list)
    labels = {}
    with open(args.raw, newline="", encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            run_id = row["run_id"]
            labels[run_id] = row["state"]
            runs[run_id].append((int(row["ax_raw"]), int(row["ay_raw"]), int(row["az_raw"])))

    confusion = Counter()
    detail = []
    for run_id, values in runs.items():
        samples = np.asarray(values, dtype=np.int16)
        if len(samples) % 400:
            raise SystemExit("run does not contain whole one-second windows: " + run_id)
        for offset in range(0, len(samples), 400):
            prediction, rms_g, dominant_hz = classify(samples[offset:offset + 400], settings)
            expected = labels[run_id]
            confusion[(expected, prediction)] += 1
            detail.append({"run_id": run_id, "second": offset // 400 + 1,
                           "expected": expected, "predicted": prediction,
                           "rms_g": rms_g, "dominant_hz": dominant_hz})

    correct = sum(count for (expected, predicted), count in confusion.items()
                  if expected == predicted)
    result = {
        "raw": args.raw,
        "calibration": args.calibration,
        "runs": len(runs),
        "one_second_windows": len(detail),
        "correct": correct,
        "accuracy": correct / len(detail),
        "confusion": {"%s->%s" % key: value for key, value in sorted(confusion.items())},
    }
    with open(args.output, "x", encoding="utf-8") as fh:
        json.dump({"summary": result, "windows": detail}, fh, indent=2)
        fh.write("\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
