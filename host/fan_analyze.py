#!/usr/bin/env python3
"""Derive versioned run-level vibration features without changing raw logs."""

import argparse
import csv
import json
import os
import re
from collections import defaultdict

import numpy as np


def block_id(run_id):
    match = re.match(r"(b\d+-[a-z]+)-w\d+$", run_id)
    return match.group(1) if match else run_id


def derive(rows):
    data = np.asarray(rows, dtype=float)
    times = data[:, 0] * 1e-6
    xyz = data[:, 1:4] / 8192.0
    xyz -= xyz.mean(axis=0)
    rms = float(np.sqrt(np.mean(np.sum(xyz * xyz, axis=1))))
    sample_hz = float(1.0 / np.median(np.diff(times)))
    freqs = np.fft.rfftfreq(len(times), 1.0 / sample_hz)
    power = np.sum(np.abs(np.fft.rfft(xyz, axis=0)) ** 2, axis=1)
    mask = (freqs >= 5.0) & (freqs <= min(190.0, sample_hz / 2.0))
    eligible = np.flatnonzero(mask)
    peak_index = int(eligible[np.argmax(power[mask])])
    band_power = float(power[mask].sum())
    return {
        "rms_g": rms,
        "sample_hz": sample_hz,
        "dominant_hz": float(freqs[peak_index]),
        "dominant_power_share": float(power[peak_index] / band_power),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--raw", required=True)
    parser.add_argument("--features", required=True)
    parser.add_argument("--summary", required=True)
    args = parser.parse_args()
    for path in (args.features, args.summary):
        if os.path.exists(path):
            raise SystemExit("refusing to overwrite: " + path)

    samples = defaultdict(list)
    metadata = {}
    with open(args.raw, newline="", encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            run_id = row["run_id"]
            metadata[run_id] = row
            samples[run_id].append((row["t_us"], row["ax_raw"], row["ay_raw"], row["az_raw"]))

    results = []
    for run_id, rows in samples.items():
        meta = metadata[run_id]
        results.append({
            "campaign": meta["campaign"],
            "fingerprint": meta["fingerprint"],
            "state": meta["state"],
            "run_id": run_id,
            "block_id": block_id(run_id),
            **derive(rows),
        })

    fields = list(results[0])
    with open(args.features, "x", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=fields)
        writer.writeheader()
        writer.writerows(results)

    summary = {}
    for state in sorted({row["state"] for row in results}):
        state_rows = [row for row in results if row["state"] == state]
        summary[state] = {
            "windows": len(state_rows),
            "blocks": len({row["block_id"] for row in state_rows}),
            "rms_g_min": min(row["rms_g"] for row in state_rows),
            "rms_g_max": max(row["rms_g"] for row in state_rows),
            "dominant_hz_min": min(row["dominant_hz"] for row in state_rows),
            "dominant_hz_max": max(row["dominant_hz"] for row in state_rows),
            "dominant_power_share_min": min(row["dominant_power_share"] for row in state_rows),
        }
    with open(args.summary, "x", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=2)
        fh.write("\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
