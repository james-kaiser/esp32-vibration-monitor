#!/usr/bin/env python3
"""Fit and optionally apply detector settings from labelled monitor logs."""

import argparse
import csv
import json
import os
import statistics

from fan_monitor import Monitor


def read_metric(path, field):
    with open(path, newline="", encoding="utf-8") as fh:
        values = [float(row[field]) for row in csv.DictReader(fh)]
    if not values:
        raise SystemExit("no rows in " + path)
    return values


def fit_run_thresholds(off_rms, running_rms, min_gap_g=0.005, min_ratio=2.0):
    """Fit OFF/RUNNING hysteresis, refusing overlap or thin separation.

    Shared by fan_fit_config and fan_commission so both reject the same way.
    """
    if not off_rms or not running_rms:
        return {"ok": False, "reason": "no windows for OFF or RUNNING"}
    off_median = statistics.median(off_rms)
    off_mad = statistics.median(abs(value - off_median) for value in off_rms)
    off_guard = max(max(off_rms), off_median + 6.0 * off_mad)
    running_floor = min(running_rms)
    if off_guard >= running_floor:
        return {"ok": False, "reason": "OFF and RUNNING RMS overlap",
                "off_guard_g": off_guard, "running_floor_g": running_floor}
    gap = running_floor - off_guard
    ratio = running_floor / max(off_guard, 1e-9)
    if gap < min_gap_g:
        return {"ok": False,
                "reason": "RMS gap %.6fg is below %.6fg" % (gap, min_gap_g)}
    if ratio < min_ratio:
        return {"ok": False,
                "reason": "RUNNING/OFF ratio %.3f is below %.3f" % (ratio, min_ratio)}
    return {"ok": True, "off_guard_g": off_guard, "running_floor_g": running_floor,
            "rms_gap_g": gap, "running_off_ratio": ratio,
            "run_on_g": off_guard + 0.30 * gap, "run_off_g": off_guard + 0.15 * gap}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--off", required=True)
    parser.add_argument("--low", required=True)
    parser.add_argument("--high", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--port")
    parser.add_argument("--min-windows", type=int, default=10)
    parser.add_argument("--min-rms-gap-g", type=float, default=0.005)
    parser.add_argument("--min-running-off-ratio", type=float, default=2.0)
    parser.add_argument("--change-windows", type=int, default=5,
                        help="product-profile debounce written into the settings")
    args = parser.parse_args()
    if os.path.exists(args.output):
        raise SystemExit("refusing to overwrite: " + args.output)

    off_rms = read_metric(args.off, "rms_g")
    low_rms = read_metric(args.low, "rms_g")
    high_rms = read_metric(args.high, "rms_g")
    low_hz = read_metric(args.low, "dominant_hz")
    high_hz = read_metric(args.high, "dominant_hz")

    counts = {"off": len(off_rms), "low": len(low_rms), "high": len(high_rms)}
    short = [name for name, count in counts.items() if count < args.min_windows]
    if short:
        raise SystemExit("commissioning rejected: fewer than %d windows for %s" %
                         (args.min_windows, ", ".join(short)))

    fit = fit_run_thresholds(off_rms, low_rms + high_rms, args.min_rms_gap_g,
                             args.min_running_off_ratio)
    if not fit["ok"]:
        raise SystemExit("commissioning rejected: " + fit["reason"])
    run_off_g = fit["run_off_g"]
    run_on_g = fit["run_on_g"]

    low_ceiling = max(low_hz)
    high_floor = min(high_hz)
    if low_ceiling >= high_floor:
        raise SystemExit("commissioning rejected: LOW and HIGH frequency overlap")
    low_high_hz = (low_ceiling + high_floor) / 2.0
    frequency_hysteresis_hz = min(2.0, (high_floor - low_ceiling) / 4.0)

    result = {
        "schema": 1,
        "source_logs": {"off": args.off, "low": args.low, "high": args.high},
        "source_windows": counts,
        "observed": {
            "off_rms_max_g": max(off_rms),
            "running_rms_min_g": fit["running_floor_g"],
            "low_frequency_max_hz": low_ceiling,
            "high_frequency_min_hz": high_floor,
            "rms_gap_g": fit["rms_gap_g"],
            "running_off_ratio": fit["running_off_ratio"],
        },
        "decision": "accepted",
        "settings": {
            "run_on_g": run_on_g,
            "run_off_g": run_off_g,
            "low_high_hz": low_high_hz,
            "frequency_hysteresis_hz": frequency_hysteresis_hz,
            "enter_windows": 2,
            "change_windows": args.change_windows,
        },
    }
    with open(args.output, "x", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)
        fh.write("\n")

    if args.port:
        settings = result["settings"]
        command = "SET %.6f %.6f %.3f %.3f %d %d" % (
            settings["run_on_g"], settings["run_off_g"],
            settings["low_high_hz"], settings["frequency_hysteresis_hz"],
            settings["enter_windows"], settings["change_windows"])
        monitor = Monitor(args.port)
        try:
            result["device_config"] = monitor.command(command, "CFG")
            result["device_save"] = monitor.command("SAVE", "OK SAVED")
        finally:
            monitor.close()
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
