#!/usr/bin/env python3
"""Guided automatic commissioning for a new mounting or a new machine.

Instead of hand-editing fan-specific thresholds, the operator:
  1. leaves the machine OFF and lets the node learn the stationary noise floor;
  2. runs the machine normally for a short period;
  3. lets the host calculate safe hysteresis and margins.

Commissioning refuses when OFF and RUNNING overlap at all, when the separation
is too small to be safe, or when too few windows were observed.
"""

import argparse
import json
import os
import statistics
import time

from fan_fit_config import fit_run_thresholds
from fan_monitor import Monitor

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.join(os.path.dirname(HERE), "logs")


def commission(off_rms, running_rms, running_hz, min_windows=10,
               min_gap_g=0.005, min_ratio=2.0, default_low_high_hz=52.0,
               change_windows=5):
    counts = {"off": len(off_rms), "running": len(running_rms)}
    short = [name for name, count in counts.items() if count < min_windows]
    if short:
        return {"decision": "rejected",
                "reason": "fewer than %d windows for %s" %
                          (min_windows, ", ".join(short)),
                "source_windows": counts}
    if not running_rms:
        return {"decision": "rejected", "reason": "no running windows",
                "source_windows": counts}
    if not running_hz:
        running_hz = [default_low_high_hz]

    fit = fit_run_thresholds(off_rms, running_rms, min_gap_g, min_ratio)
    if not fit["ok"]:
        rejected = {"decision": "rejected", "reason": fit["reason"],
                    "source_windows": counts}
        if "off_guard_g" in fit:
            rejected["observed"] = {"off_guard_g": fit["off_guard_g"],
                                    "running_floor_g": fit["running_floor_g"]}
        return rejected

    ordered = sorted(running_hz)
    low_half = ordered[:len(ordered) // 2]
    high_half = ordered[len(ordered) // 2:]
    low_ceiling = max(low_half)
    high_floor = min(high_half)
    if high_floor - low_ceiling > 5.0:
        low_high_hz = (low_ceiling + high_floor) / 2.0
        frequency_hysteresis_hz = min(2.0, (high_floor - low_ceiling) / 4.0)
        speed_split = "observed"
    else:
        low_high_hz = default_low_high_hz
        frequency_hysteresis_hz = 2.0
        speed_split = "single-speed-default"

    return {
        "decision": "accepted",
        "source_windows": counts,
        "observed": {
            "off_guard_g": fit["off_guard_g"], "running_floor_g": fit["running_floor_g"],
            "rms_gap_g": fit["rms_gap_g"], "running_off_ratio": fit["running_off_ratio"],
            "running_hz_min": min(running_hz), "running_hz_max": max(running_hz),
            "speed_split": speed_split,
        },
        "settings": {
            "run_on_g": fit["run_on_g"],
            "run_off_g": fit["run_off_g"],
            "low_high_hz": low_high_hz,
            "frequency_hysteresis_hz": frequency_hysteresis_hz,
            "enter_windows": 2,
            "change_windows": change_windows,
        },
    }


def capture(monitor, seconds, settle_seconds, label=""):
    rms, hz, confidence = [], [], []
    start = time.monotonic()
    deadline = start + settle_seconds + seconds
    total = settle_seconds + seconds
    last_report = -5.0
    print("  capturing %ds for %s (settle %ds then %ds of windows)" %
          (total, label or "mode", settle_seconds, seconds))
    while time.monotonic() < deadline:
        line = monitor.readline()
        elapsed = time.monotonic() - start
        if elapsed - last_report >= 5.0:
            print("    %s %.0f/%ds, %d windows" % (label or "mode", elapsed,
                                                   total, len(rms)))
            last_report = elapsed
        if not line:
            continue
        parts = line.split()
        if parts and parts[0] == "METRIC" and len(parts) in (8, 9) and \
                elapsed >= settle_seconds:
            try:
                rms.append(float(parts[3]))
                hz.append(float(parts[4]))
                if len(parts) == 9:
                    confidence.append(float(parts[5]))
            except ValueError:
                continue
    print("    %s done: %d windows" % (label or "mode", len(rms)))
    return rms, hz, confidence


def mode_stats(rms_values, hz_values, confidence_values):
    if not rms_values:
        return {"windows": 0}
    stats = {
        "windows": len(rms_values),
        "rms_g_median": round(statistics.median(rms_values), 6),
        "rms_g_max": round(max(rms_values), 6),
    }
    if hz_values:
        stats["dominant_hz_median"] = round(statistics.median(hz_values), 2)
    if confidence_values:
        stats["frequency_confidence_median"] = round(
            statistics.median(confidence_values), 3)
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--off-seconds", type=int, default=20)
    parser.add_argument("--running-seconds", type=int, default=20)
    parser.add_argument("--settle-seconds", type=int, default=5)
    parser.add_argument("--min-windows", type=int, default=10)
    parser.add_argument("--min-rms-gap-g", type=float, default=0.005)
    parser.add_argument("--min-running-off-ratio", type=float, default=2.0)
    parser.add_argument("--default-low-high-hz", type=float, default=52.0)
    parser.add_argument("--running-modes", default="running",
                        help="comma-separated running modes to sample; the "
                             "quietest sets the ON threshold")
    parser.add_argument("--change-windows", type=int, default=5,
                        help="product-profile debounce written into the settings")
    parser.add_argument("--apply", action="store_true",
                        help="write accepted settings to the node and save them")
    args = parser.parse_args()
    if os.path.exists(args.output):
        raise SystemExit("refusing to overwrite: " + args.output)
    running_modes = [name.strip() for name in args.running_modes.split(",")
                     if name.strip()] or ["running"]

    os.makedirs(LOGS, exist_ok=True)
    monitor = Monitor(args.port)
    try:
        print(monitor.command("I", "INFO"))
        print(monitor.command("CFG", "CFG"))
        monitor.command("EVENTS", "EVENTS_END")
        print(monitor.command("AUTO ON", "OK AUTO ON"))
        input("Ensure the machine is OFF and settled; press Enter to learn the noise floor.")
        off_rms, off_hz, off_confidence = capture(
            monitor, args.off_seconds, args.settle_seconds, "off")
        running_rms, running_hz, running_confidence = [], [], []
        modes = {}
        for name in running_modes:
            input("Set the machine to '%s' and let it settle; press Enter to observe it." % name)
            rms, hz, confidence = capture(monitor, args.running_seconds,
                                          args.settle_seconds, name)
            modes[name] = mode_stats(rms, hz, confidence)
            running_rms += rms
            running_hz += hz
            running_confidence += confidence
    finally:
        monitor.close()

    result = commission(off_rms, running_rms, running_hz, args.min_windows,
                        args.min_rms_gap_g, args.min_running_off_ratio,
                        args.default_low_high_hz, args.change_windows)
    result["off"] = mode_stats(off_rms, off_hz, off_confidence)
    result["modes"] = modes
    if result["decision"] == "accepted":
        run_on = result["settings"]["run_on_g"]
        result["weak_modes_below_run_on"] = [
            name for name, stats in modes.items()
            if stats.get("rms_g_max", 0.0) < run_on]
    if result["decision"] == "accepted" and args.apply:
        settings = result["settings"]
        command = "SET %.6f %.6f %.3f %.3f %d %d" % (
            settings["run_on_g"], settings["run_off_g"], settings["low_high_hz"],
            settings["frequency_hysteresis_hz"], settings["enter_windows"],
            settings["change_windows"])
        monitor = Monitor(args.port)
        try:
            result["device_config"] = monitor.command(command, "CFG")
            result["device_save"] = monitor.command("SAVE", "OK SAVED")
        finally:
            monitor.close()

    with open(args.output, "x", encoding="utf-8") as handle:
        json.dump(result, handle, indent=2)
        handle.write("\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
