#!/usr/bin/env python3
"""Run and score a steady-state soak: one fan state, unchanged, for a while.

The reliability metric is event-level, not window accuracy:

    false transitions per hour, ESP32 resets, sensor faults, missing samples,
    and slow vibration/frequency drift.

The 4 Ah bench battery limits how long a run can last, so results are always
normalised per hour and the requested duration is checked against a supplied
device current draw instead of assuming an overnight test.
"""

import argparse
import csv
import datetime as dt
import json
import os
import statistics
import subprocess
import sys
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
LOGS = os.path.join(ROOT, "logs")
RUNNING = {"low", "high"}
RUN_BOUNDARY_REASONS = {"state_change", "start", "stop"}
SENSOR_FAULT_REASONS = {"sensor_fault", "sensor_error"}


def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def timestamp(value):
    return dt.datetime.fromisoformat(value.replace("Z", "+00:00"))


def slope_per_hour(values):
    if len(values) < 2:
        return 0.0
    n = len(values)
    xs = list(range(n))
    mean_x = sum(xs) / n
    mean_y = sum(values) / n
    denominator = sum((x - mean_x) ** 2 for x in xs)
    if denominator == 0:
        return 0.0
    slope = sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, values)) / denominator
    return slope * 3600.0


def battery_hours(capacity_ah, device_ma):
    if device_ma <= 0:
        return None
    return capacity_ah * 1000.0 / device_ma


def analyze_soak(metrics, events, duration_seconds, expected_state, alerts=()):
    hours = max(duration_seconds / 3600.0, 1e-9)

    device_gaps = 0
    host_gaps = 0
    for previous, current in zip(metrics, metrics[1:]):
        if previous.get("boot_id") == current.get("boot_id"):
            try:
                delta_uptime = (float(current["uptime_ms"]) -
                                float(previous["uptime_ms"])) / 1000.0
                if delta_uptime > 1.5:
                    device_gaps += round(delta_uptime) - 1
            except (KeyError, TypeError, ValueError):
                pass
        try:
            delta = (timestamp(current["received_at"]) -
                     timestamp(previous["received_at"])).total_seconds()
            if delta > 1.5:
                host_gaps += round(delta) - 1
        except (KeyError, ValueError):
            pass

    expected_running = (expected_state or "").lower() in RUNNING
    resets = sum(1 for row in events if row.get("reason") == "boot")
    sensor_faults = sum(1 for row in events if row.get("reason") in SENSOR_FAULT_REASONS)
    false_transitions = 0
    runstate_false_transitions = 0
    speed_changes = 0
    for row in events:
        if row.get("reason") not in RUN_BOUNDARY_REASONS:
            continue
        old = row.get("from_state", "").lower()
        new = row.get("to_state", "").lower()
        if new != (expected_state or "").lower():
            false_transitions += 1
        if (old in RUNNING) != (new in RUNNING):
            if (new in RUNNING) != expected_running:
                runstate_false_transitions += 1
        elif new in RUNNING:
            speed_changes += 1

    rms_values = []
    hz_values = []
    confidence_values = []
    for row in metrics:
        if expected_state and row.get("stable", "").lower() != expected_state.lower():
            continue
        try:
            rms_values.append(float(row["rms_g"]))
            hz_values.append(float(row["dominant_hz"]))
        except (KeyError, ValueError):
            continue
        try:
            confidence_values.append(float(row["freq_confidence"]))
        except (KeyError, TypeError, ValueError):
            pass

    alert_counts = Counter(row.get("type", "") for row in alerts)
    silent = alert_counts.get("device_silent", 0) + alert_counts.get("device_disconnect", 0)

    def quartile_drift(values):
        if len(values) < 4:
            return None
        quarter = max(1, len(values) // 4)
        first = statistics.median(values[:quarter])
        last = statistics.median(values[-quarter:])
        change = last - first
        percent = (change / first * 100.0) if first else None
        return {"first_quartile_median": round(first, 6),
                "last_quartile_median": round(last, 6),
                "change": round(change, 6),
                "change_percent": round(percent, 3) if percent is not None else None}

    expected_count = round(duration_seconds)
    missing = max(0, expected_count - len(metrics))
    return {
        "expected_state": expected_state,
        "duration_seconds": duration_seconds,
        "metrics": len(metrics),
        "expected_metrics": expected_count,
        "missing_samples": missing,
        "device_gap_missing_samples": device_gaps,
        "host_receipt_gaps": host_gaps,
        "false_transitions": false_transitions,
        "false_transitions_per_hour": round(false_transitions / hours, 3),
        "runstate_false_transitions": runstate_false_transitions,
        "runstate_false_transitions_per_hour":
            round(runstate_false_transitions / hours, 3),
        "speed_changes": speed_changes,
        "speed_changes_per_hour": round(speed_changes / hours, 3),
        "resets": resets,
        "resets_per_hour": round(resets / hours, 3),
        "sensor_faults": sensor_faults,
        "sensor_faults_per_hour": round(sensor_faults / hours, 3),
        "rms_g_slope_per_hour": round(slope_per_hour(rms_values), 6),
        "dominant_hz_slope_per_hour": round(slope_per_hour(hz_values), 6),
        "rms_drift": quartile_drift(rms_values),
        "frequency_drift": quartile_drift(hz_values),
        "frequency_confidence": {
            "median": round(statistics.median(confidence_values), 3)
                if confidence_values else None,
            "min": round(min(confidence_values), 3) if confidence_values else None,
        },
        "host_alerts": dict(alert_counts),
        "clean": (runstate_false_transitions == 0 and resets == 0
                  and sensor_faults == 0 and device_gaps == 0 and silent == 0),
    }


def monitor_command(args):
    return [sys.executable, os.path.join(HERE, "fan_monitor.py"), "monitor",
            "--port", args.port, "--campaign", args.campaign,
            "--mount-id", args.mount_id, "--session", args.session,
            "--duration-seconds", str(args.duration_seconds),
            "--stop-on-exit"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port")
    parser.add_argument("--campaign")
    parser.add_argument("--mount-id")
    parser.add_argument("--session")
    parser.add_argument("--expected-state", required=True,
                        choices=["off", "low", "high"])
    parser.add_argument("--duration-seconds", type=int, default=1800)
    parser.add_argument("--battery-ah", type=float, default=4.0)
    parser.add_argument("--device-ma", type=float, default=0.0,
                        help="measured node current draw; 0 disables the estimate")
    parser.add_argument("--analyze-only", action="store_true",
                        help="analyse existing logs instead of running the node")
    parser.add_argument("--output")
    args = parser.parse_args()

    if args.analyze_only:
        if not args.campaign:
            parser.error("--analyze-only needs --campaign")
    else:
        if not (args.port and args.campaign and args.mount_id and args.session):
            parser.error("running a soak needs --port --campaign --mount-id --session")

    metrics_path = os.path.join(LOGS, "fan-%s-monitor-metrics.csv" % args.campaign)
    events_path = os.path.join(LOGS, "fan-%s-monitor-events.csv" % args.campaign)
    alerts_path = os.path.join(LOGS, "fan-%s-monitor-alerts.csv" % args.campaign)

    if not args.analyze_only:
        subprocess.run(monitor_command(args), check=True)

    metrics = read_csv(metrics_path)
    events = read_csv(events_path)
    alerts = read_csv(alerts_path)
    if metrics:
        start = timestamp(metrics[0]["received_at"])
        end = timestamp(metrics[-1]["received_at"])
        events = [row for row in events
                  if start <= timestamp(row["received_at"]) <= end]
        alerts = [row for row in alerts if start <= timestamp(row["at"]) <= end]
    result = analyze_soak(metrics, events, args.duration_seconds,
                          args.expected_state, alerts)
    hours = battery_hours(args.battery_ah, args.device_ma)
    result["battery"] = {
        "capacity_ah": args.battery_ah,
        "device_ma": args.device_ma,
        "estimated_runtime_hours": round(hours, 2) if hours else None,
    }
    result["sources"] = {"metrics": metrics_path, "events": events_path}
    rendered = json.dumps(result, indent=2)
    if args.output:
        with open(args.output, "w", encoding="utf-8") as handle:
            handle.write(rendered + "\n")
    print(rendered)
    if hours and args.duration_seconds > hours * 3600.0:
        print("WARNING: requested soak exceeds estimated %0.2f h battery runtime"
              % hours, file=sys.stderr)


if __name__ == "__main__":
    main()
