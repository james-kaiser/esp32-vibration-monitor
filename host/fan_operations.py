#!/usr/bin/env python3
"""Turn fan-node transition events into useful operating records and alerts."""

import argparse
import csv
import datetime as dt
import json


RUNNING = {"low", "high"}
RUN_BOUNDARY_REASONS = {"state_change", "start", "stop"}
SENSOR_FAULT_REASONS = {"sensor_fault", "sensor_error"}


def timestamp(value):
    return dt.datetime.fromisoformat(value.replace("Z", "+00:00"))


def event_time_fn(events):
    """Build a per-boot clock from device uptime.

    Events drained after an outage all share one host receipt time, but each
    carries its device uptime. Anchoring each boot to its smallest
    (receipt - uptime) and then adding uptime recovers the true spacing without
    trusting host arrival order or tying ordering to how late the drain ran.
    """
    anchors = {}
    for event in events:
        uptime = event.get("uptime_ms")
        if uptime in (None, ""):
            continue
        try:
            candidate = timestamp(event["received_at"]) - dt.timedelta(
                milliseconds=float(uptime))
        except (TypeError, ValueError):
            continue
        boot = event.get("boot_id", "")
        if boot not in anchors or candidate < anchors[boot]:
            anchors[boot] = candidate

    def when(row):
        uptime = row.get("uptime_ms")
        boot = row.get("boot_id", "")
        if uptime not in (None, "") and boot in anchors:
            try:
                return anchors[boot] + dt.timedelta(milliseconds=float(uptime))
            except (TypeError, ValueError):
                pass
        return timestamp(row["received_at"])

    return when


def load_events(paths):
    by_id = {}
    for path in paths:
        with open(path, newline="", encoding="utf-8") as handle:
            for row in csv.DictReader(handle):
                event_id = row.get("event_id") or row.get("event_sequence")
                key = (row["boot_id"], event_id)
                if key in by_id and by_id[key] != row:
                    raise ValueError("conflicting duplicate event %s/%s" % key)
                by_id[key] = row
    events = list(by_id.values())
    events.sort(key=lambda row: (timestamp(row["received_at"]), row["boot_id"],
                                 int(row.get("event_id") or row.get("event_sequence"))))
    return events


def summarize(events, short_cycle_seconds, max_runtime_seconds,
              max_starts_per_hour, as_of=None, expect_running=False):
    time_of = event_time_fn(events)
    runs = []
    alerts = []
    active = None
    speed_started = None
    previous = None
    starts = []

    for event in events:
        when = time_of(event)
        old = event["from_state"].lower()
        new = event["to_state"].lower()
        reason = event.get("reason", "state_change")
        if reason == "boot":
            alerts.append({"type": "boot", "at": event["received_at"],
                           "reset": event.get("health", "unknown"),
                           "previous_state": old,
                           "partial_run": old in RUNNING})
            if old in RUNNING and active is None:
                active = {"started_at": time_of(event).isoformat(), "ended_at": None,
                          "seconds": None,
                          "seconds_by_state": {"low": 0.0, "high": 0.0},
                          "complete": False, "partial_start": True}
                speed_started = when
                previous = old
            continue
        if reason in SENSOR_FAULT_REASONS:
            alerts.append({"type": "sensor_fault", "at": event["received_at"],
                           "health": event.get("health", "unknown")})
            previous = "unknown"
            continue
        if reason == "sensor_recovered":
            if new in RUNNING:
                previous = new
            continue
        if reason not in RUN_BOUNDARY_REASONS:
            continue  # annotations: short_run, long_run, periodic, activity_threshold
        if previous is not None and old != previous:
            alerts.append({"type": "event_gap", "at": event["received_at"],
                           "expected_from": previous, "reported_from": old})

        if active is not None and speed_started is not None and old in RUNNING:
            active["seconds_by_state"][old] += (when - speed_started).total_seconds()
            speed_started = when

        if old == "off" and new in RUNNING:
            active = {"started_at": time_of(event).isoformat(), "ended_at": None,
                      "seconds": None, "seconds_by_state": {"low": 0.0, "high": 0.0},
                      "complete": False}
            speed_started = when
            starts.append(when)
        elif old in RUNNING and new == "off" and active is not None:
            active["ended_at"] = time_of(event).isoformat()
            active["seconds"] = (when - timestamp(active["started_at"])).total_seconds()
            active["complete"] = True
            active["seconds_by_state"] = {
                key: round(value, 3) for key, value in active["seconds_by_state"].items()
            }
            active["seconds"] = round(active["seconds"], 3)
            runs.append(active)
            if active["seconds"] < short_cycle_seconds:
                alerts.append({"type": "short_cycle", "at": active["ended_at"],
                               "runtime_seconds": active["seconds"],
                               "threshold_seconds": short_cycle_seconds})
            if active["seconds"] > max_runtime_seconds:
                alerts.append({"type": "max_runtime", "at": active["ended_at"],
                               "runtime_seconds": active["seconds"],
                               "threshold_seconds": max_runtime_seconds})
            active = None
            speed_started = None
        previous = new

    if active is not None:
        end = as_of or (time_of(events[-1]) if events else
                        dt.datetime.now(dt.timezone.utc))
        if speed_started is not None and previous in RUNNING:
            active["seconds_by_state"][previous] += (end - speed_started).total_seconds()
        active["seconds"] = round((end - timestamp(active["started_at"])).total_seconds(), 3)
        active["seconds_by_state"] = {
            key: round(value, 3) for key, value in active["seconds_by_state"].items()
        }
        runs.append(active)
        if active["seconds"] > max_runtime_seconds:
            alerts.append({"type": "max_runtime_active", "at": end.isoformat(),
                           "runtime_seconds": active["seconds"],
                           "threshold_seconds": max_runtime_seconds})

    peak_starts = 0
    for index, start in enumerate(starts):
        count = sum(0 <= (other - start).total_seconds() < 3600 for other in starts[index:])
        peak_starts = max(peak_starts, count)
    if peak_starts > max_starts_per_hour:
        alerts.append({"type": "excess_starts", "peak_starts_per_hour": peak_starts,
                       "threshold": max_starts_per_hour})

    completed = [run for run in runs if run["complete"]]
    daily_runtime = {}
    for run in completed:
        day = timestamp(run["ended_at"]).date().isoformat()
        daily_runtime[day] = round(
            daily_runtime.get(day, 0.0) + run["seconds"], 3)
    if expect_running and not starts:
        alerts.append({"type": "did_not_start",
                       "at": events[-1]["received_at"] if events else None})
    return {
        "events": len(events),
        "starts": len(starts),
        "completed_cycles": len(completed),
        "total_completed_runtime_seconds": round(
            sum(run["seconds"] for run in completed), 3),
        "daily_runtime_seconds": daily_runtime,
        "peak_starts_per_hour": peak_starts,
        "runs": runs,
        "alerts": alerts,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("events", nargs="+")
    parser.add_argument("--short-cycle-seconds", type=float, default=60)
    parser.add_argument("--max-runtime-seconds", type=float, default=3600)
    parser.add_argument("--max-starts-per-hour", type=int, default=10)
    parser.add_argument("--expect-running", action="store_true",
                        help="alert if the log contains no RUNNING run at all")
    parser.add_argument("--output")
    args = parser.parse_args()
    result = summarize(load_events(args.events), args.short_cycle_seconds,
                       args.max_runtime_seconds, args.max_starts_per_hour,
                       expect_running=args.expect_running)
    rendered = json.dumps(result, indent=2)
    if args.output:
        with open(args.output, "w", encoding="utf-8") as handle:
            handle.write(rendered + "\n")
    print(rendered)


if __name__ == "__main__":
    main()
