#!/usr/bin/env python3
"""Disturbance-rejection test: while the machine is OFF, handle it.

Touching the housing, moving the swivel, bumping the bench, or moving the cable
must not create a RUNNING event. The operator marks the start and end of each
disturbance; the host counts any RUNNING state-change event inside those windows.
"""

import argparse
import json
import os
import threading
import time

from fan_monitor import Monitor, event_reader

HERE = os.path.dirname(os.path.abspath(__file__))
RUNNING = {"low", "high"}
RUN_BOUNDARY_REASONS = {"state_change", "start", "stop"}
SENSOR_FAULT_REASONS = {"sensor_fault", "sensor_error"}


def score_disturbance(intervals, events):
    by_disturbance = []
    false_total = 0
    for interval in intervals:
        hits = [event for event in events
                if event.get("reason") in RUN_BOUNDARY_REASONS and
                event["to_state"] in RUNNING and
                interval["start_monotonic"] <= event["arrival_monotonic"]
                <= interval["end_monotonic"]]
        false_total += len(hits)
        by_disturbance.append({"label": interval["label"],
                               "false_running_events": len(hits),
                               "false_event_details": hits})
    return {"disturbances": len(intervals), "false_transitions": false_total,
            "pass": false_total == 0, "by_disturbance": by_disturbance}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--campaign", required=True)
    parser.add_argument("--mount-id", required=True)
    parser.add_argument("--session", required=True)
    parser.add_argument("--disturbances", default=
                        "touch housing,move swivel,bump bench,handle cable")
    parser.add_argument("--grace-seconds", type=float, default=3.0,
                        help="keep counting events this long after each disturbance ends")
    parser.add_argument("--output")
    args = parser.parse_args()

    labels = [item.strip() for item in args.disturbances.split(",") if item.strip()]
    os.makedirs(os.path.join(os.path.dirname(HERE), "logs"), exist_ok=True)
    monitor = Monitor(args.port)
    events = []
    stop = threading.Event()
    intervals = []
    try:
        print(monitor.command("I", "INFO"))
        monitor.command("EVENTS", "EVENTS_END")
        print(monitor.command("AUTO ON", "OK AUTO ON"))
        input("Confirm the machine is OFF and settled, then press Enter.")
        worker = threading.Thread(target=event_reader, args=(monitor, events, stop),
                                  daemon=True)
        worker.start()
        for label in labels:
            input("Press Enter to start disturbance: %s" % label)
            start = time.monotonic()
            input("Perform '%s'; press Enter when done." % label)
            intervals.append({"label": label, "start_monotonic": start,
                              "end_monotonic": time.monotonic() +
                              args.grace_seconds})
        time.sleep(args.grace_seconds)
        stop.set()
        worker.join(timeout=2)
    finally:
        stop.set()
        monitor.close()

    result = score_disturbance(intervals, events)
    result.update({"campaign": args.campaign, "mount_id": args.mount_id,
                   "session": args.session})
    rendered = json.dumps(result, indent=2)
    if args.output:
        with open(args.output, "w", encoding="utf-8") as handle:
            handle.write(rendered + "\n")
    print(rendered)


if __name__ == "__main__":
    main()
