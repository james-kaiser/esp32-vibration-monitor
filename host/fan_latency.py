#!/usr/bin/env python3
"""Measure detection latency for a small scripted set of real transitions.

This is intentionally not a 60-window accuracy run. The operator switches the
machine a handful of times and presses Enter at each switch instant; the host
records the press time and matches it to the next state-change event. That
gives missed transitions, false transitions, and median/worst-case delay,
including after rapid OFF/ON cycling.
"""

import argparse
import json
import os
import re
import statistics
import threading
import time

from fan_monitor import Monitor, event_reader

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.join(os.path.dirname(HERE), "logs")
RUNNING = {"low", "high"}
RUN_BOUNDARY_REASONS = {"state_change", "start", "stop"}
SENSOR_FAULT_REASONS = {"sensor_fault", "sensor_error"}


def score_latency(presses, events, timeout_seconds):
    used = set()
    results = []
    for press in presses:
        match = None
        for index, event in enumerate(events):
            if index in used:
                continue
            delta = event["arrival_monotonic"] - press["press_monotonic"]
            if delta < 0:
                continue
            if delta > timeout_seconds:
                break
            if (event.get("reason") in RUN_BOUNDARY_REASONS and
                    event["to_state"] == press["state"].lower()):
                match = index
                break
        if match is None:
            results.append({"state": press["state"], "matched": False, "delay": None})
        else:
            used.add(match)
            results.append({"state": press["state"], "matched": True,
                            "delay": round(events[match]["arrival_monotonic"] -
                                           press["press_monotonic"], 3)})
    delays = [row["delay"] for row in results if row["matched"]]
    false_events = [event for index, event in enumerate(events)
                    if index not in used and event.get("reason") in RUN_BOUNDARY_REASONS]
    return {
        "transitions": len(presses),
        "matched": len(delays),
        "missed": sum(1 for row in results if not row["matched"]),
        "false_transitions": len(false_events),
        "median_delay_seconds": round(statistics.median(delays), 3) if delays else None,
        "worst_delay_seconds": round(max(delays), 3) if delays else None,
        "results": results,
        "false_event_details": false_events,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--campaign", required=True)
    parser.add_argument("--mount-id", required=True)
    parser.add_argument("--session", required=True)
    parser.add_argument("--sequence", required=True,
                        help="space-separated target states, e.g. 'off low high off'")
    parser.add_argument("--timeout", type=float, default=15.0,
                        help="seconds to wait for each transition before it is missed")
    parser.add_argument("--output")
    args = parser.parse_args()

    sequence = args.sequence.split()
    os.makedirs(LOGS, exist_ok=True)
    monitor = Monitor(args.port)
    events = []
    stop = threading.Event()
    try:
        info = monitor.command("I", "INFO")
        print(info)
        state_match = re.search(r"\bstate=(\w+)", info)
        current = state_match.group(1).lower() if state_match else "unknown"
        monitor.command("EVENTS", "EVENTS_END")
        print(monitor.command("AUTO ON", "OK AUTO ON"))
        worker = threading.Thread(target=event_reader, args=(monitor, events, stop),
                                  daemon=True)
        worker.start()
        presses = []
        for state in sequence:
            target = state.lower()
            if target == current:
                input("Machine is already %s; press Enter to continue." % target)
                continue
            input("Set the machine to %s, then press Enter." % target)
            print("  waiting up to %.0fs for the %s event..." % (args.timeout, target))
            press = {"state": target, "press_monotonic": time.monotonic(),
                     "received_at": time.strftime("%Y-%m-%dT%H:%M:%SZ",
                                                  time.gmtime())}
            deadline = press["press_monotonic"] + args.timeout
            matched = False
            while time.monotonic() < deadline and not stop.is_set():
                if any(event.get("reason") in RUN_BOUNDARY_REASONS and
                       event["to_state"] == target and
                       event["arrival_monotonic"] >= press["press_monotonic"]
                       for event in events):
                    matched = True
                    break
                time.sleep(0.02)
            presses.append(press)
            if matched:
                current = target
        time.sleep(1.0)
        stop.set()
        worker.join(timeout=2)
    finally:
        stop.set()
        monitor.close()

    result = score_latency(presses, events, args.timeout)
    for row in result["results"]:
        print("  %-5s %s" % (row["state"],
                             "%.3fs" % row["delay"] if row["matched"] else "MISSED"))
    result.update({"campaign": args.campaign, "mount_id": args.mount_id,
                   "session": args.session, "sequence": sequence})
    rendered = json.dumps(result, indent=2)
    if args.output:
        with open(args.output, "w", encoding="utf-8") as handle:
            handle.write(rendered + "\n")
    print(rendered)


if __name__ == "__main__":
    main()
