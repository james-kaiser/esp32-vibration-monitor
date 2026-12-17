#!/usr/bin/env python3
"""Adversarial scoring for a strap-on run-state monitor.

Two modes:

  runs    Score labelled OFF/RUNNING captures (e.g. a knock while OFF, nearby
          machine vibration, a remount). Each run is listed individually so a
          single false start is visible rather than averaged away.

  streams Score a composite stream that contains real OFF->RUNNING->OFF
          transitions, so start AND stop latency can be measured (fixed-length
          captures cannot measure stop latency).

Detectors are the same implementations used by fan_detector_sweep.py, so the
result is directly comparable with the parameter sweep.

"""

import argparse
import csv
import json
import os
from collections import defaultdict

import numpy as np

from fan_detector_sweep import (LSB_PER_G, load_runs, simulate_a, simulate_b,
                                score_run)

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.join(os.path.dirname(HERE), "logs")


def run_outcomes(runs, order, detector, on_g, off_g, window_s, confirm):
    rows = []
    for run_id in order:
        run = runs[run_id]
        sim = simulate_a if detector == "A" else simulate_b
        state, events, decisions, step = sim(run["mag"], run["t_us"], on_g, off_g,
                                              window_s, confirm)
        scored = score_run(events, decisions, step, run["state"], run["t_us"], confirm)
        rows.append({"run_id": run_id, "scenario": run.get("scenario", run["state"]),
                     "label": run["state"], "source": run["source"], **scored})
    return rows


def truth_events(t_us, labels):
    """Collapse a per-sample label stream to off/running transition instants."""
    events = []
    previous = None
    for i, label in enumerate(labels):
        state = "off" if label == "off" else "running"
        if state != previous:
            if previous is not None:
                events.append({"t_us": float(t_us[i]), "from": previous, "to": state})
            previous = state
    return events


def match_latency(truth, detected, timeout_s, tolerance_s=0.0):
    """Match truth transitions to the first detector event of the same direction.

    Returns (matched, missed, false) latency lists in seconds.
    """
    used = set()
    latencies = {"running": [], "off": []}
    missed = {"running": [], "off": []}
    for transition in truth:
        target = transition["to"]
        best = None
        for index, event in enumerate(detected):
            if index in used or event["to"] != target:
                continue
            latency = (event["t_us"] - transition["t_us"]) / 1e6
            if -tolerance_s <= latency <= timeout_s:
                if best is None or latency < best[1]:
                    best = (index, latency)
        if best is None:
            missed[target].append(transition["t_us"])
        else:
            used.add(best[0])
            latencies[target].append(best[1])
    # Acquisition events (from UNKNOWN) are not false transitions; the monitor
    # has to settle into some state at start-up.
    false = [e for i, e in enumerate(detected) if i not in used and e["from"] != "unknown"]
    return latencies, missed, false


def load_streams(paths):
    streams = {}
    for path in paths:
        with open(path, newline="", encoding="utf-8") as fh:
            for row in csv.DictReader(fh):
                sid = row["stream_id"]
                stream = streams.setdefault(sid, {"t_us": [], "ax": [], "ay": [], "az": [],
                                                  "labels": [], "source": os.path.basename(path)})
                stream["t_us"].append(int(row["t_us"]))
                stream["ax"].append(int(row["ax_raw"]))
                stream["ay"].append(int(row["ay_raw"]))
                stream["az"].append(int(row["az_raw"]))
                stream["labels"].append(row["state"])
    for stream in streams.values():
        stream["t_us"] = np.asarray(stream["t_us"], dtype=np.float64)
        xyz = np.column_stack([stream["ax"], stream["ay"], stream["az"]]).astype(np.float64) / LSB_PER_G
        xyz -= xyz.mean(axis=0)
        stream["mag"] = np.sqrt(np.sum(xyz * xyz, axis=1))
    return streams


def stream_outcomes(streams, detector, on_g, off_g, window_s, confirm, timeout_s):
    rows = []
    sim = simulate_a if detector == "A" else simulate_b
    for sid, stream in streams.items():
        _, events, _, _ = sim(stream["mag"], stream["t_us"], on_g, off_g, window_s, confirm)
        truth = truth_events(stream["t_us"], stream["labels"])
        latencies, missed, false = match_latency(truth, events, timeout_s)
        rows.append({
            "stream_id": sid, "source": stream["source"],
            "truth_starts": sum(1 for t in truth if t["to"] == "running"),
            "truth_stops": sum(1 for t in truth if t["to"] == "off"),
            "start_latency_median_s": float(np.median(latencies["running"])) if latencies["running"] else None,
            "start_latency_worst_s": max(latencies["running"]) if latencies["running"] else None,
            "stop_latency_median_s": float(np.median(latencies["off"])) if latencies["off"] else None,
            "stop_latency_worst_s": max(latencies["off"]) if latencies["off"] else None,
            "missed_starts": len(missed["running"]), "missed_stops": len(missed["off"]),
            "false_transitions": len(false),
        })
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw", nargs="+", default=[], help="labelled run captures")
    parser.add_argument("--streams", nargs="+", default=[], help="composite stream CSVs")
    parser.add_argument("--detector", choices=("A", "B"), required=True)
    parser.add_argument("--on-g", type=float, required=True)
    parser.add_argument("--off-g", type=float, required=True)
    parser.add_argument("--window-s", type=float, required=True,
                        help="RMS window (A) or persistence (B)")
    parser.add_argument("--confirm", type=int, default=1)
    parser.add_argument("--timeout-s", type=float, default=5.0)
    parser.add_argument("--campaign", required=True)
    parser.add_argument("--outdir", default=LOGS)
    args = parser.parse_args()
    if not args.raw and not args.streams:
        parser.error("provide --raw and/or --streams")

    output = os.path.join(args.outdir, "fan-%s-adversarial.json" % args.campaign)
    if os.path.exists(output):
        raise SystemExit("refusing to overwrite: " + output)

    payload = {"campaign": args.campaign, "detector": args.detector,
               "on_g": args.on_g, "off_g": args.off_g, "window_s": args.window_s,
               "confirm": args.confirm}
    if args.raw:
        runs, order = load_runs(args.raw)
        payload["runs"] = run_outcomes(runs, order, args.detector, args.on_g,
                                       args.off_g, args.window_s, args.confirm)
    if args.streams:
        streams = load_streams(args.streams)
        payload["streams"] = stream_outcomes(streams, args.detector, args.on_g,
                                             args.off_g, args.window_s, args.confirm,
                                             args.timeout_s)
    with open(output, "x", encoding="utf-8") as fh:
        json.dump(payload, fh, indent=2)
        fh.write("\n")
    print(json.dumps(payload, indent=2)[:4000])
    print("\nwrote " + output)


if __name__ == "__main__":
    main()
