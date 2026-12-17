#!/usr/bin/env python3
"""Phase 6 adversarial validation + parameter selection (console app).

Scores detector configurations over preserved monitor evidence (METRIC csvs
with rms_g/freq_confidence columns; truth comes from the campaign label, not
the detector columns):

  OFF-truth     --off CSVs      (knocks, handling, cable, remount, nearby)
  RUNNING-truth --running CSVs  (low/high operation, long runs)
  transition    --stream CSV + --truth "off,10;low,5;off,10" (short run,
                  rapid restart, startup, coast-down with annotated durations)

Grid: A enter/change {2,3} x {2,3} x spectral gate {off, calibrated} over the
profile's thresholds (--profile refuses threshold mismatch), plus B activity
per persistence replayed independently from raw XYZ (--raw).

Selection rule (all must hold for the shipped config):
  zero false starts on OFF-truth; zero missed starts / false stops on
  RUNNING-truth; every short run yields START and STOP; rapid restarts stay
  two runs; worst start latency within --max-start-s; activity-only allowed.

Lockout (--lockout-s) is analysis-only: windows inside the lockout after a
commit are ignored. Selecting it requires a firmware change; the tool flags it.

Exit 0 when a config passes everything, 1 otherwise. Prints a table.
"""

import argparse
import csv
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def read_metrics(path):
    with open(path, newline="", encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        raise SystemExit("no rows in " + path)
    for col in ("rms_g", "freq_confidence"):
        if col not in rows[0]:
            raise SystemExit("column %s missing in %s" % (col, path))
    return rows


def candidate(row, on_g, off_g, gate, stable_running):
    rms = float(row["rms_g"])
    conf = float(row["freq_confidence"])
    thr = off_g if stable_running else on_g
    if rms < thr:
        return "off"
    if gate > 0 and not stable_running and conf < gate:
        return "off"
    return "running"


def run_windows(rows, on_g, off_g, gate, enter, change, lockout_windows=0):
    """Replay asymmetric confirm-debounce. enter: OFF->RUNNING + acquisition;
    change: RUNNING->OFF. Matches firmware v5 + host C++ core."""
    stable, pending, count = "off", None, 0
    commits = []
    locked_until = -1
    for i, row in enumerate(rows):
        if i <= locked_until:
            continue
        cand = candidate(row, on_g, off_g, gate, stable == "running")
        if cand == stable:
            pending, count = None, 0
        elif cand == pending:
            count += 1
        else:
            pending, count = cand, 1
        need = enter if cand == "running" else change
        if count >= need and cand != stable:
            commits.append((i, stable, cand))
            stable = cand
            pending, count = None, 0
            if lockout_windows > 0:
                locked_until = i + lockout_windows
    return commits


def score_off(files, on_g, off_g, gate, enter, change, lockout):
    false_starts, worst = 0, 0
    for path in files:
        rows = read_metrics(path)
        commits = run_windows(rows, on_g, off_g, gate, enter, change, lockout)
        starts = [c for c in commits if c[2] == "running"]
        false_starts += len(starts)
        if starts:
            worst = max(worst, starts[0][0] + 1)
    return {"false_starts": false_starts, "worst_start_windows": worst}


def score_running(files, on_g, off_g, gate, enter, change, lockout_windows):
    missed, false_stops, worst = 0, 0, 0
    for path in files:
        rows = read_metrics(path)
        commits = run_windows(rows, on_g, off_g, gate, enter, change, lockout_windows)
        starts = [c for c in commits if c[2] == "running"]
        stops = [c for c in commits
                 if c[2] == "off" and any(s[0] < c[0] for s in starts)]
        if not starts:
            missed += 1
        else:
            worst = max(worst, starts[0][0] + 1)
        # A stop on the final window is capture teardown, not a false stop.
        false_stops += len([c for c in stops if c[0] < len(rows) - 1])
    return {"missed_starts": missed, "false_stops": false_stops,
            "worst_start_windows": worst}


def parse_truth(spec):
    """'off,10;low,5;off,10' -> [(state, windows)]."""
    segs = []
    for part in spec.split(";"):
        state, windows = part.split(",")
        segs.append((state.strip().lower(), int(windows)))
    return segs


def score_stream(rows, truth, on_g, off_g, gate, enter, change, lockout):
    truth_states = []
    for state, windows in truth:
        truth_states += ["running" if state in ("low", "high") else "off"] * windows
    n = min(len(rows), len(truth_states))
    rows, truth_states = rows[:n], truth_states[:n]
    commits = run_windows(rows, on_g, off_g, gate, enter, change, lockout)
    # truth transitions (index, direction)
    truth_trans, prev = [], truth_states[0]
    for i in range(1, len(truth_states)):
        if truth_states[i] != prev:
            truth_trans.append((i, truth_states[i]))
            prev = truth_states[i]
    used, lat, missed = set(), [], 0
    for ti, direction in truth_trans:
        best = None
        for j, (ci, _, to) in enumerate(commits):
            if j in used or to != direction:
                continue
            d = ci - ti
            if 0 <= d <= 10 and (best is None or d < best[1]):
                best = (j, d)
        if best is None:
            missed += 1
        else:
            used.add(best[0])
            lat.append(best[1])
    false = len([j for j in range(len(commits)) if j not in used])
    runs = sum(1 for _, f, t in commits if f == "off" and t == "running")
    return {"missed": missed, "false": false, "runs": runs,
            "worst_latency_windows": max(lat) if lat else None}


def score_b_activity(nmetric_files, raw_files, on_g, off_g, persist_ms, confirm=1):
    """Replay B independently per persistence from raw XYZ when available.

    With --raw captures: causal EMA magnitude (same rule as firmware
    updateStreamB) + streaming buckets at persist_ms, so each persistence row
    is a genuinely independent replay. Without raw evidence the row is marked
    unavailable instead of repeating one number per persistence.
    Activity is informational only and never gates A selection.
    """
    from fan_detector_sweep import load_runs, ema_magnitude, simulate_b_streaming
    import numpy as np
    if not raw_files:
        return {"persistence_ms": persist_ms, "replay": "unavailable-no-raw",
                "windows": 0, "cross": 0, "cross_rate": None}
    runs, order = load_runs(raw_files)
    windows, cross = 0, 0
    for run_id in order:
        run = runs[run_id]
        xyz = np.column_stack([run["ax"], run["ay"], run["az"]]).astype(float)
        mag = ema_magnitude(xyz)
        _, _, activity, step = simulate_b_streaming(
            mag, run["t_us"], on_g, off_g, persist_ms / 1000.0, confirm)
        windows += len(mag) // step
        cross += len(activity)
    rate = cross / max(windows, 1)
    return {"persistence_ms": persist_ms, "replay": "raw-streaming",
            "windows": windows, "cross": cross, "cross_rate": rate}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--off", nargs="*", default=[])
    ap.add_argument("--running", nargs="*", default=[])
    ap.add_argument("--stream", nargs="*", default=[])
    ap.add_argument("--truth", nargs="*", default=[],
                    help="one 'off,10;low,5;off,10' spec per --stream")
    ap.add_argument("--off-nmetrics", nargs="*", default=[],
                    help="informational B cross-rate context only")
    ap.add_argument("--raw", nargs="*", default=[],
                    help="raw capture CSVs for independent per-persistence B replay")
    ap.add_argument("--profile", default=None,
                    help="schema-2 profile: validated thresholds must match it exactly")
    ap.add_argument("--on-g", type=float, required=True)
    ap.add_argument("--off-g", type=float, required=True)
    ap.add_argument("--gate", type=float, default=0.09)
    ap.add_argument("--enters", nargs="*", type=int, default=[2, 3])
    ap.add_argument("--changes", nargs="*", type=int, default=[2, 3])
    ap.add_argument("--b-on-g", type=float, default=0.030)
    ap.add_argument("--b-off-g", type=float, default=0.015)
    ap.add_argument("--b-persist", nargs="*", type=int, default=[10, 25, 50])
    ap.add_argument("--lockout-s", type=float, default=0.0)
    ap.add_argument("--window-s", type=float, default=1.0,
                    help="seconds per monitor window; latencies scale by this")
    ap.add_argument("--max-start-s", type=float, default=10.0)
    ap.add_argument("--output", default=None)
    args = ap.parse_args()
    if not (args.off or args.running or args.stream):
        raise SystemExit("provide --off and/or --running and/or --stream")
    if len(args.truth) not in (0, len(args.stream)):
        raise SystemExit("need one --truth per --stream")

    profile_info = None
    if args.profile:
        import hashlib
        with open(args.profile, encoding="utf-8") as fh:
            profile = json.load(fh)
        with open(args.profile, "rb") as fh:
            sha = hashlib.sha256(fh.read()).hexdigest()
        pa = profile.get("settings", {}).get("a", {})
        mism = []
        for k, pv, cli in (("run_on_g", pa.get("run_on_g"), args.on_g),
                           ("run_off_g", pa.get("run_off_g"), args.off_g)):
            if pv is not None and abs(float(pv) - cli) > 1e-4:
                mism.append("%s profile=%s cli=%s" % (k, pv, cli))
        if mism:
            raise SystemExit("threshold mismatch, refusing to mix settings: "
                             + "; ".join(mism))
        profile_info = {"path": args.profile, "sha256": sha,
                        "thresholds": {"on_g": pa.get("run_on_g"),
                                       "off_g": pa.get("run_off_g")}}
    lockout_windows = int(round(args.lockout_s / args.window_s))

    table = []
    for enter in args.enters:
      for change in args.changes:
        for gate in (0.0, args.gate):
            row = {"enter": enter, "change": change, "gate": gate,
                   "lockout_s": args.lockout_s}
            if args.off:
                row["off"] = score_off(args.off, args.on_g, args.off_g,
                                       gate, enter, change, lockout_windows)
            if args.running:
                row["running"] = score_running(args.running, args.on_g, args.off_g,
                                               gate, enter, change, lockout_windows)
            for path, spec in zip(args.stream, args.truth):
                rows = read_metrics(path)
                row.setdefault("streams", []).append({
                    "file": os.path.basename(path),
                    **score_stream(rows, parse_truth(spec), args.on_g, args.off_g,
                                   gate, enter, change, lockout_windows)})
            worst_windows = max(
                [row.get("off", {}).get("worst_start_windows", 0),
                 row.get("running", {}).get("worst_start_windows", 0)] +
                [s.get("worst_latency_windows") or 0 for s in row.get("streams", [])])
            row["worst_start_windows"] = worst_windows
            row["worst_start_s"] = round(worst_windows * args.window_s, 3)
            row["pass"] = (
                row.get("off", {}).get("false_starts", 0) == 0 and
                row.get("running", {}).get("missed_starts", 0) == 0 and
                row.get("running", {}).get("false_stops", 0) == 0 and
                all(s["missed"] == 0 and s["false"] == 0
                    for s in row.get("streams", [])) and
                row["worst_start_s"] <= args.max_start_s)
            if args.lockout_s > 0:
                row["note"] = "lockout is analysis-only; needs firmware change"
            table.append(row)

    b_table = []
    for persist in args.b_persist:
        b_table.append(score_b_activity(args.off_nmetrics, args.raw,
                                        args.b_on_g, args.b_off_g, persist))

    payload = {"thresholds": {"on_g": args.on_g, "off_g": args.off_g,
                              "window_s": args.window_s},
               "profile": profile_info,
               "configs": table, "b_activity": b_table,
               "selected": next((r for r in table if r["pass"]), None)}
    rendered = json.dumps(payload, indent=2)
    if args.output:
        if os.path.exists(args.output):
            raise SystemExit("refusing to overwrite: " + args.output)
        with open(args.output, "w", encoding="utf-8") as fh:
            fh.write(rendered + "\n")
    for row in table:
        print("enter=%d change=%d gate=%.3f off_false=%s run_missed=%s run_stops=%s "
              "streams=%s worst=%ss %s" % (
            row["enter"], row["change"], row["gate"],
            row.get("off", {}).get("false_starts", "-"),
            row.get("running", {}).get("missed_starts", "-"),
            row.get("running", {}).get("false_stops", "-"),
            [(s["file"], s["missed"], s["false"]) for s in row.get("streams", [])],
            row["worst_start_s"], "PASS" if row["pass"] else "fail"))
    for b in b_table:
        print("B persist=%dms replay=%s cross=%s/%s rate=%s (activity-only)" % (
            b["persistence_ms"], b["replay"], b["cross"], b["windows"],
            ("%.3f" % b["cross_rate"]) if b["cross_rate"] is not None else "n/a"))
    print(rendered if args.output is None else "wrote " + args.output)
    raise SystemExit(0 if payload["selected"] else 1)


if __name__ == "__main__":
    main()
