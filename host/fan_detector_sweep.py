#!/usr/bin/env python3
"""Sweep an NCD-style threshold detector (B) against our RMS detector (A).

Both detectors consume the *same* recorded accelerometer stream (user-provided
raw captures), so their start/stop decisions and detection
latencies are directly comparable. This tool writes derived evidence only; raw
captures are never modified.

Detector A (existing approach)
    Per window of `rms_window_s`, compute RMS of the gravity-removed magnitude.
    Candidate ON when rms >= on_g; candidate OFF when rms <= off_g; otherwise
    hold. Require `confirm` consecutive identical candidates before committing a
    state change. Uses no FFT (only the OFF/RUNNING boundary is modelled here).

Detector B (NCD PR55-87 inspired)
    Per window of `persistence_s`, require the signal to stay above on_g for the
    whole window (min >= on_g) to count as activity, or below off_g for the whole
    window (max <= off_g) to count as quiet. Require `confirm` consecutive
    identical windows before committing. No RMS, no FFT, no velocity, no ML.

Ground truth is the labelled run state; `low` and `high` collapse to RUNNING.
Each capture run is one independent unit (whole-window runs, never samples).
"""

import argparse
import csv
import json
import os
from collections import defaultdict

import numpy as np

LSB_PER_G = 8192.0
THRESHOLDS_G = [0.008, 0.010, 0.015, 0.020, 0.030, 0.050, 0.100, 0.200, 0.320]
RMS_WINDOWS_S = [0.10, 0.25, 0.50, 1.00, 2.00]
PERSISTENCE_S = [0.01, 0.05, 0.10, 0.25, 0.50, 1.00, 2.00]
CONFIRMS = [1, 2, 3]
HYSTERESIS = {"same": 1.0, "half": 0.5, "three_quarter": 0.75}


def load_runs(paths):
    """Return {run_id: {state, mount_id, t_us, ax, ay, az}} for each run."""
    runs = {}
    meta = {}
    order = []
    for path in paths:
        with open(path, newline="", encoding="utf-8") as fh:
            for row in csv.DictReader(fh):
                run_id = row["run_id"]
                if run_id not in runs:
                    runs[run_id] = {"state": row["state"], "mount_id": row.get("mount_id", ""),
                                    "scenario": row.get("scenario") or row.get("campaign", ""),
                                    "t_us": [], "ax": [], "ay": [], "az": []}
                    order.append(run_id)
                    meta[run_id] = os.path.basename(path)
                runs[run_id]["t_us"].append(int(row["t_us"]))
                runs[run_id]["ax"].append(int(row["ax_raw"]))
                runs[run_id]["ay"].append(int(row["ay_raw"]))
                runs[run_id]["az"].append(int(row["az_raw"]))
    for run_id in runs:
        run = runs[run_id]
        run["t_us"] = np.asarray(run["t_us"], dtype=np.float64)
        xyz = np.column_stack([run["ax"], run["ay"], run["az"]]).astype(np.float64) / LSB_PER_G
        xyz -= xyz.mean(axis=0)
        run["mag"] = np.sqrt(np.sum(xyz * xyz, axis=1))
        run["source"] = meta[run_id]
    return runs, order


def _fs(t_us):
    dt = np.median(np.diff(t_us)) if len(t_us) > 1 else 1e4
    return 1e6 / dt if dt > 0 else 100.0


def _advance(state, candidate, pending_state, pending_count, confirm, t_end, events):
    """Commit `candidate` after `confirm` consecutive windows.

    Returns (state, pending_state, pending_count, events).
    """
    if candidate == state:
        return state, None, 0, events
    if candidate == pending_state:
        pending_count += 1
    else:
        pending_state = candidate
        pending_count = 1
    if pending_count >= confirm:
        events.append({"t_us": t_end, "from": state, "to": candidate})
        return candidate, None, 0, events
    return state, pending_state, pending_count, events


def simulate_a(mag, t_us, on_g, off_g, rms_window_s, confirm):
    """Windowed RMS detector (existing approach)."""
    fs = _fs(t_us)
    step = max(1, int(round(rms_window_s * fs)))
    state, pending_state, pending_count, events = "unknown", None, 0, []
    decisions = []
    for start in range(0, len(mag) - step + 1, step):
        seg = mag[start:start + step]
        rms = float(np.sqrt(np.mean(seg * seg)))
        if rms >= on_g:
            candidate = "running"
        elif rms <= off_g:
            candidate = "off"
        else:
            candidate = state if state != "unknown" else "off"
        state, pending_state, pending_count, events = _advance(
            state, candidate, pending_state, pending_count, confirm,
            float(t_us[start + step - 1]), events)
        decisions.append(state)
    return state, events, decisions, step


def simulate_b(mag, t_us, on_g, off_g, persistence_s, confirm):
    """NCD-style sustained-threshold detector with debounce."""
    fs = _fs(t_us)
    step = max(1, int(round(persistence_s * fs)))
    state, pending_state, pending_count, events = "unknown", None, 0, []
    decisions = []
    for start in range(0, len(mag) - step + 1, step):
        seg = mag[start:start + step]
        if float(np.min(seg)) >= on_g:
            candidate = "running"
        elif float(np.max(seg)) <= off_g:
            candidate = "off"
        else:
            candidate = state if state != "unknown" else "off"
        state, pending_state, pending_count, events = _advance(
            state, candidate, pending_state, pending_count, confirm,
            float(t_us[start + step - 1]), events)
        decisions.append(state)
    return state, events, decisions, step


def simulate_b_streaming(mag, t_us, on_g, off_g, persistence_s, confirm):
    """Streaming Detector B mirror of firmware v5 updateStreamB bucket path.

    Same min/max-per-persistence-bucket + confirm rule as simulate_b, but
    evaluated per completed bucket with event latency stamped from the bucket's
    last sample time (live notification), not from a later 1 s window analysis.
    Operates on gravity-removed magnitude; for raw xyz the firmware first
    applies a causal per-axis EMA (alpha=1/128) -- see ema_magnitude() -- never
    a future full-window mean.
    """
    fs = _fs(t_us)
    step = max(1, int(round(persistence_s * fs)))
    state, pending_state, pending_count, events = "unknown", None, 0, []
    activity = []
    for start in range(0, len(mag) - step + 1, step):
        seg = mag[start:start + step]
        if float(np.min(seg)) >= on_g:
            candidate = "running"
        elif float(np.max(seg)) <= off_g:
            candidate = "off"
        else:
            candidate = state if state != "unknown" else "off"
        prev = state
        state, pending_state, pending_count, events = _advance(
            state, candidate, pending_state, pending_count, confirm,
            float(t_us[start + step - 1]), events)
        if prev != "running" and state == "running" and prev != "unknown":
            activity.append({"t_us": float(t_us[start + step - 1]), "type": "activity"})
        elif prev == "unknown" and state == "running":
            activity.append({"t_us": float(t_us[start + step - 1]), "type": "activity"})
    return state, events, activity, step


def ema_magnitude(xyz_raw, alpha=1.0 / 128.0, lsb_per_g=8192.0):
    """Causal DC/gravity removal mirror of firmware streaming B.

    xyz_raw: (N,3) int/float raw counts. Returns magnitude array where each
    sample uses only past data via per-axis EMA, matching updateStreamB.
    """
    xyz = np.asarray(xyz_raw, dtype=float)
    dc = xyz[0].copy()
    out = np.empty(len(xyz))
    for i in range(len(xyz)):
        if i > 0:
            dc = dc + (xyz[i] - dc) * alpha
        else:
            dc = xyz[i].copy()
            out[i] = 0.0
            continue
        diff = (xyz[i] - dc) / lsb_per_g
        out[i] = float(np.sqrt(np.sum(diff * diff)))
    return out


def score_run(events, decisions, step, label, t_us, confirm):
    """Return per-run detection metrics for one detector result."""
    truth = "off" if label == "off" else "running"
    transitions = [e for e in events if e["from"] != "unknown" or e["to"] == "running"]
    first_on = next((e["t_us"] for e in events if e["to"] == "running"), None)
    first_off = next((e["t_us"] for e in events if e["to"] == "off" and e["from"] == "running"), None)
    # Window-level accuracy needs a decision stream aligned to the run; the
    # detector starts UNKNOWN for the first `confirm` windows, so compare only
    # windows after acquisition has settled.
    settled = [d for d in decisions if d != "unknown"]
    correct = sum(1 for d in settled if d == truth)
    result = {
        "truth": truth,
        "ever_running": first_on is not None,
        "start_latency_s": (first_on - t_us[0]) / 1e6 if first_on is not None else None,
        "false_stop": first_off is not None,
        "stop_latency_s": (first_off - t_us[0]) / 1e6 if first_off is not None else None,
        "windows": len(settled),
        "correct_windows": correct,
        "state_transitions": len([e for e in transitions]),
    }
    if truth == "off":
        result["false_start"] = first_on is not None
        result["missed_start"] = False
        result["missed_stop"] = False
    else:
        result["false_start"] = False
        result["missed_start"] = first_on is None
        result["missed_stop"] = False
        result["false_stop"] = first_off is not None
    return result


def evaluate(runs, order, detector, on_g, off_g, window_s, confirm):
    per_run = []
    for run_id in order:
        run = runs[run_id]
        if detector == "A":
            state, events, decisions, step = simulate_a(
                run["mag"], run["t_us"], on_g, off_g, window_s, confirm)
        else:
            state, events, decisions, step = simulate_b(
                run["mag"], run["t_us"], on_g, off_g, window_s, confirm)
        row = {"run_id": run_id, "label": run["state"], "mount_id": run["mount_id"],
               "source": run["source"]}
        row.update(score_run(events, decisions, step, run["state"], run["t_us"], confirm))
        per_run.append(row)
    off = [r for r in per_run if r["truth"] == "off"]
    running = [r for r in per_run if r["truth"] == "running"]
    latencies = [r["start_latency_s"] for r in running if r["start_latency_s"] is not None]
    total_windows = sum(r["windows"] for r in per_run)
    total_correct = sum(r["correct_windows"] for r in per_run)
    summary = {
        "detector": detector,
        "on_g": on_g,
        "off_g": round(off_g, 6),
        "window_s": window_s,
        "confirm": confirm,
        "off_runs": len(off),
        "running_runs": len(running),
        "false_starts": sum(1 for r in off if r["false_start"]),
        "false_start_rate": (sum(1 for r in off if r["false_start"]) / len(off)) if off else None,
        "missed_starts": sum(1 for r in running if r["missed_start"]),
        "missed_start_rate": (sum(1 for r in running if r["missed_start"]) / len(running)) if running else None,
        "false_stops": sum(1 for r in running if r["false_stop"]),
        "false_stop_rate": (sum(1 for r in running if r["false_stop"]) / len(running)) if running else None,
        "start_latency_median_s": float(np.median(latencies)) if latencies else None,
        "start_latency_worst_s": float(np.max(latencies)) if latencies else None,
        "window_accuracy": (total_correct / total_windows) if total_windows else None,
    }
    return summary, per_run


def grid(detector):
    windows = RMS_WINDOWS_S if detector == "A" else PERSISTENCE_S
    for on_g in THRESHOLDS_G:
        for window_s in windows:
            for confirm in CONFIRMS:
                for name, ratio in HYSTERESIS.items():
                    yield on_g, on_g * ratio, window_s, confirm, name


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw", nargs="+", required=True,
                        help="preserved raw capture CSV(s) to sweep")
    parser.add_argument("--campaign", required=True, help="output campaign label")
    parser.add_argument("--outdir", default=os.path.join(os.path.dirname(__file__), "..", "logs"))
    parser.add_argument("--include-runs", nargs="*", default=None,
                        help="restrict to these run_ids")
    args = parser.parse_args()

    csv_path = os.path.join(args.outdir, "fan-%s-sweep.csv" % args.campaign)
    json_path = os.path.join(args.outdir, "fan-%s-sweep.json" % args.campaign)
    for path in (csv_path, json_path):
        if os.path.exists(path):
            raise SystemExit("refusing to overwrite: " + path)

    runs, order = load_runs(args.raw)
    if args.include_runs:
        allowed = set(args.include_runs)
        order = [r for r in order if r in allowed]
    rows = []
    for detector in ("A", "B"):
        for on_g, off_g, window_s, confirm, hyst in grid(detector):
            summary, _ = evaluate(runs, order, detector, on_g, off_g, window_s, confirm)
            summary["hysteresis"] = hyst
            rows.append(summary)

    fields = ["detector", "on_g", "off_g", "hysteresis", "window_s", "confirm",
              "off_runs", "running_runs", "false_starts", "false_start_rate",
              "missed_starts", "missed_start_rate", "false_stops", "false_stop_rate",
              "start_latency_median_s", "start_latency_worst_s", "window_accuracy"]
    with open(csv_path, "x", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

    def passes(rate):
        # None means the dataset has no runs of that class, so the rate is not
        # evidence of failure; treat it as an acceptable (unevaluated) zero.
        return rate is None or rate == 0.0

    def ranked(det):
        candidates = [r for r in rows if r["detector"] == det
                      and passes(r["false_start_rate"]) and passes(r["missed_start_rate"])]
        candidates.sort(key=lambda r: ((r["false_stop_rate"] or 0.0),
                                       (r["start_latency_median_s"] or 0.0)))
        return candidates[:5]

    payload = {
        "campaign": args.campaign,
        "raw": [os.path.basename(p) for p in args.raw],
        "runs": len(order),
        "configs": len(rows),
        "clean_configs": {"A": ranked("A"), "B": ranked("B")},
    }
    with open(json_path, "x", encoding="utf-8") as fh:
        json.dump(payload, fh, indent=2)
        fh.write("\n")
    print(json.dumps({k: v for k, v in payload.items() if k != "clean_configs"}, indent=2))
    def fmt(value, spec="%.3f"):
        return "n/a" if value is None else spec % value

    for det in ("A", "B"):
        print("\n== Detector %s: no false-start and no missed-start configs (best latency) ==" % det)
        for row in payload["clean_configs"][det]:
            print("  thr=%.3f off=%.3f hyst=%-13s win=%.2fs confirm=%d  "
                  "false_start=%s missed_start=%s false_stop=%s lat_med=%s acc=%s"
                  % (row["on_g"], row["off_g"], row["hysteresis"], row["window_s"], row["confirm"],
                     fmt(row["false_start_rate"]), fmt(row["missed_start_rate"]),
                     fmt(row["false_stop_rate"]), fmt(row["start_latency_median_s"]),
                     fmt(row["window_accuracy"], "%.4f")))


if __name__ == "__main__":
    main()
