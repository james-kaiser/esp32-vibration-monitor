#!/usr/bin/env python3
"""Phase 5 dual-detector profile checker (offline, console app).

Validates a versioned commissioning profile against preserved evidence:
- required identity/sensor/firmware fields present;
- A thresholds reproduce from OFF/RUNNING METRIC csvs (rms_g);
- B cross/release reproduce from OFF/RUNNING NMETRIC csvs (activity_peak_g);
- handling NMETRIC cross rate below limit;
- mount_id consistent; evidence files exist; 320 mg never a default.

Usage:
  python3 host/fan_profile_check.py --profile logs/fan-<m>-profile.json \\
    --off-metrics logs/fan-<m>-off-monitor-metrics.csv \\
    --running-metrics logs/fan-<m>-run-monitor-metrics.csv \\
    --off-nmetrics logs/fan-<m>-off-monitor-nmetrics.csv \\
    --running-nmetrics logs/fan-<m>-run-monitor-nmetrics.csv \\
    --handling-nmetrics logs/fan-<m>-handling-monitor-nmetrics.csv \\
    --mount-id fan-m2 [--cfg "CFG2 detector=both ..."] [--output out.json]
"""

import argparse
import csv
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from fan_fit_config import fit_run_thresholds

SCHEMA = 2
BANNED_G = 0.320
TOL = 1e-6


def read_col(path, col):
    with open(path, newline="", encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        raise SystemExit("no rows in " + path)
    if col not in rows[0]:
        raise SystemExit("column %s missing in %s" % (col, path))
    return [float(r[col]) for r in rows], rows


def check_profile(profile, args):
    results = []
    ok_all = True

    def rec(name, ok, detail=""):
        nonlocal ok_all
        results.append({"check": name, "pass": bool(ok), "detail": detail})
        if not ok:
            ok_all = False

    # 1. schema + identity
    rec("schema", profile.get("schema") == SCHEMA,
        "got %r want %d" % (profile.get("schema"), SCHEMA))
    ident = profile.get("identity", {})
    for key in ("device_id", "asset_id", "mount_id", "session_id"):
        rec("identity." + key, bool(ident.get(key)), str(ident.get(key, "")))
    if args.mount_id:
        rec("mount.match", ident.get("mount_id") == args.mount_id,
            "profile=%s cli=%s" % (ident.get("mount_id"), args.mount_id))
    sensor = profile.get("sensor", {})
    rec("sensor.range_g", sensor.get("range_g") == 4, str(sensor.get("range_g")))
    rec("sensor.rate_hz", sensor.get("rate_hz") == 400, str(sensor.get("rate_hz")))
    rec("firmware.fingerprint", bool(profile.get("firmware", {}).get("fingerprint")),
        str(profile.get("firmware", {}).get("fingerprint", "")))
    rec("created_at", bool(profile.get("created_at")), str(profile.get("created_at", "")))

    settings = profile.get("settings", {})
    a = settings.get("a", settings)  # tolerate flat legacy {run_on_g,...}
    b = settings.get("b", {})
    if not b and "ncd_on_g" in settings:
        b = {"on_g": settings["ncd_on_g"], "off_g": settings.get("ncd_off_g"),
             "persistence_ms": settings.get("ncd_persistence_ms"),
             "confirm": settings.get("ncd_confirm")}
    rec("settings.a.present", "run_on_g" in a and "run_off_g" in a, json.dumps(a)[:120])
    rec("settings.b.present", all(k in b for k in ("on_g", "off_g", "persistence_ms", "confirm")),
        json.dumps(b)[:160])

    # 2. 320 mg guard on every threshold-like value
    def near_banned(v):
        try:
            return abs(float(v) - BANNED_G) < 0.005
        except (TypeError, ValueError):
            return False

    def walk(o, path=""):
        hits = []
        if isinstance(o, dict):
            for k, v in o.items():
                hits += walk(v, path + "." + k)
        elif isinstance(o, (list, tuple)):
            for i, v in enumerate(o):
                hits += walk(v, "%s[%d]" % (path, i))
        elif isinstance(o, (int, float)) and near_banned(o):
            hits.append(path)
        return hits

    banned = [h for h in walk(settings) if "hz" not in h.lower()]
    rec("no-320mg-default", not banned, "hits=%s" % banned)

    # 3. A: reproduce fit from evidence metrics
    try:
        off_rms, off_rows = read_col(args.off_metrics, "rms_g")
        run_rms, run_rows = read_col(args.running_metrics, "rms_g")
        fit = fit_run_thresholds(off_rms, run_rms, args.min_gap_g, args.min_ratio)
        rec("a.fit_ok", fit.get("ok", False), fit.get("reason", "ok"))
        if fit.get("ok"):
            for key, fkey in (("run_on_g", "run_on_g"), ("run_off_g", "run_off_g")):
                pv = a.get(key)
                rec("a.%s.matches_evidence" % key,
                    pv is not None and abs(float(pv) - fit[fkey]) < 1e-4,
                    "profile=%s fitted=%.6f gap=%.6f ratio=%.3f" %
                    (pv, fit[fkey], fit["rms_gap_g"], fit["running_off_ratio"]))
            rec("a.confirm_2_or_3", a.get("change_windows", 2) in (2, 3),
                "change_windows=%s (5-window policy unvalidated)" % a.get("change_windows"))
            rec("a.enter_2_or_3", a.get("enter_windows", 2) in (2, 3),
                "enter_windows=%s (asymmetric debounce unvalidated above 3)" % a.get("enter_windows"))
            mids = {r.get("mount_id", "") for r in off_rows + run_rows}
            rec("a.evidence_mount", len(mids) == 1 and (not args.mount_id or mids == {args.mount_id}),
                "mounts=%s" % sorted(mids))
    except SystemExit as exc:
        rec("a.evidence_readable", False, str(exc))

    # 4. B: OFF peaks quiet, RUNNING peaks active, release reachable,
    # distributions non-overlapping with margin, handling cross rate low
    try:
        off_p, _ = read_col(args.off_nmetrics, "activity_peak_g")
        run_p, _ = read_col(args.running_nmetrics, "activity_peak_g")
        on, off = float(b["on_g"]), float(b["off_g"])
        rec("b.hysteresis_order", off < on, "off=%s on=%s" % (off, on))
        rec("b.off_quiet", max(off_p) < on,
            "off_peak_max=%.5f on=%.5f" % (max(off_p), on))
        rec("b.running_active", min(run_p) >= on,
            "run_peak_min=%.5f on=%.5f" % (min(run_p), on))
        rec("b.release_reachable", max(off_p) <= off,
            "off_peak_max=%.5f release=%.5f" % (max(off_p), off))
        rec("b.no_overlap", max(off_p) < min(run_p),
            "off_max=%.5f run_min=%.5f" % (max(off_p), min(run_p)))
        margin = min(run_p) / max(max(off_p), 1e-9)
        rec("b.margin", margin >= args.min_b_margin_ratio,
            "run_min/off_max=%.3f limit=%.3f" % (margin, args.min_b_margin_ratio))
        if args.handling_nmetrics:
            h_p, _ = read_col(args.handling_nmetrics, "activity_peak_g")
            cross = sum(1 for v in h_p if v >= on) / len(h_p)
            rec("b.handling_cross_rate", cross <= args.max_handling_cross,
                "cross=%.4f limit=%.4f n=%d" % (cross, args.max_handling_cross, len(h_p)))
    except (SystemExit, KeyError, TypeError, ValueError) as exc:
        rec("b.evidence_readable", False, str(exc))

    # 5. evidence files exist
    for key in ("evidence",):
        ev = profile.get(key, [])
        missing = [p for p in ev if not os.path.exists(
            p if os.path.isabs(p) else os.path.join(os.path.dirname(HERE), p))]
        rec("evidence.exist", not missing, "missing=%s" % missing)

    # 6. optional firmware CFG fingerprint check (keys are plain field names)
    if args.cfg:
        import re
        patterns = {"run_on_g": r"run_on_g=([0-9.]+)",
                    "run_off_g": r"run_off_g=([0-9.]+)",
                    "ncd_on_g": r"ncd_on_g=([0-9.]+)",
                    "ncd_off_g": r"ncd_off_g=([0-9.]+)",
                    "ncd_persistence_ms": r"ncd_persistence_ms=(\d+)",
                    "ncd_confirm": r"ncd_confirm=(\d+)",
                    "enter_windows": r"enter_windows=(\d+)",
                    "change_windows": r"change_windows=(\d+)",
                    "frequency_confidence": r"frequency_confidence=([0-9.]+)"}
        m = {}
        for key, token in patterns.items():
            hit = re.search(token, args.cfg)
            if hit:
                m[key] = hit.group(1)
        mism = []
        pairs = [("run_on_g", a.get("run_on_g")), ("run_off_g", a.get("run_off_g")),
                 ("ncd_on_g", b.get("on_g")), ("ncd_off_g", b.get("off_g")),
                 ("ncd_persistence_ms", b.get("persistence_ms")),
                 ("ncd_confirm", b.get("confirm")),
                 ("enter_windows", a.get("enter_windows")),
                 ("change_windows", a.get("change_windows"))]
        for k, pv in pairs:
            if k in m and pv is not None and abs(float(m[k]) - float(pv)) > 1e-4:
                mism.append("%s cfg=%s profile=%s" % (k, m[k], pv))
        if not m:
            mism.append("no recognizable fields in --cfg string")
        rec("firmware.apply_matches", not mism, "; ".join(mism) or "thresholds match")

    return ok_all, results


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--profile", required=True)
    ap.add_argument("--off-metrics", required=True)
    ap.add_argument("--running-metrics", required=True)
    ap.add_argument("--off-nmetrics", required=True)
    ap.add_argument("--running-nmetrics", required=True)
    ap.add_argument("--handling-nmetrics", default=None)
    ap.add_argument("--mount-id", default=None)
    ap.add_argument("--cfg", default=None, help="firmware CFG/CFG2 line for apply check")
    ap.add_argument("--min-gap-g", type=float, default=0.005)
    ap.add_argument("--min-ratio", type=float, default=2.0)
    ap.add_argument("--min-b-margin-ratio", type=float, default=1.25,
                    help="minimum RUNNING-min / OFF-max peak ratio for B")
    ap.add_argument("--max-handling-cross", type=float, default=0.01)
    ap.add_argument("--output", default=None)
    args = ap.parse_args()

    with open(args.profile, encoding="utf-8") as fh:
        profile = json.load(fh)
    import hashlib
    with open(args.profile, "rb") as fh:
        profile_sha256 = hashlib.sha256(fh.read()).hexdigest()
    ok_all, results = check_profile(profile, args)
    payload = {"profile": args.profile, "profile_sha256": profile_sha256,
               "pass": ok_all, "checks": results}
    rendered = json.dumps(payload, indent=2)
    if args.output:
        if os.path.exists(args.output):
            raise SystemExit("refusing to overwrite: " + args.output)
        with open(args.output, "w", encoding="utf-8") as fh:
            fh.write(rendered + "\n")
    print(rendered)
    raise SystemExit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
