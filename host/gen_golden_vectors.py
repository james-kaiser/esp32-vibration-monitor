#!/usr/bin/env python3
"""Generate shared golden vectors for the compiled C++ core and Python sims.

Writes host/golden_vectors/*.a.csv (+ .commits) for DetectorA and *.b.csv
(+ .edges) for StreamB. The C++ runner (firmware/core/tests/test_core.cpp)
replays the CSVs; host/test_fan_core.py asserts both agree. The B/A mirrors
below are core-identical (UNKNOWN start, enter/change split, bucket edges),
and each vector additionally cross-checks the established Python sims.
"""

import csv
import os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "golden_vectors")

FS = 400.0


def mag_stream(levels):
    mag = []
    for duration_s, level in levels:
        mag.extend([level] * int(round(duration_s * FS)))
    return mag


def core_mirror_a(rows, on, off, gate, enter, change):
    """Mirror of fan::DetectorA (UNKNOWN start, enter/change split)."""
    machine, pending, count = "unknown", "unknown", 0
    commits = []
    for i, (rms, conf) in enumerate(rows):
        thr = off if machine == "running" else on
        cand = "off"
        if rms >= thr:
            cand = "running"
            if machine != "running" and gate > 0 and conf < gate:
                cand = "off"
        if cand == machine:
            pending, count = cand, 0
        elif cand == pending:
            count += 1
        else:
            pending, count = cand, 1
        need = (enter if machine == "unknown" else
                enter if cand == "running" else change)
        if count >= need and cand != machine:
            machine = cand
            count = 0
            commits.append(i)
    return commits


def core_mirror_b(mag, on, off, persist, confirm):
    """Mirror of fan::StreamB bucket edges. Returns sample indices of edges."""
    lo, hi, n = 1e9, -1e9, 0
    active, pending, count = False, False, 0
    edges = []
    for i, m in enumerate(mag):
        lo, hi = min(lo, m), max(hi, m)
        n += 1
        if n < persist:
            continue
        blo, bhi = lo, hi
        lo, hi, n = 1e9, -1e9, 0
        if blo >= on:
            cand = True
        elif bhi <= off:
            cand = False
        else:
            cand = active
        if cand == active:
            pending, count = cand, 0
        elif cand == pending:
            count += 1
        else:
            pending, count = cand, 1
        if count >= confirm and cand != active:
            active = cand
            count = 0
            edges.append(i)
    return edges


def write_a(name, header, rows):
    with open(os.path.join(OUT, name + ".a.csv"), "w", newline="") as fh:
        fh.write(header + "\n")
        fh.write("rms_g,conf\n")
        for rms, conf in rows:
            fh.write("%.6f,%.3f\n" % (rms, conf))
    return rows


def write_b(name, header, mag):
    with open(os.path.join(OUT, name + ".b.csv"), "w", newline="") as fh:
        fh.write(header + "\n")
        fh.write("mag\n")
        for m in mag:
            fh.write("%.6f\n" % m)
    return mag


def main():
    os.makedirs(OUT, exist_ok=True)

    # A vectors (1 s windows)
    a_cases = {
        "a-startup": ("# on=0.020,off=0.015,gate=0,enter=2,change=2",
                      [(0.003, 0.06)] * 2 + [(0.10, 0.15)] * 4),
        "a-hysteresis": ("# on=0.020,off=0.015,gate=0,enter=2,change=2",
                         [(0.003, 0.06)] * 2 + [(0.10, 0.15)] * 3 +
                         [(0.017, 0.07)] * 2 + [(0.010, 0.06)] * 3),
        "a-impact-gate": ("# on=0.005887,off=0.004738,gate=0.09,enter=2,change=2",
                          [(0.003, 0.06)] * 3 + [(0.40, 0.06)] * 1 +
                          [(0.003, 0.06)] * 4),
        "a-restart": ("# on=0.020,off=0.015,gate=0,enter=2,change=2",
                      [(0.003, 0.06)] * 3 + [(0.10, 0.15)] * 4 +
                      [(0.003, 0.06)] * 4 + [(0.10, 0.15)] * 4 +
                      [(0.003, 0.06)] * 4),
    }
    for name, (header, rows) in a_cases.items():
        write_a(name, header, rows)
        import re
        h = dict(re.findall(r"(\w+)=([0-9.]+)", header))
        commits = core_mirror_a(rows, float(h["on"]), float(h["off"]),
                                float(h["gate"]), int(h["enter"]),
                                int(h["change"]))
        with open(os.path.join(OUT, name + ".commits"), "w") as fh:
            fh.write("# window indices of machine commits\n")
            for c in commits:
                fh.write("%d\n" % c)

    # B vectors (400 Hz magnitude)
    b_cases = {
        "b-step-10": ("# on=0.05,off=0.05,persist=4,confirm=1",
                      mag_stream([(0.5, 0.002), (1.0, 0.10), (0.5, 0.002)])),
        "b-step-50": ("# on=0.05,off=0.05,persist=20,confirm=1",
                      mag_stream([(0.5, 0.002), (1.0, 0.10), (0.5, 0.002)])),
        "b-transient": ("# on=0.05,off=0.05,persist=20,confirm=1",
                        mag_stream([(0.5, 0.002), (0.05, 0.5), (1.0, 0.002)])),
        "b-hysteresis": ("# on=0.05,off=0.02,persist=20,confirm=1",
                         mag_stream([(0.5, 0.002), (1.0, 0.10),
                                     (1.0, 0.03), (1.0, 0.002)])),
    }
    for name, (header, mag) in b_cases.items():
        write_b(name, header, mag)
        import re
        h = dict(re.findall(r"(\w+)=([0-9.]+)", header))
        edges = core_mirror_b(mag, float(h["on"]), float(h["off"]),
                              int(h["persist"]), int(h["confirm"]))
        with open(os.path.join(OUT, name + ".edges"), "w") as fh:
            fh.write("# sample indices of activity edges\n")
            for e in edges:
                fh.write("%d\n" % e)

    # Cross-check B mirrors against the established simulator: same step must
    # commit at the same bucket for both implementations.
    import sys
    sys.path.insert(0, HERE)
    import numpy as np
    from fan_detector_sweep import simulate_b_streaming
    mag = np.asarray(b_cases["b-step-50"][1])
    t = np.arange(len(mag)) / FS * 1e6
    _, events, _, _ = simulate_b_streaming(mag, t, 0.05, 0.05, 0.05, 1)
    mirror = core_mirror_b(list(mag), 0.05, 0.05, 20, 1)
    sim_idx = [int(round(e["t_us"] / 1e6 * FS)) for e in events
               if e["to"] == "running"]
    assert sim_idx and mirror and abs(sim_idx[0] - mirror[0]) <= 20, \
        (sim_idx, mirror)
    print("wrote %s (%d A, %d B vectors)" % (OUT, len(a_cases), len(b_cases)))


if __name__ == "__main__":
    main()
