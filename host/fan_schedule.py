#!/usr/bin/env python3
"""Freeze and inspect the balanced Phase-1 discovery schedule."""

import argparse
import csv
import json
import os
import random

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(ROOT, "config.json")
LOGS = os.path.join(ROOT, "logs")


def schedule(config):
    # Randomized but constrained: adjacent blocks may not have the same state,
    # otherwise the second block would not be an independent restart.
    rng = random.Random(config["discovery_schedule_seed"])
    base = [
        state
        for state in config["states"]
        for _ in range(config["discovery_blocks_per_state"])
    ]
    for _ in range(10000):
        states = base[:]
        rng.shuffle(states)
        if all(a != b for a, b in zip(states, states[1:])):
            break
    else:
        raise RuntimeError("could not generate non-adjacent block schedule")
    rows = []
    capture_order = 0
    for block_order, state in enumerate(states, 1):
        block_id = "b%02d-%s" % (block_order, state)
        for window in range(1, config["windows_per_block"] + 1):
            capture_order += 1
            rows.append({
                "order": capture_order,
                "block_order": block_order,
                "block_id": block_id,
                "window": window,
                "state": state,
                "run_id": "%s-w%02d" % (block_id, window),
            })
    return rows


def paths(campaign):
    return (
        os.path.join(LOGS, "fan-%s-schedule.csv" % campaign),
        os.path.join(LOGS, "fan-%s-runs.csv" % campaign),
    )


def completed(run_path):
    if not os.path.exists(run_path):
        return set()
    with open(run_path, newline="", encoding="utf-8") as fh:
        return {row["run_id"] for row in csv.DictReader(fh)}


def init(args):
    with open(CONFIG, encoding="utf-8") as fh:
        config = json.load(fh)
    schedule_path, _ = paths(args.campaign)
    os.makedirs(LOGS, exist_ok=True)
    with open(schedule_path, "x", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(
            fh,
            fieldnames=["order", "block_order", "block_id", "window", "state", "run_id"],
        )
        writer.writeheader()
        writer.writerows(schedule(config))
    print(schedule_path)


def next_run(args):
    schedule_path, run_path = paths(args.campaign)
    done = completed(run_path)
    with open(schedule_path, newline="", encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    for row in rows:
        if row["run_id"] not in done:
            print(json.dumps({**row, "done": len(done), "remaining": len(rows) - len(done)}))
            return
    print(json.dumps({"done": len(rows), "remaining": 0}))


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(required=True)
    create = sub.add_parser("init")
    create.add_argument("--campaign", required=True)
    create.set_defaults(func=init)
    nxt = sub.add_parser("next")
    nxt.add_argument("--campaign", required=True)
    nxt.set_defaults(func=next_run)
    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
