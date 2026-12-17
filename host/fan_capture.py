#!/usr/bin/env python3
"""Raw, append-only capture tool for autoresearch-fan Phase 1.

It deliberately does not fit a classifier. It captures one labelled *run* at a
time so later scoring cannot accidentally split samples from one run across
training and test folds.
"""

import argparse
import csv
import hashlib
import json
import math
import os
import sys
import time

import serial
from serial.tools import list_ports

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_PATH = os.path.join(HERE, "config.json")
LOGS = os.path.join(HERE, "logs")
FIRMWARE_PATH = os.path.join(HERE, "firmware", "fan_node_esp32", "fan_node_esp32.ino")


def load_config():
    with open(CONFIG_PATH, encoding="utf-8") as fh:
        return json.load(fh)


def fingerprint(config):
    digest = hashlib.sha256()
    digest.update(json.dumps(config, sort_keys=True).encode())
    with open(FIRMWARE_PATH, "rb") as fh:
        digest.update(fh.read())
    return digest.hexdigest()[:12]


class Device:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=2)
        time.sleep(1.5)  # ESP32 auto-reset after serial open
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()

    def command(self, command, expected, timeout=6):
        self.ser.write((command + "\n").encode())
        self.ser.flush()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = self.ser.readline().decode("utf-8", "replace").strip()
            if not line:
                continue
            if line.startswith("ERR"):
                raise RuntimeError(line)
            if line.startswith(expected):
                return line
        raise TimeoutError("no %r response to %r" % (expected, command))

    def capture(self, hz, seconds):
        result = self.command("C %d %d" % (hz, seconds), "CAPTURED",
                              timeout=seconds + 8)
        _, count, elapsed_us, requested_hz = result.split()
        self.ser.write(b"D\n")
        self.ser.flush()
        begin = self._read_prefix("BEGIN", 6)
        _, expected_count, dump_elapsed_us, dump_hz = begin.split()
        rows = []
        deadline = time.monotonic() + max(15, int(expected_count) / 100)
        while time.monotonic() < deadline:
            line = self.ser.readline().decode("utf-8", "replace").strip()
            if not line:
                continue
            if line == "END":
                break
            parts = line.split()
            if len(parts) != 5 or parts[0] != "S":
                raise RuntimeError("bad sample line: %r" % line)
            rows.append(tuple(map(int, parts[1:])))
        else:
            raise TimeoutError("sample dump did not end")
        if len(rows) != int(expected_count) or int(count) != len(rows):
            raise RuntimeError("sample count mismatch: device=%s dump=%d" %
                               (expected_count, len(rows)))
        return rows, int(dump_elapsed_us), int(dump_hz)

    def _read_prefix(self, prefix, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = self.ser.readline().decode("utf-8", "replace").strip()
            if line.startswith("ERR"):
                raise RuntimeError(line)
            if line.startswith(prefix):
                return line
        raise TimeoutError("no %r response" % prefix)


def features(rows, elapsed_us):
    # +/-4 g on MPU6050 is 8192 LSB/g. Remove each axis DC component so gravity
    # and mounting orientation do not dominate the vibration summary.
    axes = list(zip(*[(x, y, z) for _, x, y, z in rows]))
    centered = []
    for axis in axes:
        avg = sum(axis) / len(axis)
        centered.append([v - avg for v in axis])
    magnitudes = [math.sqrt(centered[0][i] ** 2 + centered[1][i] ** 2 +
                            centered[2][i] ** 2) / 8192.0
                  for i in range(len(rows))]
    rms = math.sqrt(sum(v * v for v in magnitudes) / len(magnitudes))
    mean_mag = sum(magnitudes) / len(magnitudes)
    std = math.sqrt(sum((v - mean_mag) ** 2 for v in magnitudes) / len(magnitudes))
    peak = max(magnitudes)
    clipped = sum(1 for _, x, y, z in rows if max(abs(x), abs(y), abs(z)) >= 32760)
    return {
        "samples": len(rows),
        "elapsed_us": elapsed_us,
        "actual_sample_hz": len(rows) * 1_000_000.0 / elapsed_us,
        "rms_g": rms,
        "std_g": std,
        "peak_g": peak,
        "crest_factor": peak / rms if rms else 0.0,
        "clipped_fraction": clipped / len(rows),
    }


def append_rows(path, fieldnames, rows):
    exists = os.path.exists(path)
    with open(path, "a", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        if not exists:
            writer.writeheader()
        writer.writerows(rows)


def cmd_ports(_args):
    for port in list_ports.comports():
        print("%s\t%s" % (port.device, port.description))


def cmd_validate(args):
    config = load_config()
    dev = Device(args.port, config["serial_baud"])
    try:
        print(dev.command("I", "INFO"))
    finally:
        dev.close()


def cmd_capture(args):
    config = load_config()
    if args.state not in config["states"]:
        raise SystemExit("state must be one of: %s" % ", ".join(config["states"]))
    os.makedirs(LOGS, exist_ok=True)
    fp = fingerprint(config)
    dev = Device(args.port, config["serial_baud"])
    try:
        info = dev.command("I", "INFO")
        if "mpu6050=ok" not in info:
            raise RuntimeError("MPU6050 did not identify: " + info)
        rows, elapsed_us, requested_hz = dev.capture(config["nominal_sample_hz"],
                                                      config["window_seconds"])
    finally:
        dev.close()

    captured_at = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
    common = {
        "captured_at": captured_at,
        "campaign": args.campaign,
        "fingerprint": fp,
        "state": args.state,
        "run_id": args.run_id,
        "mount_id": args.mount_id,
        "session": args.session,
        "requested_hz": requested_hz,
        "device_info": info,
    }
    raw_path = os.path.join(LOGS, "fan-%s-raw.csv" % args.campaign)
    raw_fields = list(common) + ["t_us", "ax_raw", "ay_raw", "az_raw"]
    append_rows(raw_path, raw_fields, [dict(common, t_us=t, ax_raw=ax, ay_raw=ay, az_raw=az)
                                       for t, ax, ay, az in rows])

    summary = features(rows, elapsed_us)
    summary_path = os.path.join(LOGS, "fan-%s-runs.csv" % args.campaign)
    append_rows(summary_path, list(common) + list(summary), [dict(common, **summary)])
    print(json.dumps({"raw": raw_path, "summary": summary_path, **summary}, indent=2))


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    subs = p.add_subparsers(required=True)
    ports = subs.add_parser("ports", help="list serial devices")
    ports.set_defaults(func=cmd_ports)
    validate = subs.add_parser("validate", help="verify ESP32 and MPU6050")
    validate.add_argument("--port", required=True)
    validate.set_defaults(func=cmd_validate)
    capture = subs.add_parser("capture", help="capture one labelled run")
    capture.add_argument("--port", required=True)
    capture.add_argument("--campaign", required=True)
    capture.add_argument("--state", required=True)
    capture.add_argument("--run-id", required=True)
    capture.add_argument("--mount-id", required=True)
    capture.add_argument("--session", required=True)
    capture.set_defaults(func=cmd_capture)
    return p


if __name__ == "__main__":
    args = parser().parse_args()
    args.func(args)
