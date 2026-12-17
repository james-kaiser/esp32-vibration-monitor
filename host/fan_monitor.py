#!/usr/bin/env python3
"""Configure and persist autonomous fan-node metrics, events, and host alerts.

Beyond persisting metrics/events, the logger watches for the device going
silent, watches for reboots reported by the node, and can reconnect after a
serial disconnect without losing queued events.
"""

import argparse
import csv
import json
import os
import re
import time

import serial

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.path.join(ROOT, "logs")

RUNNING = {"low", "high"}
STALE_SECONDS = 5.0
RECONNECT_ATTEMPTS = 10
RECONNECT_WAIT_SECONDS = 3.0


def append(path, fields, row):
    exists = os.path.exists(path)
    with open(path, "a", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=fields)
        if not exists:
            writer.writeheader()
        writer.writerow(row)


def existing_event_ids(path):
    if not os.path.exists(path):
        return set()
    with open(path, newline="", encoding="utf-8") as fh:
        return {(row.get("boot_id", ""), row.get("event_id", ""))
                for row in csv.DictReader(fh)}


def parse_event(line):
    parts = line.split()
    if len(parts) == 10:
        offset = 4
    elif len(parts) == 9:
        offset = 3
    else:
        return None
    return {"reason": parts[offset + 2], "to_state": parts[offset + 1].lower(),
            "from_state": parts[offset].lower()}


def event_reader(monitor, events, stop):
    """Append live EVENT records with host arrival times until stop is set."""
    while not stop.is_set():
        try:
            line = monitor.readline()
        except Exception:
            return
        if not line or line.startswith("METRIC") or line.startswith("NMETRIC"):
            continue
        parsed = parse_event(line)
        if parsed:
            parsed["arrival_monotonic"] = time.monotonic()
            parsed["received_at"] = time.strftime(
                "%Y-%m-%dT%H:%M:%SZ", time.gmtime())
            events.append(parsed)


class Monitor:
    def __init__(self, port, baud=460800, timeout=2):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.serial = serial.Serial(port, baud, timeout=timeout)
        time.sleep(1.5)
        self.serial.reset_input_buffer()

    def close(self):
        try:
            self.serial.close()
        except Exception:
            pass

    def write(self, text):
        self.serial.write((text + "\n").encode())
        self.serial.flush()

    def readline(self):
        return self.serial.readline().decode("utf-8", "replace").strip()

    def command(self, text, prefix, timeout=5):
        self.write(text)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = self.readline()
            if line.startswith("ERR"):
                raise RuntimeError(line)
            if line.startswith(prefix):
                return line
        raise TimeoutError("no %s response" % prefix)


def configure(args):
    monitor = Monitor(args.port)
    try:
        command = "SET %.6f %.6f %.3f %.3f %d %d" % (
            args.run_on_g, args.run_off_g, args.low_high_hz,
            args.frequency_hysteresis_hz, args.enter_windows,
            args.change_windows)
        print(monitor.command(command, "CFG"))
        print(monitor.command("SETFREQ %.3f" % args.frequency_confidence, "CFG"))
        print(monitor.command("SETMODE %d" % args.detector_mode, "CFG"))
        print(monitor.command("SETNCD %.6f %.6f %d %d" % (
            args.ncd_on_g, args.ncd_off_g, args.ncd_persistence_ms,
            args.ncd_confirm), "CFG"))
        print(monitor.command("SETLIMITS %d %d" % (
            args.short_run_seconds, args.long_run_seconds), "CFG"))
        print(monitor.command("SETPERIODIC %d" % args.periodic_seconds, "CFG"))
        if args.save:
            print(monitor.command("SAVE", "OK SAVED"))
        if args.autostart:
            print(monitor.command("AUTOSTART ON", "OK AUTOSTART ON"))
    finally:
        monitor.close()


def run(args):
    os.makedirs(LOGS, exist_ok=True)
    metrics_path = os.path.join(LOGS, "fan-%s-monitor-metrics.csv" % args.campaign)
    events_path = os.path.join(LOGS, "fan-%s-monitor-events.csv" % args.campaign)
    alerts_path = os.path.join(LOGS, "fan-%s-monitor-alerts.csv" % args.campaign)
    nmetrics_path = os.path.join(LOGS, "fan-%s-monitor-nmetrics.csv" % args.campaign)
    monitor = Monitor(args.port)

    common = {"campaign": args.campaign, "mount_id": args.mount_id,
              "session": args.session}
    metric_fields = list(common) + ["received_at", "sequence", "uptime_ms",
        "boot_id", "rms_g", "dominant_hz", "freq_confidence", "candidate",
        "stable", "pending_windows"]
    nmetric_fields = list(common) + ["received_at", "sequence", "uptime_ms",
        "boot_id", "activity_peak_g", "ncd_candidate", "ncd_stable", "ncd_pending"]
    event_fields = list(common) + ["received_at", "event_id", "boot_id", "uptime_ms",
        "from_state", "to_state", "reason", "rms_g", "dominant_hz", "health", "queued"]
    alert_fields = list(common) + ["at", "type", "detail"]
    seen_events = existing_event_ids(events_path)
    stats = {"boot_id": None}
    watchdog = {"last_data": time.monotonic(), "stale_alerted": False}

    def utc_now():
        return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())

    def alert(kind, **detail):
        row = dict(common, at=utc_now(), type=kind, detail=json.dumps(detail))
        append(alerts_path, alert_fields, row)
        print("ALERT " + json.dumps(row))

    def save_event(parts, queued):
        if len(parts) == 10:
            event_id, event_boot, uptime = parts[1], parts[2].lower(), parts[3]
            offset = 4
        elif len(parts) == 9:  # firmware v2 compatibility
            event_id, event_boot, uptime = parts[1], stats["boot_id"], parts[2]
            offset = 3
        else:
            raise ValueError("malformed EVENT: " + " ".join(parts))
        reason = parts[offset + 2]
        if reason == "boot":
            stats["boot_id"] = event_boot
            detail = {"reset": parts[offset + 5], "from_state": parts[offset]}
            if parts[offset] in RUNNING:
                detail["partial_run"] = True
            alert("device_reset", **detail)
        row = dict(common, received_at=utc_now(), event_id=event_id,
            boot_id=event_boot, uptime_ms=uptime, from_state=parts[offset],
            to_state=parts[offset + 1], reason=reason,
            rms_g=parts[offset + 3], dominant_hz=parts[offset + 4],
            health=parts[offset + 5], queued="1" if queued else "0")
        key = (event_boot, event_id)
        if key not in seen_events:
            append(events_path, event_fields, row)
            seen_events.add(key)
            print(json.dumps(row))
        return int(event_id) if len(parts) == 10 else None

    def drain_events():
        monitor.write("EVENTS")
        deadline = time.monotonic() + 5
        maximum_id = None
        while time.monotonic() < deadline:
            line = monitor.readline()
            if line == "EVENTS_END":
                if maximum_id is not None:
                    monitor.command("ACK %d" % maximum_id, "OK ACK")
                return
            parts = line.split()
            if parts and parts[0] == "EVENT":
                try:
                    event_id = save_event(parts, True)
                except (ValueError, IndexError) as exc:
                    alert("line_error", error=str(exc), line=line[:120])
                    continue
                if event_id is not None:
                    maximum_id = max(maximum_id or event_id, event_id)
            elif line.startswith("ERR"):
                raise RuntimeError(line)
        raise TimeoutError("EVENTS replay did not finish")

    def attach():
        info = monitor.command("I", "INFO")
        match = re.search(r"boot_id=([0-9a-fA-F]+)", info)
        if not match:
            raise RuntimeError("device did not report boot_id: " + info)
        stats["boot_id"] = match.group(1).lower()
        watchdog["last_data"] = time.monotonic()
        watchdog["stale_alerted"] = False
        print(info)
        print(monitor.command("CFG", "CFG"))
        if "fan-node v" in info:
            drain_events()
        try:
            print(monitor.command("RESUME", "OK RESUME", timeout=3))
        except (RuntimeError, TimeoutError):
            print(monitor.command("AUTO ON", "OK AUTO ON"))

    def reconnect():
        monitor.close()
        for attempt in range(1, RECONNECT_ATTEMPTS + 1):
            time.sleep(RECONNECT_WAIT_SECONDS)
            try:
                monitor.serial = serial.Serial(
                    args.port, 460800, timeout=2)
                time.sleep(1.5)
                monitor.serial.reset_input_buffer()
                attach()
                alert("device_reconnected", attempt=attempt)
                return True
            except (serial.SerialException, OSError, RuntimeError, TimeoutError) as exc:
                alert("device_reconnect_failed", attempt=attempt, error=str(exc))
        return False

    started = time.monotonic()
    try:
        attach()
        while args.duration_seconds <= 0 or time.monotonic() - started < args.duration_seconds:
            try:
                line = monitor.readline()
            except (serial.SerialException, OSError) as exc:
                alert("device_disconnect", error=str(exc))
                if not reconnect():
                    break
                continue
            now_mono = time.monotonic()
            if not line:
                if (not watchdog["stale_alerted"] and
                        now_mono - watchdog["last_data"] > STALE_SECONDS):
                    alert("device_silent",
                          seconds=round(now_mono - watchdog["last_data"], 3))
                    watchdog["stale_alerted"] = True
                continue
            watchdog["last_data"] = now_mono
            watchdog["stale_alerted"] = False
            stamp = utc_now()
            if line.startswith("ERR"):
                raise RuntimeError(line)
            try:
                parts = line.split()
                if parts[0] == "METRIC" and len(parts) in (8, 9):
                    if len(parts) == 9:
                        extra = {"freq_confidence": parts[5], "candidate": parts[6],
                                 "stable": parts[7], "pending_windows": parts[8]}
                    else:
                        extra = {"freq_confidence": "", "candidate": parts[5],
                                 "stable": parts[6], "pending_windows": parts[7]}
                    row = dict(common, received_at=stamp, sequence=parts[1],
                        boot_id=stats["boot_id"], uptime_ms=parts[2],
                        rms_g=parts[3], dominant_hz=parts[4], **extra)
                    append(metrics_path, metric_fields, row)
                    print(json.dumps(row))
                elif parts[0] == "NMETRIC" and len(parts) == 7:
                    nrow = dict(common, received_at=stamp, sequence=parts[1],
                        boot_id=stats["boot_id"], uptime_ms=parts[2],
                        activity_peak_g=parts[3], ncd_candidate=parts[4],
                        ncd_stable=parts[5], ncd_pending=parts[6])
                    append(nmetrics_path, nmetric_fields, nrow)
                    print(json.dumps(nrow))
                elif parts[0] == "EVENT":
                    event_id = save_event(parts, False)
                    if event_id is not None:
                        monitor.write("ACK %d" % event_id)
            except (ValueError, IndexError) as exc:
                alert("line_error", error=str(exc), line=line[:120])
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if args.stop_on_exit:
                monitor.command("AUTO OFF", "OK AUTO OFF")
        finally:
            monitor.close()
    print(json.dumps({"metrics": metrics_path, "nmetrics": nmetrics_path,
                      "events": events_path, "alerts": alerts_path}, indent=2))


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(required=True)
    cfg = sub.add_parser("configure")
    cfg.add_argument("--port", required=True)
    cfg.add_argument("--run-on-g", type=float, default=0.020)
    cfg.add_argument("--run-off-g", type=float, default=0.015)
    cfg.add_argument("--low-high-hz", type=float, default=52.0)
    cfg.add_argument("--frequency-hysteresis-hz", type=float, default=2.0)
    cfg.add_argument("--enter-windows", type=int, default=2)
    cfg.add_argument("--change-windows", type=int, default=3)
    cfg.add_argument("--frequency-confidence", type=float, default=0.0,
                     help="min best-bin band-power share to enter RUNNING; 0 disables")
    cfg.add_argument("--detector-mode", type=int, default=0, choices=(0, 1, 2),
                     help="0=RMS detector A, 1=NCD-style B drives state, 2=both")
    cfg.add_argument("--ncd-on-g", type=float, default=0.030)
    cfg.add_argument("--ncd-off-g", type=float, default=0.015)
    cfg.add_argument("--ncd-persistence-ms", type=int, default=50)
    cfg.add_argument("--ncd-confirm", type=int, default=1)
    cfg.add_argument("--short-run-seconds", type=int, default=0,
                     help="emit short_run when a completed run is shorter; 0 disables")
    cfg.add_argument("--long-run-seconds", type=int, default=0,
                     help="emit long_run when a completed run is longer; 0 disables")
    cfg.add_argument("--periodic-seconds", type=int, default=0,
                     help="periodic report cause interval; 0 disables")
    cfg.add_argument("--save", action="store_true")
    cfg.add_argument("--autostart", action="store_true",
                     help="start sensing automatically after every reboot")
    cfg.set_defaults(func=configure)
    mon = sub.add_parser("monitor")
    mon.add_argument("--port", required=True)
    mon.add_argument("--campaign", required=True)
    mon.add_argument("--mount-id", required=True)
    mon.add_argument("--session", required=True)
    mon.add_argument("--duration-seconds", type=int, default=0)
    mon.add_argument("--stop-on-exit", action="store_true",
                     help="stop autonomous sensing when the logger exits")
    mon.set_defaults(func=run)
    return p


if __name__ == "__main__":
    options = parser().parse_args()
    options.func(options)
