# Fan node firmware

Firmware v5 retains timed raw MPU6050 capture and the autonomous state machine.
It calculates one-second vector RMS and a 30--90 Hz Goertzel scan, then emits
`METRIC` records and debounced, sequenced `EVENT` records.

v5 recovery and offline behaviour (v4 `runstats` migrates trusted counts only;
absolute uptimes are invalidated):

- the last machine state is persisted, so a reboot or sensor fault recovers to
  the previous OFF/RUNNING instead of discarding it; the run is marked
  partial and a new boot-relative segment opens (the gap is never counted);
- a `BOOT` event carries the previous state and a named reset reason
  (`poweron`, `software`, `brownout`, `panic`, `wdt`, ...), so the host can flag
  reboot, brownout, and partial-run cases;
- `AUTOSTART ON` resumes from the persisted state rather than `unknown`;
- a sensor fault emits `sensor_error` and a sensor recovery emits
  `sensor_recovered` restoring the persisted state (legacy `sensor_fault`
  name still parses on the host);
- an opt-in Wi-Fi prototype serves `GET /status`, `GET /events`, and
  `GET /ack?id=N`;
- `SETFREQ` sets a spectral-confidence gate: the share of 30--90 Hz band power
  that must sit in the single best bin before an OFF node may be declared
  RUNNING. It is 0.0 (disabled) by default and rejects broadband impact shocks
  only once calibrated. `METRIC` now carries the measured confidence.

Detector B streams per sample (causal EMA DC removal, persistence buckets),
not clamped to the one-second window. It latches `activity_threshold` live in
mode 2; A alone commits START/STOP in production. Mode 1 (B drives state) is
experimental and unsafe for deployment.

Machine-state accounting and first-class report causes:

- `RUNSTAT` reports `machine`/`speed`/`state`, `starts`, boot-relative
  `total_run_ms`/`current_run_ms`/`last_run_ms`/`last_start_ms`/`last_stop_ms`,
  `run_active`/`partial`, boot IDs and segment anchors; counters persist in NVS;
- transitions emit `start` / `stop` causes; `short_run` and `long_run` are
  emitted on a completed run when `SETLIMITS` thresholds are set; `periodic`
  heartbeats coalesce to the latest and are volatile-only below 30 s;
  `activity_threshold` records the raw threshold crossing separately from the
  confirmed `start`; I2C faults emit `sensor_error`. `state_change` lines may
  still appear live (volatile) but are never queued; `boot` parses as before.
- LOW/HIGH speed flicker emits volatile `SPEED` telemetry only: no starts,
  no run time, no durable queue slots.

## Deployment policy

- Ship detector mode 0 (A only). Keep Detector B disabled in deployment: on
  the measured mounts it adds nuisance activity with no reliable
  discrimination. Mode 2 is a commissioning/validation tool; mode 1 is
  experimental.
- Asymmetric debounce: OFF->RUNNING needs `enter_windows`, RUNNING->OFF needs
  `change_windows`. Validated pairs are (2,2) and (3,2); anything above 3 is
  unvalidated.
- drill-m1 is not shippable: handling knocks and the nearby machine both
  defeat amplitude and spectral gates there. That is a mount/spatial-coupling
  failure, not a tuning problem. New mounts commission as new campaigns.

Detector configuration is stored in ESP32 Preferences only when `SAVE` is
issued. Critical/important events flush NVS immediately; informational and
heartbeat records batch (~5 s). Raw samples are never written to flash.
The host logger owns append-only history.

Protocol at 460800 baud:

```text
I
CFG
SET <run-on-g> <run-off-g> <low-high-hz> <freq-hysteresis-hz> <enter-windows> <change-windows>
SETFREQ <frequency-confidence 0..1>
SETMODE <0=A|1=B|2=both>
SETNCD <on-g> <off-g> <persistence-ms 1..1000> <confirm 1..20>
SETLIMITS <short-run-s> <long-run-s>        (0 disables)
SETPERIODIC <seconds>                        (0 disables)
RUNSTAT
SAVE
AUTO ON
AUTO OFF
RESUME
AUTOSTART ON | AUTOSTART OFF
EVENTS
ACK <event-id>
C <hz> <seconds>
D
X
WIFI ON <ssid> <password> | WIFI OFF | WIFI STATUS   (prototype build only)
```

An I2C read failure emits a sensor-fault event and forces state `unknown`; it
is never interpreted as OFF.

## Wi-Fi prototype build

The Wi-Fi + WebServer stack does not fit in DRAM beside the 8000-sample raw
capture buffer. The prototype build halves that buffer:

```sh
arduino-cli compile --fqbn esp32:esp32:esp32 \
  --build-property compiler.cpp.extra_flags=-DENABLE_WIFI=1 \
  firmware/fan_node_esp32
```

Wi-Fi is off by default and is not persisted; enable it per session with
`WIFI ON <ssid> <password>`. It is a workflow demonstrator, not the farm radio.

## v5 two-stage + reboot-safe accounting

- MachineState (OFF/RUNNING) owns START/STOP, starts, runtime. SpeedClass
  (LOW/HIGH) is volatile `SPEED` telemetry only: no starts, no queue slots.
- Run record `runstate1` (schema 1) keeps boot-relative segments:
  `run_active, partial, totalConfirmedMs, seg_boot/seg_start, last run/start/stop
  boot+uptime`. Reboot/sensor-fault mid-run restores provisional RUNNING,
  marks partial, opens a new segment; the off/fault gap is never counted.
  v4 `runstats` migrates trusted counts only; uptimes invalidated.
- Detector B streams per sample: causal EMA DC (alpha 1/128) + persistence
  buckets. B OFF->active latches `activity_threshold` live in mode 2; A alone
  commits START/STOP in production. Mode 1 (B drives state) stays experimental.
- Queue priorities: critical > important > informational > coalescible.
  Periodic coalesces to latest; `<30 s` heartbeats are volatile-only (no NVS).
  Sensor errors rate-limited to 1/5 s (first + recovery preserved).
  Critical/important flush NVS immediately; info/coalesce batched ~5 s.
- Flash worst case: critical path 1 NVS write/event; 32-event burst with
  batching <= ~7 writes (1 per critical + 1 batched flush). Heartbeat-only
  load at >=30 s interval: <=1 write/30 s; faster: zero NVS writes.
- `RUNSTAT` keeps old fields (now boot-relative uptimes) plus
  `run_active/partial/boot_id/seg_boot/seg_start/last_start_boot/last_stop_boot`.
