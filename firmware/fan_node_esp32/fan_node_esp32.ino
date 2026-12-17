/* autoresearch-fan node v5: raw capture, durable autonomous state events,
 * two-stage detection (streaming threshold-B wakes, RMS-A confirms),
 * reboot-safe run accounting, and prioritized event durability.
 * GY-521: VCC->3.3V, GND->GND, SDA->GPIO21, SCL->GPIO22.
 *
 * v5 model:
 * - MachineState (UNKNOWN/OFF/RUNNING) owns START/STOP, starts, runtime.
 *   SpeedClass (UNKNOWN/LOW/HIGH) is secondary telemetry only: LOW<->HIGH
 *   never increments starts and never consumes durable queue capacity
 *   (volatile SPEED lines only).
 * - Run accounting is a versioned boot-relative record. millis() restarts at
 *   zero on reboot, so absolute pre-reboot uptimes are never subtracted from
 *   a new boot. Reboot/sensor-fault mid-run -> provisional RUNNING, partial
 *   flag, new segment; the powered-off/fault interval is never counted.
 * - Detector B is streaming: every 400 Hz sample updates a causal EMA DC
 *   estimate and 10-50 ms persistence buckets. B's OFF->active edge latches
 *   activity_threshold in mode 2. A alone commits START/STOP in production.
 * - Event queue is prioritized: critical (boot/start/stop/sensor) is never
 *   evicted by periodic heartbeats; only the latest heartbeat is retained;
 *   per-class drop counters; sensor-error rate limiting; NVS batching for
 *   informational/coalescible events.
 */
#include <Preferences.h>
#include <Wire.h>
#include <esp_system.h>
#include <math.h>

/* Wi-Fi is an opt-in prototype: the ESP32 Wi-Fi + WebServer stack does not fit
 * in DRAM next to the 8000-sample raw-capture buffer, so the prototype build
 * (compiler.cpp.extra_flags=-DENABLE_WIFI=1) halves that buffer. */
#ifndef ENABLE_WIFI
#define ENABLE_WIFI 0
#endif
#if ENABLE_WIFI
#include <WiFi.h>
#include <WebServer.h>
#endif

static const char *FIRMWARE_VERSION = "fan-node v5";
static const uint8_t MPU_ADDR = 0x68, SDA_PIN = 21, SCL_PIN = 22;
static const uint32_t BAUD = 460800;
#if ENABLE_WIFI
static const uint16_t MAX_SAMPLES = 4000;
#else
static const uint16_t MAX_SAMPLES = 8000;
#endif
static const uint16_t AUTO_SAMPLES = 400, AUTO_HZ = 400;
static const float LSB_PER_G = 8192.0f;

struct Sample { uint32_t t_us; int16_t ax, ay, az; };
enum State : uint8_t { STATE_UNKNOWN, STATE_OFF, STATE_LOW, STATE_HIGH };
struct DetectorConfig {
  float runOnG = 0.020f, runOffG = 0.015f;
  float lowHighHz = 52.0f, frequencyHysteresisHz = 2.0f;
  /* Minimum share of 30-90 Hz band power in the single best bin needed before
   * an OFF node may be declared RUNNING. 0 disables the gate. Broadband impact
   * shocks spread energy across bins and score low, unlike a rotating tone. */
  float frequencyConfidence = 0.0f;
  uint8_t enterWindows = 2, changeWindows = 3;
  /* Experimental NCD-inspired detector B (see host/fan_detector_sweep.py).
   * detectorMode: 0 = A only (default, unchanged behaviour), 1 = B drives the
   * machine state, 2 = both tracked (A drives, B reported on NMETRIC).
   * B declares RUNNING when the gravity-removed magnitude stays above ncdOnG
   * for a whole ncdPersistenceMs window, and OFF when it stays below ncdOffG;
   * ncdConfirm consecutive windows are required. No FFT, no velocity. */
  uint8_t detectorMode = 0;
  float ncdOnG = 0.030f, ncdOffG = 0.015f;
  uint16_t ncdPersistenceMs = 50;
  uint8_t ncdConfirm = 1;
  /* Deployment policy thresholds for run-duration causes; 0 disables. */
  uint16_t shortRunSeconds = 0, longRunSeconds = 0;
  /* Periodic report cause interval; 0 disables. */
  uint16_t periodicSeconds = 0;
};

static const uint32_t EVENT_QUEUE_MAGIC = 0x46414E35UL; /* "FAN5" */
static const uint32_t EVENT_QUEUE_MAGIC_LEGACY = 0x46414E33UL; /* "FAN3" v4 */
static const uint8_t EVENT_QUEUE_CAPACITY = 32;
/* Minimum periodic interval (s) that is durably queued. Faster heartbeats are
 * still printed live as volatile PERIODIC lines but never touch NVS, so a
 * short interval cannot evict START/STOP/boot/sensor records or wear flash. */
static const uint16_t MIN_DURABLE_PERIODIC_S = 30;
struct StoredEvent {
  uint32_t id, bootId, uptimeMs;
  uint8_t fromState, toState, reason, health;
  float rmsG, dominantHz;
};
struct EventQueue {
  uint32_t magic, nextId;
  uint32_t droppedTotal;
  uint32_t droppedCritical, droppedImportant, droppedInfo, droppedCoalesce;
  uint32_t suppressedSensorErrors;
  uint8_t count;
  uint8_t reserved[3];
  StoredEvent events[EVENT_QUEUE_CAPACITY];
};
struct LegacyEventQueue {
  uint32_t magic, nextId, dropped;
  uint8_t count;
  StoredEvent events[EVENT_QUEUE_CAPACITY];
};
/* Existing numeric values are kept stable so queued events survive an OTA;
 * new causes are appended. The host tools accept both the legacy
 * `state_change`/`sensor_fault` names and the first-class names below. */
enum EventReason : uint8_t { REASON_STATE_CHANGE, REASON_SENSOR_FAULT,
  REASON_SENSOR_RECOVERED, REASON_BOOT, REASON_START, REASON_STOP,
  REASON_PERIODIC, REASON_SHORT_RUN, REASON_LONG_RUN, REASON_ACTIVITY_THRESHOLD,
  REASON_SENSOR_ERROR };
enum EventHealth : uint8_t { HEALTH_OK, HEALTH_I2C_READ };

/* First-class machine-state accounting. All uptimes are boot-relative
 * (millis() restarts at zero, so pre-reboot values are never subtracted).
 * Persisted under NVS key "runstate1". Legacy v4 "runstats" blobs are
 * migrated trusts-only: startCount + total are imported, uptime timestamps
 * are invalidated, and an active run is restored as partial. */
static const uint32_t RUNSTATE_MAGIC = 0x52554E31UL; /* "RUN1" */
static const uint16_t RUNSTATE_SCHEMA = 1;
struct RunState {
  uint32_t magic;
  uint16_t schema;
  uint8_t runActive;
  uint8_t partial;
  uint32_t startCount;
  uint64_t totalConfirmedMs;
  uint32_t segmentBootId;
  uint32_t segmentStartUptimeMs;
  uint8_t segmentOpen;
  uint8_t reserved[3];
  uint32_t lastRunMs;
  uint32_t lastStartBootId, lastStartUptimeMs;
  uint32_t lastStopBootId, lastStopUptimeMs;
};
/* v4 layout, kept only for migration. */
struct LegacyRunStats {
  uint32_t startCount, lastRunStartMs, lastRunMs, lastStartMs, lastStopMs;
  uint32_t reserved;
  uint64_t totalRunMs;
};

static Sample samples[MAX_SAMPLES];
static uint16_t sampleCount = 0, requestedHz = 0, autoCount = 0;
static uint32_t elapsedUs = 0, autoDeadlineUs = 0, autoWindowStartUs = 0;
static uint32_t metricSequence = 0, eventSequence = 0;
static uint32_t bootId = 0;
static bool mpuOk = false, autoEnabled = false, autoStart = false;
static State stableState = STATE_UNKNOWN, pendingState = STATE_UNKNOWN;
static State persistedState = STATE_UNKNOWN;  // last durable state, survives reboot
/* Separated machine/speed model (matches host core). MachineState owns
 * START/STOP, starts, runtime. SpeedClass is telemetry only: LOW<->HIGH
 * never increments starts nor consumes durable queue slots. stableState
 * remains the wire/persist mirror (State) for EVENT/NVS compatibility and is
 * always derived from the pair below via mirrorState(). */
enum class Machine : uint8_t { M_UNKNOWN, M_OFF, M_RUNNING };
enum class Speed : uint8_t { S_UNKNOWN, S_LOW, S_HIGH };
static Machine machineState = Machine::M_UNKNOWN;
static Speed speedClass = Speed::S_UNKNOWN;
static Machine machineOf(State s) {
  return (s == STATE_LOW || s == STATE_HIGH) ? Machine::M_RUNNING
       : (s == STATE_UNKNOWN) ? Machine::M_UNKNOWN : Machine::M_OFF;
}
static State stateOf(Machine m, Speed s) {
  if (m == Machine::M_RUNNING) return (s == Speed::S_HIGH) ? STATE_HIGH : STATE_LOW;
  if (m == Machine::M_UNKNOWN) return STATE_UNKNOWN;
  return STATE_OFF;
}
static const char *machineNameOf(Machine m) {
  return (m == Machine::M_RUNNING) ? "running"
       : (m == Machine::M_UNKNOWN) ? "unknown" : "off";
}
static const char *speedNameOf(Speed s) {
  return (s == Speed::S_LOW) ? "low" : (s == Speed::S_HIGH) ? "high" : "unknown";
}
static void mirrorState() { stableState = stateOf(machineState, speedClass); }
static uint8_t pendingCount = 0;
static uint32_t lastSensorRetryMs = 0;
static Preferences preferences;
static DetectorConfig detector;
static EventQueue eventQueue;
static RunState runState;
static State ncdState = STATE_UNKNOWN, ncdPendingState = STATE_UNKNOWN;
static uint8_t ncdPendingCount = 0;
static uint32_t ncdMetricSequence = 0, lastPeriodicMs = 0;
static bool activityFlagged = false;
/* Streaming detector-B state (causal path, updated per sample). */
static float streamDcAx = 0, streamDcAy = 0, streamDcAz = 0;
static bool streamDcInit = false;
static uint16_t streamBucketSize = 20; /* samples; 50 ms @ 400 Hz default */
static uint16_t streamBucketCount = 0;
static float streamBucketLo = 1e9f, streamBucketHi = -1e9f;
static float streamWindowPeak = 0.0f;
/* Event-durability helpers. */
static bool eventQueueDirty = false;
static uint32_t lastQueueSaveMs = 0;
static uint32_t lastSensorErrorMs = 0;
#if ENABLE_WIFI
static WebServer httpServer(80);
static bool wifiEnabled = false;
#endif

static const char *stateName(State s) {
  switch (s) { case STATE_OFF: return "off"; case STATE_LOW: return "low";
    case STATE_HIGH: return "high"; default: return "unknown"; }
}
static const char *reasonName(uint8_t reason) {
  switch (reason) {
    case REASON_STATE_CHANGE: return "state_change";
    case REASON_SENSOR_FAULT: return "sensor_fault";
    case REASON_SENSOR_RECOVERED: return "sensor_recovered";
    case REASON_START: return "start";
    case REASON_STOP: return "stop";
    case REASON_PERIODIC: return "periodic";
    case REASON_SHORT_RUN: return "short_run";
    case REASON_LONG_RUN: return "long_run";
    case REASON_ACTIVITY_THRESHOLD: return "activity_threshold";
    case REASON_SENSOR_ERROR: return "sensor_error";
    default: return "boot"; }
}
static const char *healthName(uint8_t health) {
  switch (health) { case HEALTH_I2C_READ: return "i2c_read";
    default: return "ok"; }
}
static const char *resetReasonName(uint8_t reason) {
  switch (reason) {
    case ESP_RST_POWERON: return "poweron";
    case ESP_RST_EXT: return "external";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "int_wdt";
    case ESP_RST_TASK_WDT: return "task_wdt";
    case ESP_RST_WDT: return "wdt";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_SDIO: return "sdio";
    default: return "unknown";
  }
}

static void writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(value);
  Wire.endTransmission(true);
}
static uint8_t readReg(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  if (Wire.requestFrom((int)MPU_ADDR, 1, (int)true) != 1) return 0xFF;
  return Wire.read();
}
static bool beginMpu() {
  uint8_t who = readReg(0x75);
  if (who != 0x68 && who != 0x69) return false;
  writeReg(0x6B, 0x00); delay(100);
  writeReg(0x1A, 0x03);  // about 44 Hz DLPF; retained for replay comparability
  writeReg(0x1C, 0x08);  // +/-4 g
  return true;
}
static bool readAccel(int16_t &ax, int16_t &ay, int16_t &az) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 6, (int)true) != 6) return false;
  ax = (int16_t)((Wire.read() << 8) | Wire.read());
  ay = (int16_t)((Wire.read() << 8) | Wire.read());
  az = (int16_t)((Wire.read() << 8) | Wire.read()); return true;
}

static void loadConfig() {
  preferences.begin("fan-node", true);
  detector.runOnG = preferences.getFloat("run_on", detector.runOnG);
  detector.runOffG = preferences.getFloat("run_off", detector.runOffG);
  detector.lowHighHz = preferences.getFloat("low_high", detector.lowHighHz);
  detector.frequencyHysteresisHz = preferences.getFloat("freq_hyst", detector.frequencyHysteresisHz);
  detector.frequencyConfidence = preferences.getFloat("freq_conf", detector.frequencyConfidence);
  detector.enterWindows = preferences.getUChar("enter", detector.enterWindows);
  detector.changeWindows = preferences.getUChar("change", detector.changeWindows);
  detector.detectorMode = preferences.getUChar("det_mode", detector.detectorMode);
  detector.ncdOnG = preferences.getFloat("ncd_on", detector.ncdOnG);
  detector.ncdOffG = preferences.getFloat("ncd_off", detector.ncdOffG);
  detector.ncdPersistenceMs = preferences.getUShort("ncd_pers", detector.ncdPersistenceMs);
  detector.ncdConfirm = preferences.getUChar("ncd_conf", detector.ncdConfirm);
  detector.shortRunSeconds = preferences.getUShort("short_run", detector.shortRunSeconds);
  detector.longRunSeconds = preferences.getUShort("long_run", detector.longRunSeconds);
  detector.periodicSeconds = preferences.getUShort("periodic", detector.periodicSeconds);
  autoStart = preferences.getBool("autostart", false);
  uint8_t lastState = preferences.getUChar("state", (uint8_t)STATE_UNKNOWN);
  persistedState = (lastState <= (uint8_t)STATE_HIGH) ? (State)lastState : STATE_UNKNOWN;
  bool queueLoaded = false;
  if (preferences.getBytesLength("eventq") == sizeof(eventQueue)) {
    preferences.getBytes("eventq", &eventQueue, sizeof(eventQueue));
    queueLoaded = (eventQueue.magic == EVENT_QUEUE_MAGIC);
  }
  if (!queueLoaded && preferences.getBytesLength("eventq") == sizeof(LegacyEventQueue)) {
    LegacyEventQueue legacy; memset(&legacy, 0, sizeof(legacy));
    preferences.getBytes("eventq", &legacy, sizeof(legacy));
    if (legacy.magic == EVENT_QUEUE_MAGIC_LEGACY && legacy.count <= EVENT_QUEUE_CAPACITY) {
      memset(&eventQueue, 0, sizeof(eventQueue));
      eventQueue.magic = EVENT_QUEUE_MAGIC;
      eventQueue.nextId = legacy.nextId ? legacy.nextId : 1;
      eventQueue.droppedTotal = legacy.dropped;
      eventQueue.droppedInfo = legacy.dropped;
      eventQueue.count = legacy.count;
      memcpy(eventQueue.events, legacy.events, sizeof(StoredEvent) * legacy.count);
      queueLoaded = true;
    }
  }
  bool runLoaded = false;
  if (preferences.getBytesLength("runstate1") == sizeof(runState)) {
    preferences.getBytes("runstate1", &runState, sizeof(runState));
    runLoaded = (runState.magic == RUNSTATE_MAGIC && runState.schema == RUNSTATE_SCHEMA);
  }
  if (!runLoaded && preferences.getBytesLength("runstats") == sizeof(LegacyRunStats)) {
    LegacyRunStats legacy; memset(&legacy, 0, sizeof(legacy));
    preferences.getBytes("runstats", &legacy, sizeof(legacy));
    memset(&runState, 0, sizeof(runState));
    runState.magic = RUNSTATE_MAGIC; runState.schema = RUNSTATE_SCHEMA;
    runState.startCount = legacy.startCount;
    runState.totalConfirmedMs = legacy.totalRunMs;
    runState.lastRunMs = legacy.lastRunMs;
    /* Absolute millis() uptimes from v4 are invalid after reboot: invalidate. */
    runState.lastStartBootId = 0; runState.lastStartUptimeMs = 0;
    runState.lastStopBootId = 0; runState.lastStopUptimeMs = 0;
    runState.runActive = isRunning(persistedState) ? 1 : 0;
    runState.partial = runState.runActive ? 1 : 0;
    runState.segmentOpen = 0;
    runLoaded = true;
  }
  preferences.end();
  if (detector.detectorMode > 2) detector.detectorMode = 0;
  if (detector.ncdConfirm < 1) detector.ncdConfirm = 1;
  if (!queueLoaded || eventQueue.count > EVENT_QUEUE_CAPACITY ||
      eventQueue.nextId == 0) {
    memset(&eventQueue, 0, sizeof(eventQueue)); eventQueue.magic = EVENT_QUEUE_MAGIC;
    eventQueue.nextId = 1;
  }
  if (!runLoaded) {
    memset(&runState, 0, sizeof(runState));
    runState.magic = RUNSTATE_MAGIC; runState.schema = RUNSTATE_SCHEMA;
  }
}
static void saveConfig() {
  preferences.begin("fan-node", false);
  preferences.putFloat("run_on", detector.runOnG); preferences.putFloat("run_off", detector.runOffG);
  preferences.putFloat("low_high", detector.lowHighHz);
  preferences.putFloat("freq_hyst", detector.frequencyHysteresisHz);
  preferences.putFloat("freq_conf", detector.frequencyConfidence);
  preferences.putUChar("enter", detector.enterWindows);
  preferences.putUChar("change", detector.changeWindows);
  preferences.putUChar("det_mode", detector.detectorMode);
  preferences.putFloat("ncd_on", detector.ncdOnG);
  preferences.putFloat("ncd_off", detector.ncdOffG);
  preferences.putUShort("ncd_pers", detector.ncdPersistenceMs);
  preferences.putUChar("ncd_conf", detector.ncdConfirm);
  preferences.putUShort("short_run", detector.shortRunSeconds);
  preferences.putUShort("long_run", detector.longRunSeconds);
  preferences.putUShort("periodic", detector.periodicSeconds);
  preferences.putBool("autostart", autoStart); preferences.end();
}
static void saveRunState() {
  preferences.begin("fan-node", false);
  preferences.putBytes("runstate1", &runState, sizeof(runState));
  preferences.end();
}
static void openSegment(uint32_t nowMs) {
  runState.segmentBootId = bootId;
  runState.segmentStartUptimeMs = nowMs;
  runState.segmentOpen = 1;
}
static uint32_t currentRunMs(uint32_t nowMs) {
  if (!runState.runActive || !runState.segmentOpen) return 0;
  if (runState.segmentBootId != bootId) return 0; /* never cross boots */
  return nowMs - runState.segmentStartUptimeMs; /* both boot-relative, no wrap */
}
static void saveState(State state) {
  persistedState = state;
  preferences.begin("fan-node", false);
  preferences.putUChar("state", (uint8_t)state);
  preferences.end();
}
static const char *detectorModeName(uint8_t mode) {
  switch (mode) { case 1: return "B"; case 2: return "both"; default: return "A"; }
}
static void printConfig() {
  Serial.printf("CFG run_on_g=%.5f run_off_g=%.5f low_high_hz=%.2f "
    "frequency_hysteresis_hz=%.2f frequency_confidence=%.3f enter_windows=%u "
    "change_windows=%u autostart=%s state=%s persisted=%s queued=%u dropped=%lu\n",
    detector.runOnG, detector.runOffG, detector.lowHighHz,
    detector.frequencyHysteresisHz, detector.frequencyConfidence,
    detector.enterWindows, detector.changeWindows,
    autoStart ? "on" : "off", stateName(stableState), stateName(persistedState),
    eventQueue.count, (unsigned long)eventQueue.droppedTotal);
  Serial.printf("CFG2 detector=%s ncd_on_g=%.5f ncd_off_g=%.5f ncd_persistence_ms=%u "
    "ncd_confirm=%u short_run_s=%u long_run_s=%u periodic_s=%u ncd_state=%s "
    "starts=%lu total_run_ms=%llu\n",
    detectorModeName(detector.detectorMode), detector.ncdOnG, detector.ncdOffG,
    detector.ncdPersistenceMs, detector.ncdConfirm, detector.shortRunSeconds,
    detector.longRunSeconds, detector.periodicSeconds, stateName(ncdState),
    (unsigned long)runState.startCount, (unsigned long long)runState.totalConfirmedMs);
  Serial.printf("CFG3 run_active=%u partial=%u seg_boot=%08lx seg_start_ms=%lu "
    "dropped_crit=%lu dropped_imp=%lu dropped_info=%lu dropped_coal=%lu suppressed_sensor=%lu\n",
    runState.runActive, runState.partial,
    (unsigned long)runState.segmentBootId, (unsigned long)runState.segmentStartUptimeMs,
    (unsigned long)eventQueue.droppedCritical, (unsigned long)eventQueue.droppedImportant,
    (unsigned long)eventQueue.droppedInfo, (unsigned long)eventQueue.droppedCoalesce,
    (unsigned long)eventQueue.suppressedSensorErrors);
}
static void info() {
  uint8_t who = readReg(0x75);
  Serial.printf("INFO %s boot_id=%08lx mpu6050=%s whoami=0x%02X range_g=4 "
    "auto_hz=%u auto_window_samples=%u max_samples=%u autostart=%s state=%s "
    "persisted=%s queued=%u\n",
    FIRMWARE_VERSION, (unsigned long)bootId, mpuOk ? "ok" : "missing", who, AUTO_HZ,
    AUTO_SAMPLES, MAX_SAMPLES, autoStart ? "on" : "off", stateName(stableState),
    stateName(persistedState), eventQueue.count);
}

static void saveEventQueue() {
  preferences.begin("fan-node", false);
  preferences.putBytes("eventq", &eventQueue, sizeof(eventQueue));
  preferences.end();
  eventQueueDirty = false; lastQueueSaveMs = millis();
}
static void markQueueDirty(bool critical) {
  if (critical) { saveEventQueue(); return; }
  eventQueueDirty = true; /* informational/coalescible batched, flushed in loop */
}
static void flushEventQueue(bool force) {
  if (!eventQueueDirty) return;
  if (!force && (uint32_t)(millis() - lastQueueSaveMs) < 5000UL) return;
  saveEventQueue();
}
static uint8_t eventPriority(uint8_t reason) {
  switch (reason) {
    case REASON_BOOT:
    case REASON_START:
    case REASON_STOP:
    case REASON_SENSOR_ERROR:
    case REASON_SENSOR_FAULT:
    case REASON_SENSOR_RECOVERED:
      return 0; /* critical */
    case REASON_SHORT_RUN:
    case REASON_LONG_RUN:
      return 1; /* important */
    case REASON_PERIODIC:
      return 3; /* coalescible */
    default:
      return 2; /* informational: activity_threshold, state_change */
  }
}
static void countDrop(uint8_t reason) {
  uint8_t p = eventPriority(reason);
  ++eventQueue.droppedTotal;
  if (p == 0) ++eventQueue.droppedCritical;
  else if (p == 1) ++eventQueue.droppedImportant;
  else if (p == 3) ++eventQueue.droppedCoalesce;
  else ++eventQueue.droppedInfo;
}
static String formatEvent(const StoredEvent &event) {
  char buffer[160];
  const char *health = (event.reason == REASON_BOOT) ? resetReasonName(event.health)
                                                     : healthName(event.health);
  snprintf(buffer, sizeof(buffer), "EVENT %lu %08lx %lu %s %s %s %.6f %.2f %s",
    (unsigned long)event.id, (unsigned long)event.bootId,
    (unsigned long)event.uptimeMs, stateName((State)event.fromState),
    stateName((State)event.toState), reasonName(event.reason), event.rmsG,
    event.dominantHz, health);
  return String(buffer);
}
static void printEvent(const StoredEvent &event) {
  Serial.println(formatEvent(event));
}
/* Durable enqueue with priority: periodic heartbeats never evict critical
 * boundary events; only the latest unsent heartbeat is retained. Returns
 * true when durably queued, false when volatile-only (printed, not stored). */
static bool enqueueEvent(State from, State to, uint8_t reason,
                         float rmsG, float dominantHz, uint8_t health, bool durable) {
  StoredEvent event = {eventQueue.nextId, bootId, millis(), (uint8_t)from,
    (uint8_t)to, reason, health, rmsG, dominantHz};
  if (!durable) { printEvent(event); return false; }
  if (reason == REASON_SENSOR_ERROR) {
    /* Rate-limit repeats: preserve first occurrence + recovery, suppress storms. */
    if (lastSensorErrorMs != 0 && (uint32_t)(millis() - lastSensorErrorMs) < 5000UL) {
      ++eventQueue.suppressedSensorErrors; ++eventQueue.droppedTotal; ++eventQueue.droppedCritical;
      eventQueueDirty = true; printEvent(event); return false;
    }
    lastSensorErrorMs = millis();
  }
  if (reason == REASON_PERIODIC) {
    if (detector.periodicSeconds > 0 && detector.periodicSeconds < MIN_DURABLE_PERIODIC_S) {
      printEvent(event); return false; /* high-frequency heartbeat: volatile only */
    }
    /* Coalesce: only the latest heartbeat is retained; drop all stale ones. */
    uint8_t w = 0;
    for (uint8_t r = 0; r < eventQueue.count; ++r) {
      if (eventQueue.events[r].reason == REASON_PERIODIC) {
        ++eventQueue.droppedCoalesce; ++eventQueue.droppedTotal;
      } else {
        if (w != r) eventQueue.events[w] = eventQueue.events[r];
        ++w;
      }
    }
    eventQueue.count = w;
  }
  event.id = eventQueue.nextId++;
  if (eventQueue.count == EVENT_QUEUE_CAPACITY) {
    int victim = -1;
    uint8_t newPrio = eventPriority(reason);
    /* Prefer evicting coalescible, then informational, then important. */
    for (uint8_t p = 3; p > newPrio; --p) {
      for (uint8_t i = 0; i < eventQueue.count; ++i) {
        if (eventPriority(eventQueue.events[i].reason) == p) { victim = i; break; }
      }
      if (victim >= 0 || p == 0) break;
      if (p == 1) break; /* avoid underflow of uint8 */
    }
    if (victim < 0) {
      if (newPrio >= 2) {
        /* Queue full of critical/important: drop the new informational event
         * (still printed live) rather than displacing a boundary event. */
        countDrop(reason); eventQueueDirty = true; printEvent(event);
        return false;
      }
      victim = 0; /* critical may displace oldest */
    }
    countDrop(eventQueue.events[victim].reason);
    memmove(&eventQueue.events[victim], &eventQueue.events[victim + 1],
      sizeof(StoredEvent) * (eventQueue.count - victim - 1));
    --eventQueue.count;
  }
  eventQueue.events[eventQueue.count++] = event;
  markQueueDirty(eventPriority(reason) <= 1);
  printEvent(event);
  return true;
}
static void storeAndPrintEvent(State from, State to, uint8_t reason,
                               float rmsG, float dominantHz, uint8_t health) {
  bool durable = true;
  if (reason == REASON_PERIODIC) durable = true; /* filtered inside enqueue */
  if (reason == REASON_STATE_CHANGE) durable = false; /* speed telemetry: volatile */
  if (reason == REASON_ACTIVITY_THRESHOLD) durable = true; /* informational but queued */
  enqueueEvent(from, to, reason, rmsG, dominantHz, health, durable);
}
static void printVolatileSpeed(State from, State to, float rmsG, float dominantHz) {
  Serial.printf("SPEED %s %s %.6f %.2f\n", stateName(from), stateName(to), rmsG, dominantHz);
}
static void dumpEvents() {
  Serial.printf("EVENTS_BEGIN %u %lu\n", eventQueue.count,
    (unsigned long)eventQueue.droppedTotal);
  for (uint8_t i = 0; i < eventQueue.count; ++i) printEvent(eventQueue.events[i]);
  Serial.println("EVENTS_END");
}
static void acknowledgeEvents(uint32_t throughId) {
  uint8_t removeCount = 0;
  while (removeCount < eventQueue.count && eventQueue.events[removeCount].id <= throughId)
    ++removeCount;
  if (removeCount > 0) {
    memmove(&eventQueue.events[0], &eventQueue.events[removeCount],
      sizeof(StoredEvent) * (eventQueue.count - removeCount));
    eventQueue.count -= removeCount; saveEventQueue();
  }
  Serial.printf("OK ACK %lu remaining=%u\n", (unsigned long)throughId, eventQueue.count);
}

static float dominantFrequency(const Sample *window, uint16_t count,
                               float mx, float my, float mz, float &confidence) {
  float bestPower = -1.0f, bestHz = 0.0f, totalPower = 0.0f;
  for (uint16_t f = 30; f <= 90; ++f) {
    float coefficient = 2.0f * cosf(2.0f * PI * (float)f / AUTO_HZ);
    float q1x=0,q2x=0,q1y=0,q2y=0,q1z=0,q2z=0;
    for (uint16_t i=0; i<count; ++i) {
      float q0x=((float)window[i].ax-mx)+coefficient*q1x-q2x;
      float q0y=((float)window[i].ay-my)+coefficient*q1y-q2y;
      float q0z=((float)window[i].az-mz)+coefficient*q1z-q2z;
      q2x=q1x; q1x=q0x; q2y=q1y; q1y=q0y; q2z=q1z; q1z=q0z;
    }
    float p=(q1x*q1x+q2x*q2x-coefficient*q1x*q2x)+
      (q1y*q1y+q2y*q2y-coefficient*q1y*q2y)+
      (q1z*q1z+q2z*q2z-coefficient*q1z*q2z);
    totalPower+=p;
    if (p>bestPower) { bestPower=p; bestHz=(float)f; }
  }
  confidence = (totalPower>1e-12f) ? bestPower/totalPower : 0.0f;
  return bestHz;
}
static State classify(float rmsG, float dominantHz, float confidence) {
  float threshold=(machineState==Machine::M_RUNNING)?detector.runOffG:detector.runOnG;
  if (rmsG<threshold) return STATE_OFF;
  if (machineState!=Machine::M_RUNNING &&
      detector.frequencyConfidence>0.0f && confidence<detector.frequencyConfidence)
    return STATE_OFF;
  if (speedClass==Speed::S_LOW && machineState==Machine::M_RUNNING &&
      dominantHz<detector.lowHighHz+detector.frequencyHysteresisHz) return STATE_LOW;
  if (speedClass==Speed::S_HIGH && machineState==Machine::M_RUNNING &&
      dominantHz>detector.lowHighHz-detector.frequencyHysteresisHz) return STATE_HIGH;
  return dominantHz<detector.lowHighHz?STATE_LOW:STATE_HIGH;
}
static bool isRunning(State s) { return s == STATE_LOW || s == STATE_HIGH; }
static const char *machineName(State s) {
  return isRunning(s) ? "running" : (s == STATE_UNKNOWN ? "unknown" : "off");
}
static uint16_t streamBucketSamples() {
  uint32_t tick = (uint32_t)detector.ncdPersistenceMs * AUTO_HZ / 1000;
  if (tick < 1) tick = 1;
  if (tick > AUTO_SAMPLES) tick = AUTO_SAMPLES;
  return (uint16_t)tick;
}
static void resetStreamB() {
  streamDcInit = false;
  streamBucketSize = streamBucketSamples();
  streamBucketCount = 0;
  streamBucketLo = 1e9f; streamBucketHi = -1e9f;
  streamWindowPeak = 0.0f;
}
/* Streaming detector B: causal per-sample path.
 * DC/gravity removal uses a per-axis exponential moving average
 * (alpha = 1/128, ~0.32 s @ 400 Hz), never a future full-window mean, so
 * early samples in a window are classified with only past data -- the same
 * rule the Python replay implements. Magnitude buckets of
 * ncdPersistenceMs commit via ncdConfirm; the OFF->active edge latches
 * activity live (mode 2) instead of waiting for the 1 s A window. */
static void updateStreamB(int16_t ax, int16_t ay, int16_t az) {
  float fx = (float)ax, fy = (float)ay, fz = (float)az;
  if (!streamDcInit) {
    streamDcAx = fx; streamDcAy = fy; streamDcAz = fz;
    streamDcInit = true;
    streamBucketSize = streamBucketSamples();
    streamBucketCount = 0; streamBucketLo = 1e9f; streamBucketHi = -1e9f;
    return;
  }
  const float alpha = 1.0f / 128.0f;
  streamDcAx += (fx - streamDcAx) * alpha;
  streamDcAy += (fy - streamDcAy) * alpha;
  streamDcAz += (fz - streamDcAz) * alpha;
  float x = (fx - streamDcAx) / LSB_PER_G;
  float y = (fy - streamDcAy) / LSB_PER_G;
  float z = (fz - streamDcAz) / LSB_PER_G;
  float mag = sqrtf(x * x + y * y + z * z);
  if (mag > streamWindowPeak) streamWindowPeak = mag;
  if (mag < streamBucketLo) streamBucketLo = mag;
  if (mag > streamBucketHi) streamBucketHi = mag;
  if (++streamBucketCount < streamBucketSize) return;
  float lo = streamBucketLo, hi = streamBucketHi;
  streamBucketCount = 0; streamBucketLo = 1e9f; streamBucketHi = -1e9f;
  streamBucketSize = streamBucketSamples();
  State candidate;
  if (lo >= detector.ncdOnG) candidate = STATE_LOW; /* B-active placeholder */
  else if (hi <= detector.ncdOffG) candidate = STATE_OFF;
  else candidate = (ncdState == STATE_UNKNOWN) ? STATE_OFF : ncdState;
  State prevB = ncdState;
  if (candidate == ncdState) { ncdPendingState = candidate; ncdPendingCount = 0; }
  else if (candidate == ncdPendingState) { if (ncdPendingCount < 255) ++ncdPendingCount; }
  else { ncdPendingState = candidate; ncdPendingCount = 1; }
  if (ncdPendingCount >= detector.ncdConfirm && candidate != ncdState) {
    ncdState = candidate; ncdPendingCount = 0;
  }
  /* Live activity latch from B's OFF->active edge in mode 2. B never emits
   * START/STOP here; A alone commits machine state in production. */
  if (detector.detectorMode == 2 && !isRunning(prevB) && isRunning(ncdState)) {
    if (!activityFlagged) {
      activityFlagged = true;
      enqueueEvent(STATE_OFF, ncdState, REASON_ACTIVITY_THRESHOLD,
        streamWindowPeak, 0.0f, HEALTH_OK, true);
    }
  }
  if (!isRunning(ncdState) && ncdPendingState == STATE_OFF) {
    /* B released: re-arm activity for the next knock. A-stable release is
     * handled in analyzeAutoWindow so short impulses stay activity-only. */
    if (detector.detectorMode == 2 && isRunning(stableState)) {
      /* keep latched while A still claims RUNNING; re-arm on B quiet + A off */
    } else if (detector.detectorMode == 2) {
      /* re-arm only when B fully quiet; the flag clears below in window path
       * if both A-candidate and B are quiet */
    }
  }
}
/* Emit the first-class cause for an authoritative machine-state change.
 * Machine owns START/STOP + accounting; speed flicker is volatile telemetry
 * only (SPEED line, no queue, no counts). Wire states are derived for EVENT
 * compatibility. */
static void handleTransition(Machine prevM, Machine nextM, State previous, State next,
                             float rmsG, float dominantHz) {
  uint32_t now = millis();
  bool wasRunning = (prevM == Machine::M_RUNNING);
  bool nowRunning = (nextM == Machine::M_RUNNING);
  if (nowRunning && !wasRunning) {
    ++runState.startCount;
    runState.runActive = 1; runState.partial = 0;
    openSegment(now);
    runState.lastStartBootId = bootId; runState.lastStartUptimeMs = now;
    saveRunState();
    storeAndPrintEvent(previous, next, REASON_START, rmsG, dominantHz, HEALTH_OK);
  } else if (!nowRunning && wasRunning && nextM == Machine::M_OFF) {
    uint32_t duration = currentRunMs(now);
    runState.lastRunMs = duration;
    runState.totalConfirmedMs += duration;
    runState.lastStopBootId = bootId; runState.lastStopUptimeMs = now;
    runState.runActive = 0; runState.segmentOpen = 0;
    saveRunState();
    storeAndPrintEvent(previous, next, REASON_STOP, rmsG, dominantHz, HEALTH_OK);
    if (detector.shortRunSeconds > 0 && duration < (uint32_t)detector.shortRunSeconds * 1000UL)
      storeAndPrintEvent(previous, next, REASON_SHORT_RUN, rmsG, dominantHz, HEALTH_OK);
    if (detector.longRunSeconds > 0 && duration > (uint32_t)detector.longRunSeconds * 1000UL)
      storeAndPrintEvent(previous, next, REASON_LONG_RUN, rmsG, dominantHz, HEALTH_OK);
  } else if (wasRunning && nowRunning) {
    printVolatileSpeed(previous, next, rmsG, dominantHz);
  } else {
    storeAndPrintEvent(previous, next, REASON_STATE_CHANGE, rmsG, dominantHz, HEALTH_OK);
  }
}
static void emitFault(const char *reason) {
  State previous = stableState;
  /* Commit the known-running segment up to the fault; the fault interval
   * itself is unknown and never counted. */
  if (runState.runActive && runState.segmentOpen && runState.segmentBootId == bootId) {
    runState.totalConfirmedMs += currentRunMs(millis());
    runState.partial = 1;
  }
  runState.segmentOpen = 0; saveRunState();
  machineState = Machine::M_UNKNOWN; speedClass = Speed::S_UNKNOWN; mirrorState();
  pendingState = STATE_UNKNOWN; pendingCount = 0;
  (void)reason; ++eventSequence;
  storeAndPrintEvent(previous, STATE_UNKNOWN, REASON_SENSOR_ERROR, 0.0f, 0.0f,
    HEALTH_I2C_READ);
}
static void analyzeAutoWindow() {
  double sx=0,sy=0,sz=0;
  for(uint16_t i=0;i<AUTO_SAMPLES;++i){sx+=samples[i].ax;sy+=samples[i].ay;sz+=samples[i].az;}
  float mx=sx/AUTO_SAMPLES,my=sy/AUTO_SAMPLES,mz=sz/AUTO_SAMPLES; double ss=0;
  for(uint16_t i=0;i<AUTO_SAMPLES;++i){float x=samples[i].ax-mx,y=samples[i].ay-my,z=samples[i].az-mz;ss+=x*x+y*y+z*z;}
  float rmsG=sqrtf((float)(ss/AUTO_SAMPLES))/LSB_PER_G;
  float confidence=0.0f;
  float dominantHz=dominantFrequency(samples,AUTO_SAMPLES,mx,my,mz,confidence);
  State candidateA=classify(rmsG,dominantHz,confidence);
  float activityPeak=streamWindowPeak; streamWindowPeak=0.0f;
  /* Authoritative candidate: A in modes 0/2, streaming B only in mode 1
   * (experimental, visibly unsafe for production). B never drives START/STOP
   * in mode 2; it only raised activity live in updateStreamB. */
  State candidate=(detector.detectorMode==1)?ncdState:candidateA;
  if(candidate==stableState){pendingState=candidate;pendingCount=0;}
  else if(candidate==pendingState){if(pendingCount<255)++pendingCount;}
  else{pendingState=candidate;pendingCount=1;}
  ++metricSequence;
  Serial.printf("METRIC %lu %lu %.6f %.2f %.3f %s %s %u\n",
    (unsigned long)metricSequence,(unsigned long)millis(),rmsG,dominantHz,confidence,
    stateName(candidateA),stateName(stableState),pendingCount);
  if(detector.detectorMode>=1){
    ++ncdMetricSequence;
    Serial.printf("NMETRIC %lu %lu %.6f %s %s %u\n",
      (unsigned long)ncdMetricSequence,(unsigned long)millis(),activityPeak,
      stateName(ncdPendingState),stateName(ncdState),ncdPendingCount);
  }
  /* Activity semantics: mode 2 -> B already latched live; here only re-arm
   * when both A-candidate and B are quiet. Modes 0/1 -> authoritative
   * candidate edge, deduped until the candidate releases. A short impulse may
   * produce activity but never START unless A also confirms. */
  if (detector.detectorMode == 2) {
    if (!isRunning(candidateA) && !isRunning(ncdState)) activityFlagged = false;
  } else {
    if (!activityFlagged && isRunning(candidate) && !isRunning(stableState)) {
      storeAndPrintEvent(stableState, candidate, REASON_ACTIVITY_THRESHOLD,
        rmsG, dominantHz, HEALTH_OK);
      activityFlagged = true;
    }
    if (!isRunning(candidate)) activityFlagged = false;
  }
  /* Asymmetric debounce (matches host core + validator): acquisition and
   * every OFF->RUNNING needs enter_windows; RUNNING->OFF needs
   * change_windows. Knocks decay in seconds while running persists. */
  uint8_t needed=(detector.detectorMode==1)?1:
    (stableState==STATE_UNKNOWN?detector.enterWindows:
     (isRunning(candidate)?detector.enterWindows:detector.changeWindows));
  if(pendingCount>=needed && candidate!=stableState){
    State previous=stableState;
    Machine prevM=machineState; Speed prevS=speedClass;
    machineState=machineOf(candidate);
    if (machineState==Machine::M_RUNNING)
      speedClass=(candidate==STATE_HIGH)?Speed::S_HIGH:Speed::S_LOW;
    else if (machineState==Machine::M_OFF)
      speedClass=Speed::S_UNKNOWN;
    else { speedClass=Speed::S_UNKNOWN; }
    mirrorState(); pendingCount=0; ++eventSequence;
    /* Persist machine state; speed-only changes are volatile (see handle). */
    if (prevM != machineState || machineState != Machine::M_RUNNING)
      saveState(stableState);
    else {
      /* Running->running speed change: keep persisted machine RUNNING but do
       * not rewrite NVS on every flicker. */
    }
    handleTransition(prevM, machineState, previous, stableState, rmsG, dominantHz);
    (void)prevS;
  }
  if(detector.periodicSeconds>0 &&
     (uint32_t)(millis()-lastPeriodicMs)>=(uint32_t)detector.periodicSeconds*1000UL){
    lastPeriodicMs=millis();
    storeAndPrintEvent(stableState,stableState,REASON_PERIODIC,rmsG,dominantHz,HEALTH_OK);
  }
  flushEventQueue(false);
}
static void startAuto() {
  autoEnabled=true;autoCount=0;autoWindowStartUs=micros();autoDeadlineUs=autoWindowStartUs;
  pendingState=stableState;pendingCount=0;metricSequence=0;ncdMetricSequence=0;
  ncdState=stableState;ncdPendingState=ncdState;ncdPendingCount=0;lastPeriodicMs=millis();
  resetStreamB(); activityFlagged=isRunning(ncdState) && detector.detectorMode==2
    ? activityFlagged : (detector.detectorMode!=2 && isRunning(stableState));
}
static void setAuto(bool enabled) {
  if (enabled == autoEnabled) { Serial.printf("OK AUTO %s\n",enabled?"ON":"OFF"); return; }
  autoEnabled=enabled;autoCount=0;autoWindowStartUs=micros();autoDeadlineUs=autoWindowStartUs;
  if (enabled) { machineState=Machine::M_UNKNOWN; speedClass=Speed::S_UNKNOWN;
    mirrorState(); saveState(STATE_UNKNOWN); }
  pendingState=stableState;pendingCount=0;metricSequence=0;ncdMetricSequence=0;
  ncdState=stableState;ncdPendingState=ncdState;ncdPendingCount=0;
  resetStreamB();
  activityFlagged=false;lastPeriodicMs=millis();
  Serial.printf("OK AUTO %s\n",enabled?"ON":"OFF");
}
/* Resume from the last durable machine state. On reboot mid-run: restore
 * RUNNING provisionally, mark partial, open a new boot-relative segment.
 * Never subtract a pre-reboot uptime from the new boot. */
static void resumeAuto() {
  stableState=persistedState; machineState=machineOf(persistedState);
  speedClass=(persistedState==STATE_HIGH)?Speed::S_HIGH:
    (isRunning(persistedState)?Speed::S_LOW:Speed::S_UNKNOWN); mirrorState();
  if (runState.runActive && runState.segmentBootId != bootId) {
    runState.partial = 1;
    runState.segmentBootId = bootId;
    runState.segmentStartUptimeMs = millis();
    runState.segmentOpen = 1;
    saveRunState();
  } else if (isRunning(stableState) && !runState.runActive) {
    /* Legacy/migrated record claimed RUNNING without an active flag. */
    runState.runActive = 1; runState.partial = 1;
    openSegment(millis());
    runState.lastStartBootId = bootId; runState.lastStartUptimeMs = millis();
    saveRunState();
  }
  startAuto();
  if (isRunning(stableState) && runState.segmentOpen == 0) {
    openSegment(millis()); saveRunState();
  }
  Serial.printf("OK RESUME state=%s partial=%u\n", stateName(stableState), runState.partial);
}
static void serviceAuto() {
  flushEventQueue(false);
  if(!autoEnabled)return;
  if(!mpuOk){
    if((uint32_t)(millis()-lastSensorRetryMs)<5000)return;
    lastSensorRetryMs=millis();mpuOk=beginMpu();
    if(mpuOk){
      stableState=persistedState; machineState=machineOf(persistedState);
      speedClass=(persistedState==STATE_HIGH)?Speed::S_HIGH:
        (isRunning(persistedState)?Speed::S_LOW:Speed::S_UNKNOWN); mirrorState();
      pendingState=stableState;pendingCount=0;
      ncdState=stableState;ncdPendingState=ncdState;ncdPendingCount=0;
      resetStreamB();
      activityFlagged=isRunning(stableState);lastPeriodicMs=millis();
      if (runState.runActive) {
        /* Sensor recovery opens a new segment; the fault gap stays uncounted. */
        runState.partial = 1;
        openSegment(millis()); saveRunState();
      }
      storeAndPrintEvent(STATE_UNKNOWN,stableState,REASON_SENSOR_RECOVERED,
        0.0f,0.0f,HEALTH_OK);
      autoCount=0;autoWindowStartUs=micros();autoDeadlineUs=autoWindowStartUs;
    }
    return;
  }
  uint32_t now=micros();
  if((int32_t)(now-autoDeadlineUs)<0)return; int16_t ax,ay,az;
  if(!readAccel(ax,ay,az)){emitFault("i2c_read");mpuOk=false;lastSensorRetryMs=millis();return;}
  samples[autoCount++]={now-autoWindowStartUs,ax,ay,az};
  if(detector.detectorMode>=1) updateStreamB(ax,ay,az);
  else {
    float fx=(float)ax, fy=(float)ay, fz=(float)az;
    if(!streamDcInit){streamDcAx=fx;streamDcAy=fy;streamDcAz=fz;streamDcInit=true;}
    const float alpha=1.0f/128.0f;
    streamDcAx+=(fx-streamDcAx)*alpha; streamDcAy+=(fy-streamDcAy)*alpha;
    streamDcAz+=(fz-streamDcAz)*alpha;
    float x=(fx-streamDcAx)/LSB_PER_G, y=(fy-streamDcAy)/LSB_PER_G, z=(fz-streamDcAz)/LSB_PER_G;
    float mag=sqrtf(x*x+y*y+z*z);
    if(mag>streamWindowPeak) streamWindowPeak=mag;
  }
  autoDeadlineUs+=1000000UL/AUTO_HZ;
  if(autoCount==AUTO_SAMPLES){analyzeAutoWindow();autoCount=0;autoWindowStartUs=micros();autoDeadlineUs=autoWindowStartUs;}
}

static void capture(uint16_t hz,uint16_t seconds){
  if(autoEnabled){Serial.println("ERR auto_enabled");return;}
  if(!mpuOk||hz==0||seconds==0){Serial.println("ERR bad_capture_request_or_mpu_missing");return;}
  uint32_t wanted=(uint32_t)hz*seconds;if(wanted>MAX_SAMPLES){Serial.printf("ERR requested_samples=%lu max_samples=%u\n",(unsigned long)wanted,MAX_SAMPLES);return;}
  sampleCount=0;requestedHz=hz;uint32_t periodUs=1000000UL/hz,start=micros(),deadline=start;
  while(sampleCount<wanted){while((int32_t)(micros()-deadline)<0)yield();int16_t ax,ay,az;
    if(!readAccel(ax,ay,az)){Serial.println("ERR mpu_read_failed");sampleCount=0;return;}
    uint32_t now=micros();samples[sampleCount++]={now-start,ax,ay,az};deadline+=periodUs;}
  elapsedUs=micros()-start;Serial.printf("CAPTURED %u %lu %u\n",sampleCount,(unsigned long)elapsedUs,requestedHz);
}
static void dump(){if(sampleCount==0){Serial.println("ERR no_capture");return;}
  Serial.printf("BEGIN %u %lu %u\n",sampleCount,(unsigned long)elapsedUs,requestedHz);
  for(uint16_t i=0;i<sampleCount;++i){const Sample&s=samples[i];Serial.printf("S %lu %d %d %d\n",(unsigned long)s.t_us,s.ax,s.ay,s.az);}Serial.println("END");}

#if ENABLE_WIFI
static bool httpStarted = false;
static void sendStatus() {
  char ip[20] = "";
  if (wifiEnabled && WiFi.status() == WL_CONNECTED)
    snprintf(ip, sizeof(ip), "%s", WiFi.localIP().toString().c_str());
  char buffer[320];
  snprintf(buffer, sizeof(buffer),
    "{\"firmware\":\"%s\",\"boot_id\":\"%08lx\",\"state\":\"%s\",\"persisted\":\"%s\","
    "\"auto\":%s,\"mpu\":\"%s\",\"queued\":%u,\"dropped\":%lu,\"rssi_dbm\":%d,"
    "\"ip\":\"%s\"}",
    FIRMWARE_VERSION, (unsigned long)bootId, stateName(stableState),
    stateName(persistedState), autoEnabled ? "true" : "false",
    mpuOk ? "ok" : "missing", eventQueue.count, (unsigned long)eventQueue.droppedTotal,
    (wifiEnabled && WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0, ip);
  httpServer.send(200, "application/json", buffer);
}
static void sendEvents() {
  String body = "EVENTS_BEGIN " + String(eventQueue.count) + " " +
    String((unsigned long)eventQueue.droppedTotal) + "\n";
  for (uint8_t i = 0; i < eventQueue.count; ++i) {
    body += formatEvent(eventQueue.events[i]); body += "\n";
  }
  body += "EVENTS_END\n";
  httpServer.send(200, "text/plain", body);
}
static void sendAck() {
  if (httpServer.hasArg("id")) {
    long id = httpServer.arg("id").toInt();
    if (id > 0) acknowledgeEvents((uint32_t)id);
  }
  sendStatus();
}
static void startHttpServer() {
  if (httpStarted) return;
  httpServer.on("/", sendStatus);
  httpServer.on("/status", sendStatus);
  httpServer.on("/events", sendEvents);
  httpServer.on("/ack", sendAck);
  httpServer.begin();
  httpStarted = true;
}
static void wifiOn(const String &ssid, const String &pass) {
  WiFi.mode(WIFI_STA); WiFi.begin(ssid.c_str(), pass.c_str());
  uint32_t deadline = millis() + 15000;
  while (WiFi.status() != WL_CONNECTED && (int32_t)(millis() - deadline) < 0)
    delay(250);
  if (WiFi.status() != WL_CONNECTED) {
    wifiEnabled = false;
    Serial.println("ERR wifi_connect_timeout");
    return;
  }
  wifiEnabled = true; startHttpServer();
  Serial.printf("OK WIFI ON ip=%s rssi=%d\n",
    WiFi.localIP().toString().c_str(), WiFi.RSSI());
}
static void wifiOff() {
  wifiEnabled = false;
  WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
  Serial.println("OK WIFI OFF");
}
static void wifiStatus() {
  if (wifiEnabled && WiFi.status() == WL_CONNECTED)
    Serial.printf("WIFI connected ip=%s rssi=%d\n",
      WiFi.localIP().toString().c_str(), WiFi.RSSI());
  else
    Serial.println("WIFI off");
}
#endif

static void handleCommand(String line){line.trim();
  if(line=="I")info();else if(line=="CFG")printConfig();
  else if(line=="AUTO ON")setAuto(true);else if(line=="AUTO OFF")setAuto(false);
  else if(line=="RESUME")resumeAuto();
  else if(line=="AUTOSTART ON"){autoStart=true;saveConfig();resumeAuto();Serial.println("OK AUTOSTART ON");}
  else if(line=="AUTOSTART OFF"){autoStart=false;saveConfig();Serial.println("OK AUTOSTART OFF");}
  else if(line=="EVENTS")dumpEvents();
  else if(line.startsWith("ACK ")){unsigned long id=0;if(sscanf(line.c_str(),"ACK %lu",&id)==1)acknowledgeEvents((uint32_t)id);else Serial.println("ERR usage_ACK_event_id");}
  else if(line=="SAVE"){saveConfig();Serial.println("OK SAVED");}
  else if(line=="D")dump();else if(line=="X"){sampleCount=0;Serial.println("OK");}
  else if(line.startsWith("SET ")){float on=0,off=0,lh=0,fh=0;unsigned int enter=0,change=0;
    if(sscanf(line.c_str(),"SET %f %f %f %f %u %u",&on,&off,&lh,&fh,&enter,&change)!=6||on<=0||off<=0||off>=on||lh<30||lh>90||fh<0||enter<1||enter>20||change<1||change>20){Serial.println("ERR usage_SET_runOnG_runOffG_lowHighHz_freqHystHz_enter_change");return;}
    detector.runOnG=on;detector.runOffG=off;detector.lowHighHz=lh;detector.frequencyHysteresisHz=fh;detector.enterWindows=enter;detector.changeWindows=change;printConfig();}
  else if(line.startsWith("SETFREQ ")){float confidence=0;
    if(sscanf(line.c_str(),"SETFREQ %f",&confidence)!=1||confidence<0||confidence>1){Serial.println("ERR usage_SETFREQ_0_to_1");return;}
    detector.frequencyConfidence=confidence;printConfig();}
  else if(line.startsWith("SETMODE ")){unsigned int mode=0;
    if(sscanf(line.c_str(),"SETMODE %u",&mode)!=1||mode>2){Serial.println("ERR usage_SETMODE_0_A_1_B_2_both");return;}
    detector.detectorMode=(uint8_t)mode;printConfig();}
  else if(line.startsWith("SETNCD ")){float on=0,off=0;unsigned int pers=0,conf=0;
    if(sscanf(line.c_str(),"SETNCD %f %f %u %u",&on,&off,&pers,&conf)!=4||on<=0||off<=0||off>=on||pers<1||pers>1000||conf<1||conf>20){Serial.println("ERR usage_SETNCD_onG_offG_persistence_ms_confirm");return;}
    detector.ncdOnG=on;detector.ncdOffG=off;detector.ncdPersistenceMs=(uint16_t)pers;detector.ncdConfirm=(uint8_t)conf;printConfig();}
  else if(line.startsWith("SETLIMITS ")){unsigned int shortS=0,longS=0;
    if(sscanf(line.c_str(),"SETLIMITS %u %u",&shortS,&longS)!=2||(shortS>0&&longS>0&&shortS>=longS)){Serial.println("ERR usage_SETLIMITS_short_s_long_s");return;}
    detector.shortRunSeconds=(uint16_t)shortS;detector.longRunSeconds=(uint16_t)longS;printConfig();}
  else if(line.startsWith("SETPERIODIC ")){unsigned int period=0;
    if(sscanf(line.c_str(),"SETPERIODIC %u",&period)!=1||period>3600){Serial.println("ERR usage_SETPERIODIC_seconds_0_disables");return;}
    detector.periodicSeconds=(uint16_t)period;lastPeriodicMs=millis();printConfig();}
  else if(line=="RUNSTAT"){
    uint32_t nowMs = millis();
    uint32_t curMs = currentRunMs(nowMs);
    Serial.printf("RUNSTAT machine=%s speed=%s state=%s ncd=%s starts=%lu total_run_ms=%llu current_run_ms=%lu last_run_ms=%lu last_start_ms=%lu last_stop_ms=%lu run_active=%u partial=%u boot_id=%08lx seg_boot=%08lx seg_start_ms=%lu last_start_boot=%08lx last_stop_boot=%08lx\n",
      machineNameOf(machineState),speedNameOf(speedClass),
      stateName(stableState),stateName(ncdState),
      (unsigned long)runState.startCount,(unsigned long long)runState.totalConfirmedMs,
      (unsigned long)curMs,(unsigned long)runState.lastRunMs,
      (unsigned long)runState.lastStartUptimeMs,(unsigned long)runState.lastStopUptimeMs,
      runState.runActive, runState.partial,
      (unsigned long)bootId,
      (unsigned long)runState.segmentBootId,(unsigned long)runState.segmentStartUptimeMs,
      (unsigned long)runState.lastStartBootId,(unsigned long)runState.lastStopBootId);}
  else if(line.startsWith("C ")){unsigned int hz=0,seconds=0;if(sscanf(line.c_str(),"C %u %u",&hz,&seconds)==2)capture((uint16_t)hz,(uint16_t)seconds);else Serial.println("ERR usage_C_hz_seconds");}
#if ENABLE_WIFI
  else if(line.startsWith("WIFI ON ")){String rest=line.substring(8);rest.trim();int sp=rest.indexOf(' ');
    if(sp<=0){Serial.println("ERR usage_WIFI_ON_ssid_pass");return;}
    String ssid=rest.substring(0,sp);String pass=rest.substring(sp+1);wifiOn(ssid,pass);}
  else if(line=="WIFI OFF")wifiOff();
  else if(line=="WIFI"||line=="WIFI STATUS")wifiStatus();
#endif
  else Serial.println("ERR unknown_command");
}
void setup(){Serial.begin(BAUD);bootId=esp_random();Wire.begin(SDA_PIN,SCL_PIN);Wire.setClock(400000);delay(100);loadConfig();mpuOk=beginMpu();
  esp_reset_reason_t resetReason=esp_reset_reason();
  Serial.printf("BOOT reset_reason=%d (%s) previous_state=%s\n",(int)resetReason,
    resetReasonName((uint8_t)resetReason),stateName(persistedState));
  info();printConfig();
  storeAndPrintEvent(persistedState,persistedState,REASON_BOOT,0.0f,0.0f,(uint8_t)resetReason);
  if(autoStart)resumeAuto();}
void loop(){
#if ENABLE_WIFI
  if(wifiEnabled)httpServer.handleClient();
#endif
  serviceAuto();if(Serial.available())handleCommand(Serial.readStringUntil('\n'));}
