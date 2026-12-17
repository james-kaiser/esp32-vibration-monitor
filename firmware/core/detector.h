// autoresearch-fan detector/state/queue core, hardware-free.
//
// Same rules as firmware/fan_node_esp32 (v5) but compilable and testable on
// host with g++ (no Arduino/Preferences/Wire). The .ino should track this
// file. The CSV tests exercise this host model only.
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace fan {

// Separated machine vs speed state. MachineState owns START/STOP, starts,
// runtime. SpeedClass is telemetry only.
enum class Machine : uint8_t { kUnknown, kOff, kRunning };
enum class Speed : uint8_t { kUnknown, kLow, kHigh };

inline bool IsRunning(Machine m) { return m == Machine::kRunning; }

struct DetectorAConfig {
  float run_on_g = 0.020f;
  float run_off_g = 0.015f;
  float gate_confidence = 0.0f;  // 0 disables the spectral gate
  uint8_t enter_windows = 2;     // OFF/UNKNOWN -> RUNNING
  uint8_t change_windows = 2;    // RUNNING -> OFF
};

// Window-level detector A: RMS + hysteresis + spectral gate -> candidate,
// consecutive-window confirmation -> machine commits. Speed split is
// reported alongside but never affects the machine decision.
class DetectorA {
 public:
  explicit DetectorA(const DetectorAConfig& config) : config_(config) {}

  // One 1 s window. Returns true when the committed machine state changed.
  bool Update(float rms_g, float confidence, bool& machine_changed) {
    float thr = (machine_ == Machine::kRunning) ? config_.run_off_g
                                                : config_.run_on_g;
    Machine cand = Machine::kOff;
    if (rms_g >= thr) {
      cand = Machine::kRunning;
      if (machine_ != Machine::kRunning && config_.gate_confidence > 0.0f &&
          confidence < config_.gate_confidence) {
        cand = Machine::kOff;
      }
    }
    machine_changed = false;
    if (cand == machine_) {
      pending_ = cand;
      pending_count_ = 0;
    } else if (cand == pending_) {
      if (pending_count_ < 255) ++pending_count_;
    } else {
      pending_ = cand;
      pending_count_ = 1;
    }
    uint8_t needed = (machine_ == Machine::kUnknown) ? config_.enter_windows
                     : (cand == Machine::kRunning)   ? config_.enter_windows
                                                     : config_.change_windows;
    if (pending_count_ >= needed && cand != machine_) {
      machine_ = cand;
      pending_count_ = 0;
      machine_changed = true;
    }
    return machine_changed;
  }

  Machine machine() const { return machine_; }
  void Reset(Machine m) {
    machine_ = m;
    pending_ = m;
    pending_count_ = 0;
  }

 private:
  DetectorAConfig config_;
  Machine machine_ = Machine::kUnknown;
  Machine pending_ = Machine::kUnknown;
  uint8_t pending_count_ = 0;
};

struct StreamBConfig {
  float on_g = 0.030f;
  float off_g = 0.015f;
  uint16_t persistence_samples = 20;  // e.g. 50 ms @ 400 Hz
  uint8_t confirm = 1;
};

// Streaming detector B over gravity-removed magnitude (causal EMA lives
// upstream, same as firmware updateStreamB). Bucket min/max + confirm.
// Activity edge reporting only; never commits machine state.
class StreamB {
 public:
  explicit StreamB(const StreamBConfig& config) : config_(config) {
    bucket_size_ = config_.persistence_samples < 1 ? 1 : config_.persistence_samples;
  }

  // Returns 0 none, +1 OFF->active edge, -1 active->OFF edge.
  int Update(float magnitude) {
    if (magnitude < bucket_lo_) bucket_lo_ = magnitude;
    if (magnitude > bucket_hi_) bucket_hi_ = magnitude;
    if (peak_ < magnitude) peak_ = magnitude;
    if (++bucket_count_ < bucket_size_) return 0;
    float lo = bucket_lo_, hi = bucket_hi_;
    bucket_lo_ = 1e9f;
    bucket_hi_ = -1e9f;
    bucket_count_ = 0;
    bool active;
    if (lo >= config_.on_g)
      active = true;
    else if (hi <= config_.off_g)
      active = false;
    else
      active = active_;
    if (active == active_) {
      pending_ = active;
      pending_count_ = 0;
      return 0;
    }
    if (active == pending_) {
      if (pending_count_ < 255) ++pending_count_;
    } else {
      pending_ = active;
      pending_count_ = 1;
    }
    if (pending_count_ >= config_.confirm) {
      active_ = active;
      pending_count_ = 0;
      return active_ ? +1 : -1;
    }
    return 0;
  }

  bool active() const { return active_; }
  float peak() const { return peak_; }
  void ResetBucket() {
    bucket_lo_ = 1e9f;
    bucket_hi_ = -1e9f;
    bucket_count_ = 0;
  }

 private:
  StreamBConfig config_;
  uint16_t bucket_size_;
  uint16_t bucket_count_ = 0;
  float bucket_lo_ = 1e9f, bucket_hi_ = -1e9f, peak_ = 0.0f;
  bool active_ = false, pending_ = false;
  uint8_t pending_count_ = 0;
};

// Boot-relative run accounting. Never subtracts across boots; fault/reboot
// gaps are never counted; provisional post-reboot runs are partial.
class RunTracker {
 public:
  void OnStart(uint32_t boot_id, uint32_t now_ms) {
    ++starts_;
    active_ = true;
    partial_ = false;
    seg_boot_ = boot_id;
    seg_start_ms_ = now_ms;
    seg_open_ = true;
    last_start_boot_ = boot_id;
    last_start_ms_ = now_ms;
  }
  void OnStop(uint32_t boot_id, uint32_t now_ms) {
    total_ms_ += CurrentMs(boot_id, now_ms);
    last_run_ms_ = CurrentMs(boot_id, now_ms);
    last_stop_boot_ = boot_id;
    last_stop_ms_ = now_ms;
    active_ = false;
    seg_open_ = false;
  }
  // Reboot mid-run: provisional RUNNING, new segment, partial, gap uncounted.
  void OnReboot(uint32_t new_boot_id, uint32_t now_ms, bool was_running) {
    if (was_running) {
      active_ = true;
      partial_ = true;
      seg_boot_ = new_boot_id;
      seg_start_ms_ = now_ms;
      seg_open_ = true;
    } else {
      active_ = false;
      seg_open_ = false;
    }
  }
  // Sensor fault mid-run: bank elapsed time, close segment, stay partial.
  // Recovery opens a fresh segment; the fault gap is never counted.
  void OnFault(uint32_t boot_id, uint32_t now_ms) {
    if (active_ && seg_open_ && seg_boot_ == boot_id) {
      total_ms_ += CurrentMs(boot_id, now_ms);
      partial_ = true;
    }
    seg_open_ = false;
  }
  void OnRecover(uint32_t boot_id, uint32_t now_ms) {
    if (active_) {
      partial_ = true;
      seg_boot_ = boot_id;
      seg_start_ms_ = now_ms;
      seg_open_ = true;
    }
  }
  // AUTO toggled mid-run: accounting survives; open segment re-anchored.
  void OnAutoRestart(uint32_t boot_id, uint32_t now_ms) {
    if (active_ && !seg_open_) {
      seg_boot_ = boot_id;
      seg_start_ms_ = now_ms;
      seg_open_ = true;
    }
  }

  uint32_t CurrentMs(uint32_t boot_id, uint32_t now_ms) const {
    if (!active_ || !seg_open_ || seg_boot_ != boot_id) return 0;
    return now_ms - seg_start_ms_;
  }

  uint32_t starts() const { return starts_; }
  uint64_t total_ms() const { return total_ms_; }
  uint32_t last_run_ms() const { return last_run_ms_; }
  bool active() const { return active_; }
  bool partial() const { return partial_; }

 private:
  uint32_t starts_ = 0;
  uint64_t total_ms_ = 0;
  uint32_t last_run_ms_ = 0;
  bool active_ = false, partial_ = false, seg_open_ = false;
  uint32_t seg_boot_ = 0, seg_start_ms_ = 0;
  uint32_t last_start_boot_ = 0, last_start_ms_ = 0;
  uint32_t last_stop_boot_ = 0, last_stop_ms_ = 0;
};

enum class Reason : uint8_t {
  kStateChange,
  kBoot,
  kStart,
  kStop,
  kPeriodic,
  kShortRun,
  kLongRun,
  kActivity,
  kSensorError,
  kSensorRecovered,
};

inline int Priority(Reason r) {
  switch (r) {
    case Reason::kBoot:
    case Reason::kStart:
    case Reason::kStop:
    case Reason::kSensorError:
    case Reason::kSensorRecovered:
      return 0;
    case Reason::kShortRun:
    case Reason::kLongRun:
      return 1;
    case Reason::kPeriodic:
      return 3;
    default:
      return 2;
  }
}

struct Event {
  uint32_t id = 0;
  Reason reason = Reason::kStateChange;
};

// Prioritized queue: periodic coalesces to latest (never evicts critical),
// full-of-critical drops new informational, volatile events print without
// consuming an ID (so they can never be ACKed as durable records).
class EventQueue {
 public:
  static const int kCapacity = 32;

  // Returns queued ID, or 0 when volatile-only.
  uint32_t Enqueue(Reason reason, bool durable) {
    if (!durable) return 0;
    if (reason == Reason::kPeriodic) {
      // Coalesce every heartbeat, not just when full.
      int w = 0;
      for (int r = 0; r < count_; ++r) {
        if (events_[r].reason == Reason::kPeriodic) {
          ++dropped_coalesce_;
          ++dropped_total_;
        } else {
          events_[w++] = events_[r];
        }
      }
      count_ = w;
    }
    uint32_t id = next_id_++;
    if (count_ == kCapacity) {
      int new_prio = Priority(reason);
      int victim = -1;
      for (int p = 3; p > new_prio; --p) {
        for (int i = 0; i < count_; ++i) {
          if (Priority(events_[i].reason) == p) {
            victim = i;
            break;
          }
        }
        if (victim >= 0 || p == 0) break;
        if (p == 1) break;
      }
      if (victim < 0) {
        if (new_prio >= 2) {
          CountDrop(reason);
          --next_id_;  // dropped: recycle the ID, keep monotonic dense
          return 0;
        }
        victim = 0;
      }
      CountDrop(events_[victim].reason);
      std::memmove(&events_[victim], &events_[victim + 1],
                   sizeof(Event) * (count_ - victim - 1));
      --count_;
    }
    events_[count_++] = Event{id, reason};
    return id;
  }

  // ACK removes durable records at/through id. Volatile events hold id 0 and
  // can never match, so they cannot ACK durable records.
  int Acknowledge(uint32_t through_id) {
    int n = 0;
    while (n < count_ && events_[n].id <= through_id && events_[n].id != 0)
      ++n;
    if (n > 0) {
      std::memmove(&events_[0], &events_[n], sizeof(Event) * (count_ - n));
      count_ -= n;
    }
    return count_;
  }

  int count() const { return count_; }
  uint32_t dropped_total() const { return dropped_total_; }
  bool Contains(Reason r) const {
    for (int i = 0; i < count_; ++i)
      if (events_[i].reason == r) return true;
    return false;
  }
  int CountReason(Reason r) const {
    int n = 0;
    for (int i = 0; i < count_; ++i)
      if (events_[i].reason == r) n += 1;
    return n;
  }

 private:
  void CountDrop(Reason r) {
    ++dropped_total_;
    int p = Priority(r);
    if (p == 0) ++dropped_critical_;
    else if (p == 1) ++dropped_important_;
    else if (p == 3) ++dropped_coalesce_;
    else ++dropped_info_;
  }
  Event events_[kCapacity];
  int count_ = 0;
  uint32_t next_id_ = 1;
  uint32_t dropped_total_ = 0, dropped_critical_ = 0, dropped_important_ = 0,
           dropped_info_ = 0, dropped_coalesce_ = 0;
};

}  // namespace fan
