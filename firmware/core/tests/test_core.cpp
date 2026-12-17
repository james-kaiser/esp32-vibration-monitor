// Host tests for firmware/core/detector.h: lifecycle correctness + replay of
// the shared golden vectors in host/golden_vectors/ (also exercised from
// Python, so the two implementations must agree exactly).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "../detector.h"

static int failures = 0;
#define CHECK(cond)                                                 \
  do {                                                              \
    if (!(cond)) {                                                  \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);   \
      ++failures;                                                   \
    }                                                               \
  } while (0)

static std::map<std::string, std::string> ParseHeader(const std::string& line) {
  std::map<std::string, std::string> out;
  std::string s = line;
  if (!s.empty() && s[0] == '#') s = s.substr(1);
  std::stringstream ss(s);
  std::string tok;
  while (std::getline(ss, tok, ',')) {
    size_t eq = tok.find('=');
    if (eq == std::string::npos) continue;
    std::string k = tok.substr(0, eq), v = tok.substr(eq + 1);
    // trim spaces
    while (!k.empty() && k[0] == ' ') k = k.substr(1);
    while (!v.empty() && v[0] == ' ') v = v.substr(1);
    out[k] = v;
  }
  return out;
}

// ---- lifecycle -----------------------------------------------------------

static void TestRebootMidRunCannotInflate() {
  fan::RunTracker t;
  t.OnStart(/*boot*/ 7, /*start*/ 3600000u);
  // Reboot: new boot, millis restarted. Old absolute math would underflow
  // (10000 - 3600000 mod 2^32); segment math yields 0 across boots.
  t.OnReboot(/*new_boot*/ 8, /*now*/ 10000u, /*was_running*/ true);
  CHECK(t.active());
  CHECK(t.partial());
  CHECK(t.CurrentMs(8, 10000u) == 0u);
  CHECK(t.CurrentMs(8, 15000u) == 5000u);
  t.OnStop(8, 20000u);
  CHECK(t.total_ms() == 10000u);  // only the new-boot segment counted
  CHECK(t.last_run_ms() == 10000u);
  std::puts("ok reboot-mid-run");
}

static void TestSensorFaultSpanningRun() {
  fan::RunTracker t;
  t.OnStart(7, 100000u);
  t.OnFault(7, 130000u);  // 30 s banked, fault gap opens
  CHECK(t.total_ms() == 30000u);
  CHECK(t.partial());
  CHECK(t.CurrentMs(7, 200000u) == 0u);  // no open segment: gap uncounted
  t.OnRecover(7, 200000u);
  CHECK(t.CurrentMs(7, 210000u) == 10000u);
  t.OnStop(7, 220000u);
  // Complete duration = 30 s + 20 s = 50 s; fault gap excluded; partial kept.
  CHECK(t.total_ms() == 50000u);
  CHECK(t.partial());
  CHECK(!t.active());
  std::puts("ok sensor-fault-spanning-run");
}

static void TestAutoTogglePreservesAccounting() {
  fan::RunTracker t;
  t.OnStart(7, 50000u);
  t.OnFault(7, 60000u);  // AUTO loop stalls like a fault: segment closed
  t.OnAutoRestart(7, 90000u);
  CHECK(t.active());
  CHECK(t.CurrentMs(7, 95000u) == 5000u);
  t.OnStop(7, 100000u);
  CHECK(t.total_ms() == 20000u);  // 10 s + 10 s, stall gap excluded
  std::puts("ok auto-toggle-preserves-accounting");
}

static void TestVolatileCannotAckDurable() {
  fan::EventQueue q;
  uint32_t id1 = q.Enqueue(fan::Reason::kStart, true);
  CHECK(id1 == 1u);
  uint32_t vol = q.Enqueue(fan::Reason::kStateChange, false);
  CHECK(vol == 0u);  // volatile consumes no ID
  uint32_t id2 = q.Enqueue(fan::Reason::kStop, true);
  CHECK(id2 == 2u);  // IDs stay dense: volatile never skews them
  q.Acknowledge(0);  // ACK 0 (only value a volatile event could name)
  CHECK(q.count() == 2);  // durable records untouched
  q.Acknowledge(1);
  CHECK(q.count() == 1);
  std::puts("ok volatile-cannot-ack-durable");
}

static void TestPeriodicFloodRetainsCritical() {
  fan::EventQueue q;
  q.Enqueue(fan::Reason::kBoot, true);
  q.Enqueue(fan::Reason::kStart, true);
  q.Enqueue(fan::Reason::kStop, true);
  q.Enqueue(fan::Reason::kSensorError, true);
  for (int i = 0; i < 60; ++i) q.Enqueue(fan::Reason::kPeriodic, true);
  CHECK(q.Contains(fan::Reason::kBoot));
  CHECK(q.Contains(fan::Reason::kStart));
  CHECK(q.Contains(fan::Reason::kStop));
  CHECK(q.Contains(fan::Reason::kSensorError));
  CHECK(q.CountReason(fan::Reason::kPeriodic) <= 1);
  std::puts("ok periodic-flood-retains-critical");
}

static void TestSpeedFlickerNoDurableSlot() {
  // Speed changes are volatile by policy: enqueue nothing, count nothing.
  fan::EventQueue q;
  fan::RunTracker t;
  t.OnStart(7, 1000u);
  for (int i = 0; i < 50; ++i) q.Enqueue(fan::Reason::kStateChange, false);
  CHECK(q.count() == 0);
  CHECK(t.starts() == 1u);
  std::puts("ok speed-flicker-no-durable-slot");
}

// ---- golden vector replay ------------------------------------------------

struct GoldenDir {
  std::string path;
};

static void ReplayA(const std::string& path) {
  std::ifstream fh(path);
  CHECK(fh.good());
  std::string line;
  std::getline(fh, line);
  auto hdr = ParseHeader(line);
  fan::DetectorAConfig cfg;
  cfg.run_on_g = std::stof(hdr["on"]);
  cfg.run_off_g = std::stof(hdr["off"]);
  cfg.gate_confidence = std::stof(hdr["gate"]);
  cfg.enter_windows = (uint8_t)std::stoi(hdr["enter"]);
  cfg.change_windows = (uint8_t)std::stoi(hdr["change"]);
  fan::DetectorA det(cfg);
  std::vector<int> commits;
  int idx = 0;
  // skip csv header
  std::getline(fh, line);
  while (std::getline(fh, line)) {
    if (line.empty()) continue;
    size_t c = line.find(',');
    float rms = std::stof(line.substr(0, c));
    float conf = std::stof(line.substr(c + 1));
    bool changed = false;
    det.Update(rms, conf, changed);
    if (changed) commits.push_back(idx);
    ++idx;
  }
  std::string exp_path = path;
  size_t dot = exp_path.rfind(".a.csv");
  if (dot != std::string::npos) exp_path = exp_path.substr(0, dot) + ".commits";
  std::ifstream ef(exp_path);
  CHECK(ef.good());
  std::vector<int> expected;
  while (std::getline(ef, line)) {
    if (line.empty() || line[0] == '#') continue;
    expected.push_back(std::stoi(line));
  }
  CHECK(commits.size() == expected.size());
  for (size_t i = 0; i < commits.size() && i < expected.size(); ++i) {
    if (commits[i] != expected[i]) {
      std::printf("FAIL %s commit %zu: got %d want %d\n", path.c_str(), i,
                  commits[i], expected[i]);
      ++failures;
    }
  }
  std::printf("ok replay-a %s (%zu commits)\n", path.c_str(), commits.size());
}

static void ReplayB(const std::string& path) {
  std::ifstream fh(path);
  CHECK(fh.good());
  std::string line;
  std::getline(fh, line);
  auto hdr = ParseHeader(line);
  fan::StreamBConfig cfg;
  cfg.on_g = std::stof(hdr["on"]);
  cfg.off_g = std::stof(hdr["off"]);
  cfg.persistence_samples = (uint16_t)std::stoi(hdr["persist"]);
  cfg.confirm = (uint8_t)std::stoi(hdr["confirm"]);
  fan::StreamB det(cfg);
  std::vector<int> edges;
  int idx = 0;
  std::getline(fh, line);  // csv header
  while (std::getline(fh, line)) {
    if (line.empty()) continue;
    int e = det.Update(std::stof(line));
    if (e != 0) edges.push_back(idx);
    ++idx;
  }
  std::string exp_path = path;
  size_t dot = exp_path.rfind(".b.csv");
  if (dot != std::string::npos) exp_path = exp_path.substr(0, dot) + ".edges";
  std::ifstream ef(exp_path);
  CHECK(ef.good());
  std::vector<int> expected;
  while (std::getline(ef, line)) {
    if (line.empty() || line[0] == '#') continue;
    expected.push_back(std::stoi(line));
  }
  CHECK(edges.size() == expected.size());
  for (size_t i = 0; i < edges.size() && i < expected.size(); ++i) {
    if (edges[i] != expected[i]) {
      std::printf("FAIL %s edge %zu: got %d want %d\n", path.c_str(), i,
                  edges[i], expected[i]);
      ++failures;
    }
  }
  std::printf("ok replay-b %s (%zu edges)\n", path.c_str(), edges.size());
}

int main(int argc, char** argv) {
  TestRebootMidRunCannotInflate();
  TestSensorFaultSpanningRun();
  TestAutoTogglePreservesAccounting();
  TestVolatileCannotAckDurable();
  TestPeriodicFloodRetainsCritical();
  TestSpeedFlickerNoDurableSlot();
  for (int i = 1; i < argc; ++i) {
    std::string p = argv[i];
    if (p.size() >= 6 && p.compare(p.size() - 6, 6, ".a.csv") == 0)
      ReplayA(p);
    else if (p.size() >= 6 && p.compare(p.size() - 6, 6, ".b.csv") == 0)
      ReplayB(p);
    else {
      std::printf("FAIL unknown vector kind: %s\n", p.c_str());
      ++failures;
    }
  }
  if (failures == 0) std::puts("CORE ALL PASS");
  return failures == 0 ? 0 : 1;
}
