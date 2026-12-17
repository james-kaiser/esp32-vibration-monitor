#include "../firmware/core/detector.h"
#include <iostream>

int main() {
  fan::DetectorA detector(fan::DetectorAConfig{});
  // One-second RMS windows: quiet, impact, sustained motion, coast, stop.
  const float windows[] = {0.004, 0.005, 0.090, 0.004, 0.031, 0.032,
                           0.017, 0.016, 0.006, 0.005};
  int second = 0;
  for (float rms : windows) {
    bool changed;
    detector.Update(rms, 1.0f, changed);
    auto state = detector.machine();
    const char* label = state == fan::Machine::kUnknown ? "unknown" :
                        fan::IsRunning(state) ? "running" : "off";
    std::cout << ++second << "s\t" << rms << " g\t" << label
              << (changed ? "  <- state change" : "") << '\n';
  }
}
