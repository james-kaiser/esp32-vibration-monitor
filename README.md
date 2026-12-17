# Machine run monitor

Can a vibration sensor distinguish a running machine from a bump? This bench project uses an ESP32 and an MPU6050 accelerometer mounted on a fan. The useful output is a sequence of starts and stops, with an estimate of running time.

## Try it without a sensor

On Linux with Make and a C++17 compiler, run `make demo`. It replays ten synthetic one-second vibration measurements through the host detector.

| Time | Input | Decision |
| --- | --- | --- |
| 3 s | One large impact | Remain off |
| 5–6 s | Two readings above 0.020 g | Start at 6 s |
| 7–8 s | Vibration between the start and stop thresholds | Stay running |
| 9–10 s | Two readings below 0.015 g | Stop at 10 s |

Change the sequence in [examples/replay.cpp](examples/replay.cpp) to see what happens with a longer impact. The two-window rule reduces false starts at the cost of slower detection. Thresholds here are examples for a bench experiment.

## Design

- [Board firmware](firmware/fan_node_esp32/) samples acceleration at 400 Hz. In two-stage mode a fast activity detector flags motion. The slower RMS detector confirms changes. Moving between speeds doesn't create an extra start.
- [C++ host model](firmware/core/detector.h) isolates decisions, event priority and runtime accounting. A reboot starts a new timing segment and marks the run partial, so downtime doesn't silently become runtime.
- [Python tools](host/) cover serial capture, calibration, replay and analysis. Start with `python3 host/fan_capture.py --help`. Keep complete runs together when comparing settings. Neighbouring windows from one capture are correlated.

## Verification

Use Python 3.12, g++, and Make. From the repository root:

```sh
python3 -m venv .venv
. .venv/bin/activate
python3 -m pip install -r requirements.txt
make test
```

The suite generates shared inputs in Python, compiles the C++ test runner and compares transition positions. It also checks reboot recovery and event queue behaviour. The host model and Arduino sketch are separate implementations. Passing replay tests cannot establish hardware accuracy or equivalence with a particular firmware build.

For the optional board build, install PlatformIO Core and run `make firmware`. This compiles for the classic ESP32 without uploading. Wi-Fi is disabled by default. Keep the optional diagnostic HTTP interface off untrusted networks.

## Scope

This is a fan bench prototype. Mounting, speed, nearby vibration and machine type all affect the signal. The repository includes synthetic tests and the capture tools, not raw bench logs. It makes no field accuracy claim.
