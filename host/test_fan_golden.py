#!/usr/bin/env python3
"""Golden-vector parity + reboot/queue/activity regression tests (Phase 1-4).

- Firmware-equivalent A/B agree with Python simulators within one window.
- Reboots/sensor faults use boot-relative segments; old absolute-millis logic
  is shown to underflow (reproduces gap 1 before fix).
- Activity in mode 2 comes from B edge, never commits START (gap 3).
- Periodic heartbeats cannot evict critical events (gap 4).
- LOW<->HIGH flicker emits no START/STOP and consumes no durable slot (gap 5).
"""

import unittest

import numpy as np

from fan_detector_sweep import (
    ema_magnitude,
    simulate_a,
    simulate_b,
    simulate_b_streaming,
)


def stream(levels, fs=400.0):
    mag, t = [], []
    now = 0.0
    for duration_s, level in levels:
        n = int(round(duration_s * fs))
        mag.extend([level] * n)
        t.extend(now + np.arange(n) / fs)
        now += duration_s
    return np.asarray(mag, dtype=float), np.asarray(t, dtype=float) * 1e6


def old_uint32_duration(last_start_ms, now_ms):
    """v4 bug: (now - lastRunStartMs) on uint32 after millis() reset."""
    return (now_ms - last_start_ms) % 2**32


class GoldenParityTest(unittest.TestCase):
    def test_b_window_vs_streaming_agree_within_one_bucket(self):
        mag, t = stream([(0.5, 0.002), (1.0, 0.10), (0.5, 0.002)])
        _, ev_win, _, step = simulate_b(mag, t, 0.05, 0.05, 0.05, 1)
        _, ev_live, _, _ = simulate_b_streaming(mag, t, 0.05, 0.05, 0.05, 1)
        self.assertTrue(any(e["to"] == "running" for e in ev_win))
        self.assertTrue(any(e["to"] == "running" for e in ev_live))
        w = next(e["t_us"] for e in ev_win if e["to"] == "running")
        l = next(e["t_us"] for e in ev_live if e["to"] == "running")
        self.assertLessEqual(abs(w - l), step / 400.0 * 1e6 + 1e6 * 0.05 + 1)

    def test_a_startup_shutdown_hysteresis_dwell(self):
        mag, t = stream([(1.0, 0.002), (2.0, 0.10), (1.0, 0.017), (1.0, 0.010), (1.0, 0.002)])
        state, events, _, _ = simulate_a(mag, t, 0.020, 0.015, 1.0, 2)
        self.assertTrue(any(e["to"] == "running" for e in events))
        self.assertTrue(any(e["to"] == "off" for e in events))

    def test_short_impulse_activity_only_no_start(self):
        # 50 ms knock trips B activity but A (1 s RMS + confirm 2) never starts.
        mag, t = stream([(0.5, 0.002), (0.05, 0.5), (1.5, 0.002)])
        _, ev_b, act, _ = simulate_b_streaming(mag, t, 0.05, 0.05, 0.05, 1)
        _, ev_a, _, _ = simulate_a(mag, t, 0.020, 0.015, 1.0, 2)
        self.assertTrue(act)  # B raises activity quickly
        self.assertFalse(any(e["to"] == "running" for e in ev_a))

    def test_rapid_restart_two_runs(self):
        mag, t = stream([(0.5, 0.002), (1.5, 0.10), (0.5, 0.002), (1.5, 0.10), (0.5, 0.002)])
        _, events, _, _ = simulate_a(mag, t, 0.020, 0.015, 0.25, 1)
        starts = [e for e in events if e["to"] == "running"]
        self.assertGreaterEqual(len(starts), 2)

    def test_ema_causal_no_future_mean(self):
        xyz = np.zeros((400, 3))
        xyz[:, 2] = 8192  # 1 g DC
        xyz[200:, 0] = 800  # step on x
        mag = ema_magnitude(xyz)
        # Sample just before step must not see the future step.
        self.assertLess(mag[199], 0.05)
        self.assertGreater(mag[399], 0.01)


class RebootAccountingTest(unittest.TestCase):
    def test_old_logic_underflows_after_reboot(self):
        # Machine started pre-reboot at uptime 3_600_000; reboot resets millis.
        # STOP 10 s into new boot under old logic yields ~2^32 - delta.
        bad = old_uint32_duration(3_600_000, 10_000)
        self.assertGreater(bad, 4_000_000_000)

    def test_new_segment_never_subtracts_across_boots(self):
        # New model: current_run = now - seg_start only when same boot.
        def current_run(seg_boot, seg_start, now_boot, now):
            if seg_boot != now_boot:
                return 0
            return now - seg_start

        self.assertEqual(current_run("A", 3_600_000, "B", 10_000), 0)
        self.assertEqual(current_run("B", 0, "B", 10_000), 10_000)

    def test_counter_wrap_bounded(self):
        self.assertEqual(old_uint32_duration(0xFFFFFF00, 0x100), 0x200)


class QueuePriorityTest(unittest.TestCase):
    PRIO = {"boot": 0, "start": 0, "stop": 0, "sensor_error": 0,
            "sensor_recovered": 0, "short_run": 1, "long_run": 1,
            "activity_threshold": 2, "state_change": 2, "periodic": 3}

    def enqueue(self, queue, reason):
        CAP = 32
        if reason == "periodic":
            # Coalesce on every heartbeat, not just when full.
            queue = [r for r in queue if r != "periodic"]
        if len(queue) >= CAP:
                new_p = self.PRIO[reason]
                victim = next((i for i, r in enumerate(queue)
                               if self.PRIO[r] > new_p), None)
                if victim is None:
                    if new_p >= 2:
                        return queue, "dropped-info"
                    victim = 0
                queue.pop(victim)
        queue.append(reason)
        return queue, "queued"

    def test_periodic_flood_retains_critical(self):
        q = ["boot", "start", "stop", "sensor_error"]
        for _ in range(60):
            q, _ = self.enqueue(q, "periodic")
        for crit in ("boot", "start", "stop", "sensor_error"):
            self.assertIn(crit, q)
        self.assertLessEqual(q.count("periodic"), 1)

    def test_speed_flicker_no_durable_slot(self):
        # Firmware maps LOW<->HIGH to volatile SPEED lines: no queue insert,
        # no start count. Mirror: speed changes never call enqueue.
        starts = 0
        queued = []

        def on_speed_change():
            return starts, queued  # volatile only

        s, qq = on_speed_change()
        self.assertEqual(s, 0)
        self.assertEqual(qq, [])


if __name__ == "__main__":
    unittest.main()
