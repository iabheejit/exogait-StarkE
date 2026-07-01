#!/usr/bin/env python3
"""
Effort-Based Assist-as-Needed Controller — Linux-side (QRB2210/Debian) app for UNO Q.

Counterpart to: effort_assist_firmware_unoq/effort_assist_firmware_unoq.ino

Replaces the PC half of the original PC+Arduino setup
(5_hardware/demos/emg_angle_torque/effort_assist_monitor.py), but talks to the
MCU over Bridge RPC instead of pyserial, and drops the matplotlib live plot
(no display attached when running headless on the board; see NOTE below for
restoring it for desktop debugging).

Bridge API used here (ground truth: arduino/app-bricks-py, src/arduino/app_utils/bridge.py,
and the Arduino_RouterBridge "test" example bundled with the arduino:zephyr core):
  Bridge.provide(name, handler)   - register a Python function the sketch can notify/call
  Bridge.call(name, *args)        - call a sketch-provided method, block for a response
  Bridge.notify(name, *args)      - fire-and-forget call to a sketch-provided method
  App.run()                       - keeps the process alive servicing the Bridge background thread

This app:
  - Provides "emg_sample" — the sketch notifies this at up to 500Hz with
    (raw_signal, envelope). Every sample updates ExponentialAssistanceController;
    the resulting servo_command (0-100) is sent back to the sketch via
    Bridge.notify("set_assistance", ...), throttled to ASSIST_SEND_RATE_HZ to
    avoid hammering the RPC link (mirrors the ~50Hz throttle the original
    effort_assist_monitor.py used over serial).

OPEN RISK (not yet validated on real hardware, see plan file):
  This has not been run against a live UNO Q + Bridge router yet. The exact
  Bridge.provide/notify call signatures are taken directly from the bundled
  library source and examples, but end-to-end behavior (especially whether
  500Hz notify-in / throttled notify-out keeps up) needs to be verified on
  the bench before relying on this for anything load-bearing.
"""

import json
import os
import sys
import threading
import time

# effort_assist_controller.py is intentionally NOT duplicated here — this
# script expects to be deployed alongside a copy of it (or with it on
# PYTHONPATH). See the original at:
#   5_hardware/demos/emg_angle_torque/effort_assist_controller.py
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from effort_assist_controller import ExponentialAssistanceController  # noqa: E402

from arduino.app_utils import Bridge, App  # noqa: E402

# ============ CONFIGURATION ============
ASSIST_SEND_RATE_HZ = 50  # How often to push set_assistance() back to the MCU
STATUS_PRINT_INTERVAL_S = 0.25  # fast enough for a smooth live plot (see visualize_board.py)

EFFORT_CALIBRATION_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "effort_calibration.json")
CALIBRATION_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration.json")


class HeadlessEffortAssist:
    def __init__(self):
        self.controller = ExponentialAssistanceController()
        self._load_calibration()

        self._lock = threading.Lock()
        self._last_state = None
        self._sample_count = 0
        self._last_send_time = 0.0
        self._send_interval = 1.0 / ASSIST_SEND_RATE_HZ

        # Raw signal diagnostics — so we can see the live sensor values
        # (filtered raw + envelope) independent of the calibrated effort metric.
        # Peak/min are tracked over each status interval then reset, so a brief
        # muscle contraction is visible even between prints.
        self._last_raw = 0.0
        self._last_env = 0.0
        self._env_peak = 0.0
        self._raw_min = 0.0
        self._raw_max = 0.0
        # Raw ADC operating-point tracking (0-1023), reset each status interval
        self._adc_min = 0.0
        self._adc_max = 0.0
        self._adc_sum = 0.0
        self._adc_n = 0

    def _load_calibration(self):
        # Schema matches what effort_calibration.py actually writes (flat keys),
        # not a nested "effort_thresholds" dict - verified against
        # 5_hardware/demos/emg_angle_torque/effort_calibration.py and
        # effort_assist_monitor.py's loading code.
        baseline, mvc = 0.33, 160.0  # safe fallback defaults; replace via calibration before real use

        if os.path.exists(EFFORT_CALIBRATION_FILE):
            with open(EFFORT_CALIBRATION_FILE) as f:
                cal = json.load(f)
            baseline = cal.get("emg_baseline", baseline)
            mvc = cal.get("emg_mvc", mvc)

            light = cal.get("effort_threshold_light", 0.30)
            moderate = cal.get("effort_threshold_moderate", 0.50)
            self.controller.config.effort_low = light
            self.controller.config.curve_offset = light
            self.controller.config.effort_moderate = moderate
            self.controller.config.effort_high = cal.get("effort_threshold_high", 0.70)
            print(f"Loaded calibration from {EFFORT_CALIBRATION_FILE}")
        elif os.path.exists(CALIBRATION_FILE):
            with open(CALIBRATION_FILE) as f:
                cal = json.load(f)
            baseline = cal.get("emg_baseline", baseline)
            mvc = cal.get("emg_mvc", mvc)
            print(f"Loaded calibration from {CALIBRATION_FILE}")
        else:
            print(
                f"WARNING: no calibration file found at {EFFORT_CALIBRATION_FILE} or "
                f"{CALIBRATION_FILE} — using uncalibrated defaults (baseline={baseline}, mvc={mvc}). "
                "Run effort_calibration.py on-device before relying on this for real use."
            )

        self.controller.set_calibration(baseline, mvc)

    def on_emg_sample(self, raw_adc, filtered, envelope):
        """Called by the MCU sketch via Bridge.notify('emg_sample', raw_adc, filtered, envelope).

        raw_adc:  unfiltered 0-1023 ADC count (DC operating point of the sensor)
        filtered: post-bandpass AC signal
        envelope: rectified-average envelope used for effort
        """
        adc = float(raw_adc)
        filt = float(filtered)
        env = float(envelope)
        state = self.controller.update(filt, env)

        with self._lock:
            self._last_state = state
            self._sample_count += 1
            self._last_raw = filt
            self._last_env = env
            self._env_peak = max(self._env_peak, env)
            # Track the raw ADC operating point over each status interval.
            if self._adc_n == 0:
                self._adc_min = adc
                self._adc_max = adc
            self._adc_min = min(self._adc_min, adc)
            self._adc_max = max(self._adc_max, adc)
            self._adc_sum += adc
            self._adc_n += 1

        now = time.monotonic()
        if now - self._last_send_time >= self._send_interval:
            self._last_send_time = now
            try:
                Bridge.notify("set_assistance", int(state.servo_command))
            except Exception as e:
                print(f"WARNING: failed to send set_assistance to MCU: {e}")

    def print_status(self):
        with self._lock:
            state = self._last_state
            count = self._sample_count
            env = self._last_env
            env_peak = self._env_peak
            adc_mean = (self._adc_sum / self._adc_n) if self._adc_n else 0.0
            adc_min = self._adc_min
            adc_max = self._adc_max
            adc_pp = adc_max - adc_min
            # reset per-interval trackers so each line reflects recent activity
            self._env_peak = 0.0
            self._adc_sum = 0.0
            self._adc_n = 0
        if state is None:
            print("Waiting for first emg_sample notification from MCU...")
            return
        print(
            f"samples={count} ADC mean={adc_mean:.0f} min={adc_min:.0f} max={adc_max:.0f} "
            f"pp={adc_pp:.0f} | env={env:.1f} env_peak={env_peak:.1f} | "
            f"effort={state.effort_level:.2f} ({state.effort_zone}) "
            f"servo={state.servo_command}% estop={state.emergency_stop}"
        )


def main():
    app = HeadlessEffortAssist()

    Bridge.provide("emg_sample", app.on_emg_sample)
    print("Registered 'emg_sample' handler. Waiting for MCU notifications...")

    def status_loop():
        time.sleep(STATUS_PRINT_INTERVAL_S)
        app.print_status()

    try:
        App.run(status_loop)
    except KeyboardInterrupt:
        pass
    finally:
        # Best-effort: stop the servo before exiting
        try:
            Bridge.call("emergency_stop")
        except Exception:
            pass


if __name__ == "__main__":
    main()
