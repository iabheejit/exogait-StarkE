#!/usr/bin/env python3
"""
Effort-Based EMG Calibration — Linux-side (QRB2210/Debian) app for UNO Q.

Ported from: 5_hardware/demos/emg_angle_torque/effort_calibration.py

Same 4-step protocol and statistics (P95-based thresholds) as the original,
but collects EMG samples via Bridge.notify("emg_sample", ...) pushed from
effort_assist_firmware_unoq.ino, instead of reading "raw,envelope\n" lines
off a pyserial connection to an external Arduino.

Run this once during setup (e.g. over SSH/App Lab console) before running
main.py for real use - it writes effort_calibration.json and calibration.json
into this directory, which main.py reads on startup.

OPEN RISK: not yet validated against real hardware - see plan file. The
sample-collection mechanics (countdown, live bar display) are unchanged from
the original; only the data source changed from pyserial to Bridge.
"""

import json
import os
import queue
import time
from datetime import datetime

import numpy as np

from arduino.app_utils import Bridge

CALIBRATION_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "effort_calibration.json")
MAIN_CALIBRATION_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration.json")

# Bounded queue of (raw, envelope) tuples fed by the Bridge "emg_sample" handler.
_sample_queue: "queue.Queue[tuple[int, int]]" = queue.Queue(maxsize=5000)


def _on_emg_sample(raw_signal, envelope):
    try:
        _sample_queue.put_nowait((raw_signal, envelope))
    except queue.Full:
        pass  # drop samples if the collector isn't draining fast enough


def collect_samples(duration, description, target_level=None):
    """Collect EMG envelope samples for `duration` seconds via Bridge, with live display."""
    print(f"\n{'='*60}")
    print(f">>> {description}")
    if target_level:
        print(f"    TARGET: {target_level}")
    print(f"    Collecting for {duration} seconds...")
    print("=" * 60)

    # Countdown
    for i in range(3, 0, -1):
        print(f"    Starting in {i}...")
        time.sleep(1)
    print("    GO!")

    # Drain any stale samples queued during the countdown
    while not _sample_queue.empty():
        try:
            _sample_queue.get_nowait()
        except queue.Empty:
            break

    samples = []
    start = time.time()
    last_print = start
    max_seen = 0

    while time.time() - start < duration:
        try:
            _raw, envelope = _sample_queue.get(timeout=0.5)
        except queue.Empty:
            continue

        samples.append(envelope)
        if envelope > max_seen:
            max_seen = envelope

        if time.time() - last_print >= 0.1:
            elapsed = time.time() - start
            remaining = duration - elapsed
            bar_width = min(50, envelope // 3)
            bar = '█' * bar_width

            if envelope < 20:
                status, color = "MINIMAL ", "\033[90m"
            elif envelope < 50:
                status, color = "LIGHT   ", "\033[92m"
            elif envelope < 100:
                status, color = "MODERATE", "\033[93m"
            else:
                status, color = "STRONG! ", "\033[91m"
            reset = "\033[0m"

            print(f"\r    [{remaining:4.1f}s] {color}{status}{reset} Env: {envelope:4d} |{bar:<50}| Max: {max_seen:4d}", end='', flush=True)
            last_print = time.time()

    print("\n    ✓ Collection complete!")
    return samples


def analyze_level(samples, level_name):
    """Analyze samples from one effort level (unchanged from original)."""
    if not samples:
        return None

    arr = np.array(samples)
    result = {
        'mean': float(np.mean(arr)),
        'std': float(np.std(arr)),
        'median': float(np.median(arr)),
        'p5': float(np.percentile(arr, 5)),
        'p50': float(np.percentile(arr, 50)),
        'p95': float(np.percentile(arr, 95)),
        'max': float(np.max(arr)),
        'n_samples': len(arr)
    }

    print(f"\n    {level_name} Results:")
    print(f"      Mean:   {result['mean']:.1f}")
    print(f"      Median: {result['median']:.1f}")
    print(f"      P95:    {result['p95']:.1f}")
    print(f"      Max:    {result['max']:.1f}")

    return result


def main():
    print("\n" + "=" * 60)
    print("       EFFORT-BASED EMG CALIBRATION (UNO Q)")
    print("=" * 60)
    print()
    print("This tool calibrates your EMG for EFFORT-BASED assistance.")
    print()
    print("You will perform 4 exercises:")
    print("  1. BASELINE   - Arm relaxed at side (5 seconds)")
    print("  2. LIGHT      - Hold arm up against gravity only (5 seconds)")
    print("  3. MODERATE   - Push gently against resistance (5 seconds)")
    print("  4. MAXIMUM    - Full bicep contraction (5 seconds)")
    print()
    print("This establishes your personal effort thresholds.")
    print()

    Bridge.provide("emg_sample", _on_emg_sample)
    print("Registered 'emg_sample' handler. Waiting briefly for the link to settle...")
    time.sleep(2)

    print("Warming up sensor...")
    warmup_deadline = time.time() + 1.0
    while time.time() < warmup_deadline:
        try:
            _sample_queue.get(timeout=0.1)
        except queue.Empty:
            pass

    input("\nPress ENTER when ready to begin calibration...")

    # ============ BASELINE ============
    print("\n" + "-" * 60)
    print("STEP 1/4: BASELINE (Relaxed)")
    print("-" * 60)
    print("Let your arm hang relaxed at your side.")
    print("Do not flex or tense the muscle.")
    input("Press ENTER when ready...")
    baseline_samples = collect_samples(5, "Collecting BASELINE", "Keep arm completely relaxed")
    baseline = analyze_level(baseline_samples, "Baseline")

    # ============ LIGHT EFFORT ============
    print("\n" + "-" * 60)
    print("STEP 2/4: LIGHT EFFORT (~30% effort)")
    print("-" * 60)
    print("Hold your forearm at 90 degrees against gravity only.")
    print("NO resistance - just supporting the weight of your arm.")
    input("Press ENTER when ready...")
    light_samples = collect_samples(5, "Collecting LIGHT EFFORT", "Hold arm at 90° - gravity only")
    light = analyze_level(light_samples, "Light Effort")

    # ============ MODERATE EFFORT ============
    print("\n" + "-" * 60)
    print("STEP 3/4: MODERATE EFFORT (~50% effort)")
    print("-" * 60)
    print("Push UP against gentle resistance (other hand or object).")
    input("Press ENTER when ready...")
    moderate_samples = collect_samples(5, "Collecting MODERATE EFFORT", "Push against resistance ~50% max")
    moderate = analyze_level(moderate_samples, "Moderate Effort")

    # ============ MAXIMUM EFFORT ============
    print("\n" + "-" * 60)
    print("STEP 4/4: MAXIMUM EFFORT (100% effort)")
    print("-" * 60)
    print("Contract your bicep as HARD as possible!")
    input("Press ENTER when ready...")
    max_samples = collect_samples(5, "Collecting MAXIMUM EFFORT", "Contract as HARD as possible!")
    maximum = analyze_level(max_samples, "Maximum Effort")

    Bridge.unprovide("emg_sample")

    # ============ COMPUTE THRESHOLDS (unchanged from original) ============
    print("\n" + "=" * 60)
    print("COMPUTING EFFORT THRESHOLDS")
    print("=" * 60)

    baseline_val = baseline['p95']
    light_val = light['p95']
    moderate_val = moderate['p95']
    max_val = maximum['p95']

    dynamic_range = max_val - baseline_val

    if dynamic_range < 10:
        print("\nWARNING: Very small dynamic range detected!")
        print("Check sensor placement and try again.")
        return

    light_normalized = (light_val - baseline_val) / dynamic_range
    moderate_normalized = (moderate_val - baseline_val) / dynamic_range

    print(f"\n  Dynamic Range: {baseline_val:.1f} → {max_val:.1f} ({dynamic_range:.1f})")
    print(f"\n  Effort Thresholds (normalized 0-1):")
    print(f"    Light:    {light_normalized:.2f} ({light_normalized*100:.0f}% of max)")
    print(f"    Moderate: {moderate_normalized:.2f} ({moderate_normalized*100:.0f}% of max)")

    calibration = {
        "baseline_p95": baseline_val,
        "light_p95": light_val,
        "moderate_p95": moderate_val,
        "max_p95": max_val,
        "effort_threshold_light": float(np.clip(light_normalized, 0.15, 0.45)),
        "effort_threshold_moderate": float(np.clip(moderate_normalized, 0.35, 0.65)),
        "effort_threshold_high": 0.70,
        "emg_baseline": baseline_val,
        "emg_mvc": max_val,
        "calibration_date": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "raw_data": {
            "baseline": baseline,
            "light": light,
            "moderate": moderate,
            "maximum": maximum
        }
    }

    with open(CALIBRATION_FILE, 'w') as f:
        json.dump(calibration, f, indent=2)
    print(f"\n✓ Calibration saved to {CALIBRATION_FILE}")

    main_cal = {
        "emg_baseline": baseline_val,
        "emg_mvc": max_val,
        "angle_min": 0,
        "angle_max": 120,
        "smoothing_alpha": 0.1,
        "calibration_date": calibration["calibration_date"]
    }
    with open(MAIN_CALIBRATION_FILE, 'w') as f:
        json.dump(main_cal, f, indent=2)
    print(f"✓ Updated {MAIN_CALIBRATION_FILE}")

    print("\n" + "=" * 60)
    print("CALIBRATION COMPLETE")
    print("=" * 60)
    print("\nRun 'python main.py' to start the controller!")


if __name__ == "__main__":
    main()
