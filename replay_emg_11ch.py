#!/usr/bin/env python3
"""
11-channel EMG replay for on-device gait phase inference validation.

Runs on the Mac (dry-run) or on the board (latency benchmark).
Streams recorded 11-channel EMG windows from a Camargo HDF5 file through
GaitPhaseClassifier, measuring inference latency and reporting gait phase
predictions — no Bridge/MCU connection required.

This is the Phase 2 equivalent of replay_emg.py: instead of feeding single-
channel envelope values into the MCU via Bridge.call("inject_sample"), it
feeds 11-channel windows directly into the on-device TFLite classifier to
prove the inference pipeline works end-to-end before wiring it into main.py.

Usage:
  # Mac dry-run (auto-finds a Camargo file):
  python replay_emg_11ch.py

  # Explicit file, more windows, benchmark mode:
  python replay_emg_11ch.py --data 1_data/camargo_test/AB06_treadmill_01.h5 \\
                             --windows 100 --benchmark

  # On the board (inside the App container):
  python replay_emg_11ch.py --data /home/arduino/data/AB06_treadmill_01.h5 \\
                             --benchmark

Environment:
  GAIT_MODEL_DIR  Override path to directory containing model + scaler files.
                  Defaults to 3_models/ at the repo root (Mac) or the app
                  directory (board, where the files are deployed alongside this
                  script).
"""

import argparse
import os
import sys
import time
from pathlib import Path

import numpy as np

# Allow running from repo root or from the unoq_port directory
_HERE = Path(__file__).parent
sys.path.insert(0, str(_HERE))

from gait_inference_unoq import GaitPhaseClassifier, PHASE_NAMES, WINDOW_SAMPLES, N_CHANNELS

_REPO_ROOT = _HERE.parents[2] if len(_HERE.parents) > 2 else _HERE


def _find_default_data() -> Path:
    """Find a Camargo HDF5 file automatically."""
    for candidate_dir in [
        _REPO_ROOT / "1_data" / "camargo_test",
        _REPO_ROOT / "1_data" / "camargo_local",
        _REPO_ROOT / "1_data",
    ]:
        files = sorted(candidate_dir.glob("*.h5")) if candidate_dir.exists() else []
        if files:
            return files[0]
    # Broader search
    all_h5 = list((_REPO_ROOT / "1_data").rglob("*.h5"))
    camargo = [p for p in all_h5 if any(x in str(p) for x in ("AB0", "camargo_test", "camargo_local"))]
    if camargo:
        return sorted(camargo)[0]
    raise FileNotFoundError(
        "No Camargo HDF5 data found. Pass --data explicitly or set up 1_data/."
    )


def run_replay(
    data_path: Path,
    n_windows: int,
    overlap: float,
    rate_hz: float,
    benchmark: bool,
    single_channel: bool,
):
    import h5py
    import warnings

    with h5py.File(data_path, "r") as f:
        key = "data" if "data" in f else ("emg" if "emg" in f else list(f.keys())[0])
        raw = f[key][:].astype(np.float32)

    print(f"Data: {data_path.name}  shape={raw.shape}  key='{key}'")

    n_samples, n_ch_data = (raw.shape[0], raw.shape[1]) if raw.ndim == 2 else (raw.shape[0], 1)

    if n_ch_data < N_CHANNELS:
        print(f"NOTE: data has {n_ch_data} channel(s), replicating to {N_CHANNELS} (accuracy meaningless, latency valid)")
        if raw.ndim == 1:
            raw = raw[:, np.newaxis]
        raw = np.repeat(raw, N_CHANNELS, axis=1)
        single_channel = True
    elif single_channel:
        raw = np.repeat(raw[:, :1], N_CHANNELS, axis=1)

    clf = GaitPhaseClassifier(single_channel_mode=False)

    # Simulate the expected sampling rate for pacing
    stride = int(WINDOW_SAMPLES * (1.0 - overlap))
    if stride < 1:
        stride = 1

    max_start = n_samples - WINDOW_SAMPLES
    starts = list(range(0, max_start, stride))[:n_windows]

    if not starts:
        print(f"ERROR: not enough samples ({n_samples}) for even one {WINDOW_SAMPLES}-sample window.")
        sys.exit(1)

    print(f"Running {len(starts)} windows  stride={stride}  overlap={overlap*100:.0f}%")
    if not benchmark:
        print(f"{'Win':>4}  {'Phase':>22}  {'Conf':>6}  {'Latency':>9}")
        print("-" * 50)

    times = []
    phase_counts: dict = {}

    for i, start in enumerate(starts):
        window = raw[start : start + WINDOW_SAMPLES]

        t0 = time.perf_counter()
        phase, conf = clf.predict(window)
        elapsed_ms = (time.perf_counter() - t0) * 1000

        times.append(elapsed_ms)
        phase_counts[phase] = phase_counts.get(phase, 0) + 1

        if not benchmark:
            print(f"{i:4d}  {PHASE_NAMES[phase]:>22}  {conf:6.3f}  {elapsed_ms:7.1f}ms")

        # Pace to the real-time rate if requested (useful on-device to mimic live streaming)
        if rate_hz > 0 and i < len(starts) - 1:
            next_start = starts[i + 1]
            samples_between = next_start - start
            real_time_s = samples_between / rate_hz
            elapsed_s = (time.perf_counter() - t0)
            sleep = real_time_s - elapsed_s
            if sleep > 0:
                time.sleep(sleep)

    # Summary
    print(f"\n{'='*55}")
    print(f"Delegate:  {clf.delegate}")
    print(f"Windows:   {len(times)}")
    print(f"Latency — mean={np.mean(times):.1f}ms  P50={np.percentile(times,50):.1f}ms  "
          f"P95={np.percentile(times,95):.1f}ms  max={np.max(times):.1f}ms")
    print(f"Phase distribution:")
    for p, c in sorted(phase_counts.items()):
        bar = "█" * int(c / len(times) * 30)
        print(f"  {p}: {PHASE_NAMES[p]:22s} {c:4d} ({c/len(times)*100:5.1f}%)  {bar}")

    target_ms = 100.0
    headroom = target_ms - np.percentile(times, 95)
    if headroom > 0:
        print(f"\n✓ P95 latency is {np.percentile(times,95):.1f}ms — {headroom:.0f}ms headroom before 100ms target")
    else:
        print(f"\n✗ P95 latency {np.percentile(times,95):.1f}ms EXCEEDS 100ms target by {-headroom:.0f}ms")


def main():
    parser = argparse.ArgumentParser(description="11-channel EMG replay for on-device gait phase inference")
    parser.add_argument("--data", default=None, help="Path to 11-ch EMG HDF5 file")
    parser.add_argument("--windows", type=int, default=50, help="Number of windows to infer (default 50)")
    parser.add_argument("--overlap", type=float, default=0.5, help="Window overlap fraction 0-1 (default 0.5)")
    parser.add_argument("--rate", type=float, default=0, help="Sampling rate Hz for real-time pacing (0=as-fast-as-possible)")
    parser.add_argument("--benchmark", action="store_true", help="Suppress per-window output, show summary only")
    parser.add_argument("--single-channel", action="store_true", help="Force single-channel replication mode")
    args = parser.parse_args()

    data_path = Path(args.data) if args.data else _find_default_data()
    print(f"[replay_emg_11ch] data={data_path}")

    run_replay(
        data_path=data_path,
        n_windows=args.windows,
        overlap=args.overlap,
        rate_hz=args.rate,
        benchmark=args.benchmark,
        single_channel=args.single_channel,
    )


if __name__ == "__main__":
    main()
