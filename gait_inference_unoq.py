#!/usr/bin/env python3
"""
Gait Phase Classifier — on-device TFLite inference for Arduino UNO Q (QRB2210).

Model:  phase_detector_11ch_fp16_static.tflite  (1.5 MB FP16, CNN-LSTM)
Input:  (1, 1000, 11) — 1000-sample window @ 150 Hz across 11 EMG channels
Output: (1, 8) — softmax probabilities over 8 gait phases

NOTE on the static model vs the original:
  The original phase_detector_11ch_fp16.tflite was built with recurrent_dropout>0,
  which forces TFLite to use FlexOps (SELECT_TF_OPS). The Qualcomm AI Engine / LiteRT
  runtime on the QRB2210 does not support FlexOps out of the box.
  phase_detector_11ch_fp16_static.tflite was re-converted with unroll=True on the
  LSTM layers, producing a standard-ops-only model at identical accuracy.

GPU delegate:
  On the QRB2210 the Adreno GPU delegate is tried first; if it fails (driver version
  mismatch, permission issue, etc.) we fall back to CPU-XNNPACK. Both paths are
  correct; the delegate used is logged at startup.

Running standalone (Mac dry-run / integration test):
  python gait_inference_unoq.py --data PATH_TO_CAMARGO.h5 [--windows N] [--benchmark]

Used from main.py (Phase 2 integration — not yet wired):
  from gait_inference_unoq import GaitPhaseClassifier
  clf = GaitPhaseClassifier()
  phase, conf = clf.update(raw_signal, envelope)  # returns None until buffer filled
"""

import argparse
import os
import pickle
import sys
import time
import warnings
from collections import deque
from pathlib import Path
from typing import Optional, Tuple

import numpy as np

# ---------------------------------------------------------------------------
# Paths — all relative to this file so the module deploys alongside the app
# ---------------------------------------------------------------------------
_HERE = Path(__file__).parent
# On the Mac: this file is at 5_hardware/demos/unoq_port/ → root is 3 levels up.
# On the board: this file is at /app/ → no repo structure, so GAIT_MODEL_DIR must
# be set, or the model/scaler sit alongside this file (same dir = /app/).
_REPO_ROOT = _HERE.parents[2] if len(_HERE.parents) > 2 else _HERE

# Model and scaler live in 3_models/ at the repo root on the Mac.
# When deployed to the board at /app/, the files sit in the same dir as this script.
_default_model_dir = _REPO_ROOT / "3_models" if (_REPO_ROOT / "3_models").exists() else _HERE
_MODEL_DIR = Path(os.environ.get("GAIT_MODEL_DIR", _default_model_dir))
MODEL_PATH   = _MODEL_DIR / "phase_detector_11ch_fp16_static.tflite"
SCALER_PATH  = _MODEL_DIR / "scaler_11ch.pkl"

PHASE_NAMES = [
    "Initial Contact",
    "Loading Response",
    "Mid Stance",
    "Terminal Stance",
    "Pre Swing",
    "Initial Swing",
    "Mid Swing",
    "Terminal Swing",
]

# Model expects 1000 samples at 150 Hz; we buffer Bridge EMG notifications at
# 50 Hz (after MCU decimation). At 50 Hz it takes 20 s to fill a 1000-sample
# window — too slow for real-time. See NOTE in predict() about rate mismatch.
WINDOW_SAMPLES = 1000
N_CHANNELS     = 11


def _load_interpreter(model_path: Path):
    """Load TFLite interpreter, trying Adreno GPU delegate first."""
    try:
        from ai_edge_litert import interpreter as litert
        from ai_edge_litert.interpreter import Interpreter

        # Try GPU (Adreno) delegate — only available on the QRB2210 board
        try:
            from ai_edge_litert.interpreter import load_delegate
            gpu_delegate = load_delegate("libGPUDelegate.so")
            interp = Interpreter(
                model_path=str(model_path),
                experimental_delegates=[gpu_delegate],
            )
            interp.allocate_tensors()
            print("[gait_inference] delegate: Adreno GPU")
            return interp, "gpu"
        except Exception:
            pass  # GPU delegate not available (Mac dev, or driver mismatch)

        interp = Interpreter(model_path=str(model_path))
        interp.allocate_tensors()
        print("[gait_inference] delegate: CPU (XNNPACK)")
        return interp, "cpu"

    except ImportError:
        pass

    # Fallback: full TensorFlow runtime (Mac dev environment)
    import tensorflow as tf
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        interp = tf.lite.Interpreter(model_path=str(model_path))
    interp.allocate_tensors()
    print("[gait_inference] delegate: TF CPU (dev mode)")
    return interp, "tf_cpu"


class GaitPhaseClassifier:
    """
    Wraps the 11-channel gait phase TFLite model with a rolling sample buffer.

    Intended use: call update() on every EMG sample arriving over Bridge.
    Returns a (phase_index, confidence) prediction every INFER_EVERY_N samples
    once the buffer is filled. Returns None in between.

    NOTE on channel mismatch: when a live 1-channel BioAmp is the only source,
    pass a (raw, envelope) pair and set single_channel_mode=True in __init__.
    That replicates A0 to all 11 channels as a placeholder — inference will run
    but gait-phase accuracy is meaningless. This is useful only for latency
    benchmarking until multi-channel hardware exists.
    """

    def __init__(
        self,
        model_path: Path = MODEL_PATH,
        scaler_path: Path = SCALER_PATH,
        infer_every_n: int = 50,
        single_channel_mode: bool = False,
    ):
        if not model_path.exists():
            raise FileNotFoundError(
                f"TFLite model not found: {model_path}\n"
                f"Set GAIT_MODEL_DIR env var or copy phase_detector_11ch_fp16_static.tflite there."
            )
        if not scaler_path.exists():
            raise FileNotFoundError(f"Scaler not found: {scaler_path}")

        self._interp, self._delegate = _load_interpreter(model_path)
        self._inp = self._interp.get_input_details()[0]
        self._out = self._interp.get_output_details()[0]

        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            with open(scaler_path, "rb") as f:
                self._scaler = pickle.load(f)

        self._buffer: deque = deque(maxlen=WINDOW_SAMPLES)
        self._sample_count = 0
        self._infer_every_n = infer_every_n
        self._single_channel_mode = single_channel_mode
        self._last_result: Optional[Tuple[int, float]] = None

        print(
            f"[gait_inference] model loaded  delegate={self._delegate}  "
            f"single_ch={single_channel_mode}  infer_every={infer_every_n} samples"
        )

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def update(
        self,
        sample: np.ndarray,
    ) -> Optional[Tuple[int, float]]:
        """
        Feed one 11-channel EMG sample (shape (11,)) into the rolling buffer.

        Returns (phase_index, confidence) every infer_every_n samples once the
        buffer has WINDOW_SAMPLES entries, otherwise returns None.

        For single_channel_mode pass a scalar or shape-(1,) array; it is
        replicated to 11 channels automatically.
        """
        if self._single_channel_mode:
            val = float(np.asarray(sample).flat[0])
            sample = np.full(N_CHANNELS, val, dtype=np.float32)
        else:
            sample = np.asarray(sample, dtype=np.float32).reshape(N_CHANNELS)

        self._buffer.append(sample)
        self._sample_count += 1

        if (
            len(self._buffer) == WINDOW_SAMPLES
            and self._sample_count % self._infer_every_n == 0
        ):
            self._last_result = self._infer()

        return self._last_result

    def predict(self, window: np.ndarray) -> Tuple[int, float]:
        """
        Run inference on a pre-assembled (1000, 11) or (1, 1000, 11) window.
        Applies the scaler. Returns (phase_index, confidence).
        """
        window = np.asarray(window, dtype=np.float32)
        if window.ndim == 3:
            window = window[0]
        assert window.shape == (WINDOW_SAMPLES, N_CHANNELS), \
            f"Expected ({WINDOW_SAMPLES}, {N_CHANNELS}), got {window.shape}"

        window_scaled = self._scaler.transform(window)[np.newaxis, ...]
        self._interp.set_tensor(self._inp["index"], window_scaled)
        self._interp.invoke()
        output = self._interp.get_tensor(self._out["index"])[0]

        phase = int(np.argmax(output))
        conf  = float(output[phase])
        return phase, conf

    @property
    def delegate(self) -> str:
        return self._delegate

    @property
    def last_result(self) -> Optional[Tuple[int, float]]:
        return self._last_result

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _infer(self) -> Tuple[int, float]:
        window = np.array(self._buffer, dtype=np.float32)  # (1000, 11)
        return self.predict(window)


# ---------------------------------------------------------------------------
# Standalone CLI — dry-run / latency benchmark
# ---------------------------------------------------------------------------

def _cli():
    parser = argparse.ArgumentParser(description="Gait phase inference dry-run")
    parser.add_argument("--data", default=None, help="Path to 11-ch EMG HDF5 file")
    parser.add_argument("--windows", type=int, default=20, help="Windows to infer")
    parser.add_argument("--benchmark", action="store_true", help="Latency benchmark mode")
    args = parser.parse_args()

    clf = GaitPhaseClassifier()

    # Load data
    if args.data:
        data_path = Path(args.data)
    else:
        # Find a Camargo file automatically
        candidates = list((_REPO_ROOT / "1_data").rglob("*.h5"))
        camargo = [p for p in candidates if "camargo_test" in str(p) or "AB0" in p.name]
        if not camargo:
            print("No --data provided and no Camargo HDF5 found. Exiting.")
            sys.exit(1)
        data_path = camargo[0]
        print(f"Auto-selected data: {data_path}")

    import h5py
    with h5py.File(data_path, "r") as f:
        key = "data" if "data" in f else "emg"
        raw = f[key][:].astype(np.float32)

    n_samples = raw.shape[0]
    n_ch      = raw.shape[1] if raw.ndim == 2 else 1
    print(f"Data: {data_path.name}  shape={raw.shape}")

    if n_ch < N_CHANNELS:
        print(f"NOTE: data has {n_ch} ch, replicating to {N_CHANNELS} (single_channel_mode)")
        raw = np.repeat(raw if raw.ndim == 2 else raw[:, np.newaxis], N_CHANNELS, axis=1)

    # Warmup
    window = raw[:WINDOW_SAMPLES]
    for _ in range(5):
        clf.predict(window)

    # Run windows
    times = []
    results = []
    for i in range(args.windows):
        start_idx = i * (WINDOW_SAMPLES // 2)  # 50% overlap
        end_idx   = start_idx + WINDOW_SAMPLES
        if end_idx > n_samples:
            break
        w = raw[start_idx:end_idx]
        t0 = time.perf_counter()
        phase, conf = clf.predict(w)
        elapsed_ms = (time.perf_counter() - t0) * 1000
        times.append(elapsed_ms)
        results.append((phase, conf))
        if not args.benchmark:
            print(f"  window {i:3d}: phase={phase} ({PHASE_NAMES[phase]:20s})  conf={conf:.3f}  {elapsed_ms:.1f}ms")

    if times:
        print(f"\nLatency ({clf.delegate}) — "
              f"mean={np.mean(times):.1f}ms  "
              f"P50={np.percentile(times,50):.1f}ms  "
              f"P95={np.percentile(times,95):.1f}ms  "
              f"min={np.min(times):.1f}ms  max={np.max(times):.1f}ms  "
              f"n={len(times)}")
        phase_counts = {}
        for p, _ in results:
            phase_counts[p] = phase_counts.get(p, 0) + 1
        print("Phase distribution:", {PHASE_NAMES[p]: c for p, c in sorted(phase_counts.items())})


if __name__ == "__main__":
    _cli()
