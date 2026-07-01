# Stark EXO — ExoGait

**EMG-based assist-as-needed gait controller for lower-limb exoskeletons, running fully on-device on an Arduino UNO Q — no PC required.**

[![Arduino](https://img.shields.io/badge/Arduino-UNO%20Q-00878F?logo=arduino)](https://docs.arduino.cc/hardware/uno-q/)
[![Platform](https://img.shields.io/badge/Platform-STM32U585%20%2B%20QRB2210-blueviolet)](https://docs.arduino.cc/hardware/uno-q/)
[![License](https://img.shields.io/badge/License-MIT-green)](LICENSE)
[![Status](https://img.shields.io/badge/Status-Phase%204%20Live-brightgreen)](SESSION_STATUS.md)

---

## What is this?

Stark EXO ports a clinical EMG exoskeleton controller from a three-machine setup (Mac + Arduino Uno + Raspberry Pi) onto a single [Arduino UNO Q](https://docs.arduino.cc/hardware/uno-q/) board — which combines an STM32U585 microcontroller and a QRB2210 Linux SoC on the same PCB. Everything runs on one board: EMG sampling, IIR bandpass filtering, envelope detection, effort estimation, TFLite gait-phase inference, servo control, and a live browser dashboard streamed over WiFi.

This is part of a PhD project on EMG-based gait phase detection and assist-as-needed control for lower-limb exoskeletons.

---

## Live Dashboard

The board runs a self-contained web dashboard — open it from any phone or laptop on the same WiFi network, no app required.

```
http://<board-ip>:8887/
```

```
┌─────────────────────────────────────────────────────────────────┐
│  STARKEXO  Neural Exoskeleton Control System      Tue 01 Jul    │
│                                            ● Live  Arduino UNO Q│
├────────────────────┬────────────────────────────────────────────┤
│  EMG SIGNAL        │  EFFORT LEVEL          EXPONENTIAL ASSIST  │
│  RAW ENVELOPE      │                                            │
│                    │  0.87                                      │
│  312  ADC          │  ████████████████████░░░  HIGH             │
│  Peak 389          │  ○ Minimal  ○ Low  ○ Moderate  ● High     │
│  ~~~~~~~~~~~~~~~~~ │  ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~ │
│  ~~▄▄▄~~▄▄▄~~~~~~~ │  ~~~~~~~~~~~~~~~~~~~~~~~~~▄▄▄▄▄▄~~~~~~~~~~ │
├────────────────────┼────────────────────────────────────────────┤
│  GAIT PHASE        │  SERVO OUTPUT          ASSIST %            │
│  TFLite            │                                            │
│  Mid Stance        │  87%           ╭──────────╮               │
│  Confidence  91%   │          ╭─────╯    87%    ╰─────╮         │
│  Phase  3/8        │          │                       │         │
│  ┌──┐ ┌──┐ ┌──┐   │          ╰───────────────────────╯         │
│  │IC│ │LR│ │MS│●  │  Assist 87%  Fatigue FRESH  Delegate cpu   │
│  ├──┤ ├──┤ ├──┤   │                                            │
│  │TS│ │PS│ │IS│   │                                            │
└────────────────────┴────────────────────────────────────────────┘
  ● Arduino UNO Q  EMG EXG Pill @ 3.3V  Model CNN-LSTM FP16  ~51ms
```

Four live panels:
- **EMG Signal** — raw ADC envelope with scrolling sparkline
- **Effort Level** — normalized 0–1 effort with zone indicator (minimal / low / moderate / high)
- **Gait Phase** — TFLite CNN-LSTM inference across 8 walking phases, with confidence
- **Servo Output** — arc gauge showing current assist percentage

---

## Architecture

```mermaid
flowchart TD
    A["BioAmp EXG Pill\n(EMG sensor, 3.3V)"] -->|"analog signal\n0–3.3V → A0/PA4"| B

    subgraph MCU["STM32U585 MCU — arduino:zephyr"]
        B["ADC @ 500 Hz"]
        B --> C["Butterworth IIR\n74.5–149.5 Hz bandpass"]
        C --> D["Envelope detector\n64-sample running avg"]
        D --> E["Servo PWM\nD9 / TIM4_CH3"]
        D --> F["Bridge.notify(emg_sample)\n@ 50 Hz (decimated)"]
        G["Bridge RPC handlers\nset_assistance, emergency_stop\nresume, manual_servo, inject_sample"]
        G -->|"target_assistance\n0–100%"| E
        H["LED Matrix 8×13\nbreathing idle / bar chart\n/ flash on e-stop"]
    end

    subgraph Linux["QRB2210 Linux SoC — Debian 13 / aarch64"]
        I["dashboard_server.py\nBridge.provide(emg_sample)"]
        I --> J["ExponentialAssistanceController\neffort estimation\nassist curve"]
        J -->|"Bridge.notify(set_assistance)\n@ 50 Hz"| G
        I --> K["GaitPhaseClassifier\nTFLite CNN-LSTM FP16\n1000-sample × 11ch window\n~51ms inference"]
        K -->|"phase + confidence"| L
        J --> L["WebSocket\n~10 Hz JSON"]
        L --> M["Browser Dashboard\nHTTP :8887 / WS :8888"]
    end

    E -->|PWM| N["Servo\n5V / VBUS"]
    M -->|WiFi| O["Phone / Mac\nhttp://board-ip:8887"]
```

### Communication path

The MCU and Linux SoC are **not** connected over USB Serial. They talk over Arduino's **Bridge RPC** (`Arduino_RouterBridge.h` on the MCU / `arduino.app_utils` in Python) — a msgpack-RPC mechanism running over an internal UART (`Serial1` / `/dev/ttyHS1`). This is the most important architectural difference from a classic Arduino setup. See [LEARNINGS.md §8](LEARNINGS.md) for the full ground-truth API.

---

## Hardware

| Component | Part | Notes |
|---|---|---|
| Board | [Arduino UNO Q](https://docs.arduino.cc/hardware/uno-q/) (ABX00162) | STM32U585 MCU + QRB2210 Linux SoC |
| EMG sensor | BioAmp EXG Pill | 3.3V supply — **do not use 5V** (STM32 ADC is not 5V-tolerant) |
| Servo | Any standard PWM servo | Powered from VBUS/5V, signal on D9 |
| Cable | USB-C | For `adb` / flashing / power |

**BioAmp EXG Pill wiring:**
- OUT → A0 (JANALOG, PA4)
- VCC → **+3V3 OUT** on JANALOG pin 4 (NOT 5V/VBUS)
- GND → GND

> ⚠️ The BioAmp Patchy requires minimum 4.5V — it won't work from UNO Q's 3.3V rail. Use the EXG Pill (supports 3.3V) or power the Patchy externally.

**Servo wiring:**
- Signal → D9 (PB8)
- VCC → JMISC 5V_USB or external supply
- GND → GND

---

## Repository structure

```
effort_assist_firmware_unoq/
  effort_assist_firmware_unoq.ino  ← MCU sketch (STM32U585, arduino:zephyr)

dashboard_server.py    ← Linux app: Bridge + gait inference + live web dashboard (MAIN ENTRYPOINT)
main.py                ← Headless variant (no dashboard) — useful for dev/testing
effort_assist_controller.py   ← ExponentialAssistanceController (pure control law, no I/O)
gait_inference_unoq.py        ← GaitPhaseClassifier: TFLite CNN-LSTM, GPU delegate fallback
effort_calibration_unoq.py    ← Interactive 4-step EMG calibration
replay_emg.py          ← Single-channel replay (prove Phase 1 pipeline without sensor)
replay_emg_11ch.py     ← 11-channel gait inference replay / latency benchmark
visualize_board.py     ← Mac-side live matplotlib plot (reads board logs over adb)

matrix_test/matrix_test.ino           ← Standalone LED matrix proof-of-concept
benchtest/benchtest.ino               ← Early experiment, superseded
servo_controller_direct_unoq/         ← Early direct-Serial port, superseded

LEARNINGS.md      ← All hardware/toolchain gotchas with root causes and fixes
SESSION_STATUS.md ← Current hardware state, measured latency, next steps
```

---

## Getting started

### 1. Prerequisites

```bash
# Arduino core for UNO Q (bundles Arduino_RouterBridge, Arduino_LED_Matrix, Servo)
arduino-cli core install arduino:zephyr

# adb — for deploying to the board and SSH-free shell access
# macOS:
brew install android-platform-tools
```

Python packages (for Mac-side tools only — `visualize_board.py`):
```bash
pip install matplotlib
```

Python packages on the board (inside the App container — pre-installed in App Lab):
```bash
pip install arduino-app-utils websockets numpy
# TFLite runtime — use ai-edge-litert on QRB2210:
pip install ai-edge-litert
```

### 2. Connect the board

```bash
adb devices -l
# Should show: UNO_Q_<serial>  device  model:Arduino_UNO_Q
```

### 3. Create the app on-board (one time)

```bash
adb shell "TMPDIR=/tmp arduino-app-cli app new effort_assist"
```

### 4. Push files

```bash
# Firmware
adb push effort_assist_firmware_unoq/effort_assist_firmware_unoq.ino \
    /home/arduino/ArduinoApps/effort_assist/sketch/sketch.ino

# Python app (all scripts)
adb push dashboard_server.py main.py effort_assist_controller.py \
    gait_inference_unoq.py effort_calibration_unoq.py \
    replay_emg.py replay_emg_11ch.py \
    /home/arduino/ArduinoApps/effort_assist/python/

# TFLite model and scaler (copy from 3_models/ in this repo)
adb push 3_models/phase_detector_11ch_fp16_static.tflite \
    /home/arduino/ArduinoApps/effort_assist/python/
adb push 3_models/scaler_11ch.pkl \
    /home/arduino/ArduinoApps/effort_assist/python/
```

### 5. Deploy (reliable sequence)

> Always use this three-step sequence. `arduino-app-cli app restart` can silently skip a reflash if its cache thinks nothing changed. See [LEARNINGS.md §3](LEARNINGS.md).

```bash
adb shell "TMPDIR=/tmp arduino-app-cli app stop /home/arduino/ArduinoApps/effort_assist"
adb shell "TMPDIR=/tmp arduino-app-cli app clean-cache /home/arduino/ArduinoApps/effort_assist"
adb shell "TMPDIR=/tmp arduino-app-cli app start /home/arduino/ArduinoApps/effort_assist"
```

### 6. Open the dashboard

```bash
# Get the board's WiFi IP
adb shell "ip addr show wlan0 | grep 'inet '"

# Then open in any browser:
open http://<board-ip>:8887/
```

---

## Running specific tools

### Live matplotlib plot (Mac-side)

```bash
python visualize_board.py
```

Reads board logs over `adb`, plots effort/servo/EMG in real time in a matplotlib window. Background-threaded so the GUI stays responsive. See [LEARNINGS.md §11](LEARNINGS.md) for why the threading matters.

### EMG calibration

Run inside the board's App container:
```bash
docker exec effort_assist-main-1 python /app/python/effort_calibration_unoq.py
```

Four-step interactive protocol (rest → light → moderate → maximum contraction). Writes `effort_calibration.json` for `dashboard_server.py` to load on next start.

### Replay single-channel EMG (Phase 1 test — no sensor needed)

```bash
docker exec effort_assist-main-1 python /app/python/replay_emg.py
```

Injects recorded EMG data through the MCU's real `inject_sample` RPC handler, exercising the full filter → envelope → servo pipeline without a physical sensor.

### Benchmark 11-channel gait inference (Phase 2)

```bash
# Mac dry-run:
python replay_emg_11ch.py --data path/to/camargo.h5 --windows 50

# On the board (inside container):
docker exec effort_assist-main-1 python /app/python/replay_emg_11ch.py --benchmark
```

Measured latency on QRB2210 (XNNPACK delegate, 2026-06-30):

| P50 | P95 | Max | Headroom vs 100ms |
|-----|-----|-----|-------------------|
| 50.7 ms | 51.0 ms | 91.4 ms | **49 ms** |

### Emergency stop

```bash
adb shell "docker exec effort_assist-main-1 python -c \
    \"from arduino.app_utils import Bridge; Bridge.call('emergency_stop')\""
```

---

## Calibration values (EXG Pill, bicep, 2026-07-01)

| Parameter | Value |
|-----------|-------|
| `EMG_BASELINE` | 10 |
| `EMG_MVC` | 450 |
| ADC at rest (mean) | ~510 (near-perfect mid-scale) |
| Effort at rest | 0.05–0.12 (minimal zone) |
| Effort at hard flex | 0.93–0.95 (high zone) |

---

## Gait phases

The TFLite model classifies 8 phases of the human gait cycle:

| # | Phase | Description |
|---|-------|-------------|
| 0 | Initial Contact | Heel strike |
| 1 | Loading Response | Weight acceptance, knee flexion |
| 2 | Mid Stance | Single-leg support, CoM rises |
| 3 | Terminal Stance | Heel rise, CoM descends |
| 4 | Pre Swing | Toe off preparation |
| 5 | Initial Swing | Foot clears ground |
| 6 | Mid Swing | Limb advances |
| 7 | Terminal Swing | Deceleration, preparation for contact |

**Model:** `phase_detector_11ch_fp16_static.tflite` — 1.5 MB FP16 CNN-LSTM, input shape `(1, 1000, 11)` at 150 Hz, output `(1, 8)` softmax.

> Note: re-converted from the original `.keras` with `unroll=True` on LSTM layers to eliminate FlexOps (`FlexTensorListReserve`) — required for LiteRT on QRB2210. Predictions are bit-for-bit identical to the original.

---

## Project status

| Phase | What | Status |
|-------|------|--------|
| Phase 1 | Single-channel EMG → effort → servo, fully on-device | ✅ Working on real hardware |
| Phase 2 | 11-ch TFLite gait inference on QRB2210, ~51ms P95 | ✅ Benchmarked, not yet wired into live loop |
| Phase 3 | Live EXG Pill signal + calibration measured | ✅ Clean signal confirmed |
| Phase 4 | Live browser dashboard (HTTP/WebSocket) | ✅ Live on WiFi |
| Next | Wire servo for physical demo; systemd autostart; Adreno GPU delegate | 🔲 Pending |

See [SESSION_STATUS.md](SESSION_STATUS.md) for the full technical breakdown including measured latency numbers, known issues, and next steps.

---

## LEARNINGS.md highlights

[`LEARNINGS.md`](LEARNINGS.md) documents every non-obvious hardware/toolchain issue hit during this port. Each one cost real debugging time and is not documented anywhere official. Read it before doing anything with UNO Q.

The 12 sections cover:
1. **Always deploy via `arduino-app-cli`** — plain `arduino-cli upload` silently produces no observable behavior
2. **Override broken `TMPDIR` in `adb shell`** — the board is Debian, not Android; `TMPDIR=/data/local/tmp` doesn't exist
3. **The reliable redeploy sequence** — `stop → clean-cache → start` (restart/start alone can serve a stale binary)
4. **`verify failed in bank` is cosmetic** — ignore it, check the actual exit message
5. **MCU wedge state** — only a power cycle recovers it; `app restart` silently lies
6. **`Bridge.provide_safe()` vs `Bridge.provide()`** — the root cause of all MCU freezes under bidirectional traffic (unsynchronized data race between RPC thread and `loop()`)
7. **`Serial` doesn't reach the Mac** — use `Monitor.println()` or Bridge; USB-C is owned by the Linux side
8. **The real Bridge RPC API** — ground truth from source (not the JS-rendered docs)
9. **LED Matrix: use `matrix.draw()`** — `renderBitmap()`/`loadPixels()` and `setGrayscaleBits(1)` produce zero output on real hardware
10. **Isolate new MCU features first** — prove in a standalone sketch before integrating
11. **Never block matplotlib animation callbacks on I/O** — use a background thread + queue
12. **Practical board info** — paths, Docker containers, `systemctl` commands, SSH

---

## SSH access

After deploying once with adb, the board is also accessible over WiFi:

```bash
ssh arduino@<board-ip>
```

---

## License

MIT

---

## Author

**Abheejit** — PhD project on EMG-based gait phase detection and assist-as-needed control for lower-limb exoskeletons.

> Built with [Claude Code](https://claude.ai/claude-code) on Arduino UNO Q (App Lab 0.8.0, arduino:zephyr 0.56.0).
