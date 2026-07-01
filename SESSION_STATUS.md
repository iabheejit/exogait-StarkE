# Session Status — UNO Q On-Device Port

Last updated: end of session, 2026-06-29. Read this first when resuming.

## TL;DR

The full Phase 1 port (single-channel EMG effort-assist controller, fully
on-device on Arduino UNO Q, no PC in the loop) is **working and validated
end-to-end on real hardware**, including a live LED matrix status display.
Confirmed today via a real recorded-EMG replay watched live in a Mac-side
plot window: effort rose to ~0.20 and the controller correctly held
assistance at its 20% floor (effort never crossed the ramp-up threshold) —
servo output tracked it cleanly with no freezing or lag.

**What's NOT done yet**: no real BioAmp sensor or physical servo is wired
up. Everything has been validated via the `inject_sample` replay path
(real recorded EMG data fed through Bridge), not a live muscle signal.
Calibration (`effort_calibration_unoq.py`) hasn't been run for real either —
it needs a live signal source to be meaningful.

## Where things physically are right now

- Board: Arduino UNO Q, connected via USB-C, reachable via `adb` (no need to
  re-pair anything, just plug back in)
- Deployed app on the board: `/home/arduino/ArduinoApps/effort_assist/`
  (sketch + main.py currently running there are the LATEST versions — they
  match the files in this folder as of this session's end)
- A second throwaway app also exists on the board:
  `/home/arduino/ArduinoApps/matrix_test/` — used to isolate-test the LED
  matrix, currently stopped, safe to leave or delete (`arduino-app-cli app
  destroy /home/arduino/ArduinoApps/matrix_test`)

## Files in this folder (`5_hardware/demos/unoq_port/`) — current status

| File | Status |
|---|---|
| `effort_assist_firmware_unoq/effort_assist_firmware_unoq.ino` | **Current production sketch.** EMG+Bridge+LED matrix, all working. `MATRIX_ENABLED 1`. |
| `main.py` | **Current production Python app.** `STATUS_PRINT_INTERVAL_S=0.25`. |
| `effort_assist_controller.py` | Unmodified copy of the original controller logic. No changes needed. |
| `effort_calibration_unoq.py` | Ported, compiles/syntax-checks, **not yet run for real** (needs live signal). |
| `replay_emg.py` | Working — this is what proved the architecture end-to-end. Run inside the container via `docker exec`. |
| `visualize_board.py` | **Current, fixed version.** Mac-side live plot, reads board logs over adb, background-threaded (don't regress this — see LEARNINGS.md §11). |
| `matrix_test/matrix_test.ino` | Standalone matrix proof-of-concept. Superseded by the integrated version in the production sketch, but keep around as the "isolate and test" pattern for any future MCU feature work. |
| `benchtest/benchtest.ino` | **Superseded/stale.** Early experiment assuming plain `Serial` would reach the Mac over USB — it doesn't (see LEARNINGS.md §7). Not part of the current working path. Safe to ignore or delete. |
| `servo_controller_direct_unoq/servo_controller_direct_unoq.ino` | **Superseded/stale.** Early port of the `mac_demo.py`-style direct servo controller (plain Serial command protocol), abandoned once we committed to the Bridge-based architecture. Not part of the current working path. |

## How to pick back up tomorrow

1. Plug the board in, run `adb devices -l` to confirm it's seen.
2. Sanity check the production app is still running:
   ```bash
   adb shell "TMPDIR=/tmp arduino-app-cli app logs /home/arduino/ArduinoApps/effort_assist --tail 5"
   ```
   You should see `samples=...` climbing. If frozen/silent, see LEARNINGS.md
   §5 (power cycle) and §3 (the stop/clean-cache/start redeploy sequence).
3. To re-run the live demo: start `visualize_board.py` on the Mac, then run
   `replay_emg.py` inside the container (see README-style command in
   LEARNINGS.md §12 or just re-run the `docker exec ... replay_emg.py ...`
   command from earlier in this session).

## Phase 2 — on-device TFLite inference (started 2026-06-30)

**Status: inference pipeline validated end-to-end on the board.**

### What was done
- Re-converted `phase_detector_11ch.keras` → `phase_detector_11ch_fp16_static.tflite`
  (1.5 MB) using `unroll=True` on both LSTM layers to eliminate FlexOps
  (`FlexTensorListReserve`). Output diff vs original: 0.000000 (identical predictions).
- Created `gait_inference_unoq.py` — `GaitPhaseClassifier`: loads model +
  `scaler_11ch.pkl`, tries Adreno GPU delegate, falls back to CPU-XNNPACK.
- Created `replay_emg_11ch.py` — streams recorded 11ch Camargo HDF5 windows through
  the classifier for latency benchmarking. No Bridge/MCU needed.
- Deployed to the board: model, scaler, and scripts at
  `/home/arduino/ArduinoApps/effort_assist/`.

### Measured latency (QRB2210 CPU, XNNPACK delegate, 2026-06-30)
| Metric | Value |
|--------|-------|
| Mean   | 51.6 ms |
| P50    | 50.7 ms |
| P95    | 51.0 ms |
| Max    | 91.4 ms |
| Headroom vs 100ms target | **49 ms** |

GPU delegate (Adreno): not yet confirmed inside the container. CPU alone meets the
target comfortably.

### What's NOT done yet
- Adreno GPU delegate path not confirmed in the container (`libGPUDelegate.so` location needed).
- Phase 2 inference is **not yet wired into `main.py`** — runs standalone via
  `replay_emg_11ch.py` only. Full integration requires multi-channel sensor hardware.
- The 1-to-11 channel replication used in replay is a placeholder — gait phase
  accuracy is not meaningful until real 11-ch BioAmp hardware is wired.

### Model upgrade path (not started)
CPU alone gives 51ms on the 1.5 MB model — leaves room for a 3-5x larger transformer.
`2_training/src/models/transformer.py` exists (configurable d_model, multi-head attention).
Constraint: accuracy improvement requires more data; LOSO generalization (~50%) is the
bottleneck, not model capacity.

## Phase 3 — Live EXG Pill signal + calibration (2026-07-01)

**Status: clean signal confirmed on BioAmp EXG Pill.**

### Root cause of Patchy regression
BioAmp Patchy minimum supply is 4.5 V; UNO Q JANALOG only has 3.3 V. Running it at 3.3 V starved the op-amps → rail-to-rail saturation regardless of electrode quality. Fix: switched to BioAmp EXG Pill which supports 3.3 V natively. No voltage divider needed. EXG Pill OUT → A0 direct is safe.

### Calibration measured 2026-07-01 (EXG Pill, bicep, 3.3 V supply)
| Parameter | Value |
|-----------|-------|
| EMG_BASELINE | 10 |
| EMG_MVC | 450 |
| ADC mean at rest | ~510 (near-perfect mid-scale) |
| pp at rest | ~110–130 |
| Effort at rest | 0.05–0.12 (minimal) |
| Effort at hard flex | 0.93–0.95 (high) |

### Remaining issue
`servo=0%` during peak contraction = CONTROLLED mode Bridge timeout (1 s without `set_assistance` reply → servo zeros). Not a signal problem. Fix options: (a) raise `EMERGENCY_STOP_TIMEOUT` from 1000 ms, (b) stay in STANDALONE mode for direct EMG→servo.

## Phase 4 — Stark EXO Web Dashboard (2026-07-01)

**Status: dashboard live, EMG data flowing, accessible from phone over WiFi.**

### What was built
- `dashboard_server.py` deployed as the new app entrypoint (replaces `main.py` which now just imports it)
- Self-contained HTML dashboard — no CDN, no external dependencies
- **HTTP on port 8887** (asyncio plain HTTP server) — serves the dashboard page
- **WebSocket on port 8888** — pushes live `_state` JSON at ~10 Hz to all connected browsers
- 4 panels: EMG envelope sparkline, Effort with zone pills, Gait phase (8 phases, single-channel placeholder), Servo arc gauge
- Stark EXO branding, live clock, dark theme

### Key fixes required during bring-up
- `on_emg_sample()` signature was 2 args; firmware sends 3 (`raw_adc, filtered, envelope`) — fixed
- socat port forwarding interfered with Python server binding (socat was stealing ports before Python could bind) — fix: kill socat before starting app
- `asyncio.run()` in background thread conflicts with `App.run()` — fixed with `asyncio.new_event_loop()` + `loop.run_until_complete()`
- Ports 8887/8888 listed in `app.yaml` but Docker port mapping didn't expose them to wlan0 — fix was to not use Docker at all; app runs directly on the Linux side

### Access
- Dashboard URL: `http://192.168.31.59:8887/` (phone on Batcave WiFi)
- WebSocket: `ws://192.168.31.59:8888/ws`
- Confirmed: HTTP 200, 16,093 bytes, live EMG flowing to browser panels ✓

### Autostart
- `@reboot` cron job installed for `arduino` user — starts app 15s after every boot
- `autostart: true` added to app.yaml (field not natively supported by app-cli, cron is the real mechanism)
- systemd service written to `/tmp/effort-assist-autostart.service` but not yet installed (needs sudo; install when USB is available)

### SSH access (wireless)
- Mac SSH public key installed to `/home/arduino/.ssh/authorized_keys`
- Board SSH is reachable when Mac is on Batcave WiFi: `ssh arduino@192.168.31.59`
- Note: board sometimes doesn't respond to SSH even when dashboard is reachable — possible firewall on port 22 or IP change after reboot; check `adb shell "ip addr show wlan0"` for current IP

## Next steps (in order)

1. **Install systemd autostart service** (more reliable than cron) — file is at `/tmp/effort-assist-autostart.service` on the board; run:
   ```bash
   sudo cp /tmp/effort-assist-autostart.service /etc/systemd/system/
   sudo systemctl daemon-reload
   sudo systemctl enable effort-assist-autostart.service
   ```
2. **Wire servo to D9 + 5V** for physical exoskeleton demo — servo follows EMG effort in STANDALONE mode
3. **Run `effort_calibration_unoq.py` for real** (interactive 4-step
   baseline/light/moderate/maximum protocol) once a live signal exists.
4. **Functional + safety test on real hardware**: contract the muscle at
   light/moderate/high effort and confirm the exponential assistance curve
   behaves as expected (gentle at low effort, aggressive at high effort);
   confirm `Bridge.call("emergency_stop")` halts the servo immediately;
   confirm killing `main.py` mid-operation triggers the STANDALONE fallback
   within ~1s.
5. **Confirm Adreno GPU delegate** — locate `libGPUDelegate.so` on the board and
   pass it to `load_delegate()` in `gait_inference_unoq.py` to enable GPU path.
6. **Wire inference into `main.py`** once multi-channel BioAmp hardware exists
   (JANALOG has 6 analog pins; 11 channels needs a mux or second BioAmp module).

## Reference docs

- `LEARNINGS.md` — every hardware/toolchain gotcha hit this session, with
  fixes. Read this before debugging anything that looks like deja vu.
- `/Users/coder/.claude/plans/misty-seeking-patterson.md` — the original
  approved plan (Phase 1/Phase 2 scope, context on why this port exists).
- `../../../ARDUINO_UNO_Q_REFERENCE.md` — board datasheet reference (pins,
  power, voltage domains).
