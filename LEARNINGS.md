# UNO Q Port — Hardware & Toolchain Learnings

Accumulated findings from porting the effort-assist EMG controller and adding
an LED matrix status display to Arduino UNO Q. Keep this updated as new
gotchas surface — most of these cost significant debugging time and aren't
documented anywhere official.

## 1. Deployment: always use `arduino-app-cli`, never plain `arduino-cli upload`

A plain `arduino-cli upload -p <port> --fqbn arduino:zephyr:unoq <sketch>`
**compiles and "succeeds" but does not reliably leave the MCU running.**
We confirmed this directly: a matrix-only test sketch flashed via plain
`arduino-cli upload` produced zero observable behavior (no Serial, no LED
matrix activity) — but the *exact same sketch*, redeployed via
`arduino-app-cli app start <app_path>`, worked immediately.

**Always deploy via the App Lab app-cli flow**, even for throwaway/standalone
tests with no Bridge dependency:

```bash
# One-time: scaffold a throwaway app (or reuse ArduinoApps/effort_assist)
adb shell "arduino-app-cli app new <name>"

# Push your .ino into its sketch/ folder
adb push my_sketch.ino /home/arduino/ArduinoApps/<name>/sketch/sketch.ino

# Deploy (see section 3 for the reliable stop/clean-cache/start sequence)
adb shell "TMPDIR=/tmp arduino-app-cli app start /home/arduino/ArduinoApps/<name>"
```

Only one app/sketch can run on the MCU at a time — stop the current one
before starting another (`arduino-app-cli app stop <path>`).

## 2. `adb shell` injects a broken `TMPDIR` — always override it

`adb shell` sets `TMPDIR=/data/local/tmp` by Android convention. This board
runs genuine Debian, not Android, so that path doesn't exist, and
`arduino-app-cli`/`arduino-cli` (Go binaries that call `os.TempDir()`) fail
with cryptic errors like `Stat /Data/Local/Tmp: No Such File Or Directory`.

**Always prefix `arduino-app-cli`/`arduino-cli` commands run over `adb shell`
with `TMPDIR=/tmp`:**

```bash
adb shell "TMPDIR=/tmp arduino-app-cli app start /home/arduino/ArduinoApps/<name>"
```

## 3. The reliable redeploy sequence: `stop` → `clean-cache` → `start`

`arduino-app-cli app restart <path>` and even `app start <path>` can
**silently skip a real reflash** if the build cache thinks nothing changed,
even after pushing new sketch/Python files via `adb push`. This caused real
confusion: changes appeared to have no effect, when actually the old binary
was just still running.

**When in doubt, force a clean rebuild:**

```bash
adb shell "TMPDIR=/tmp arduino-app-cli app stop /home/arduino/ArduinoApps/<name>"
adb shell "TMPDIR=/tmp arduino-app-cli app clean-cache /home/arduino/ArduinoApps/<name>"
adb shell "TMPDIR=/tmp arduino-app-cli app start /home/arduino/ArduinoApps/<name>"
```

(`clean-cache` refuses to run on a running app — `stop` first.)

## 4. `Error: verify failed in bank ...` during flashing is COSMETIC

This OpenOCD warning appears in `app-cli` deploy logs frequently — including
on a guaranteed-fresh, just-power-cycled board's very first flash, where the
app then worked perfectly. **Don't treat this warning as a failure signal.**
The actual deploy outcome is reported separately at the end
(`✓ App "<name>" started successfully` / non-zero exit code).

## 5. The MCU CAN get into a real wedged state — and only a power cycle fixes it

Distinct from the cosmetic warning above, the MCU **can** genuinely freeze
(stop executing/responding entirely — no Bridge traffic, no Serial, nothing)
after certain flash sequences, especially ones following a crash (see
section 6). Once wedged:

- `app stop` / `app restart` / `app start` all "succeed" (exit 0) but **do
  not recover it**
- Even a full `clean-cache` + fresh rebuild + reflash (confirmed via "Sketch
  uses N bytes" + no verify-failed warning) **does not recover it**
- Only a **physical power cycle** (unplug USB-C ~5s, replug, wait ~30s for
  Linux to reboot) recovers it

This is a genuine toolchain/firmware rough edge on this board (App Lab 0.8.0
/ arduino:zephyr 0.56.0 core, as of 2026-06). Diagnostic signature: router
service stays healthy (`systemctl status arduino-router.service`, check
`journalctl -u arduino-router.service`) and accepts the Python container's
connection, but zero traffic ever arrives *from* the MCU side
(`/dev/ttyHS1`) — confirms it's the MCU, not the Linux-side router, that's
dead.

## 6. Root cause of the freeze we hit: `Bridge.provide()` vs `Bridge.provide_safe()`

This was the actual bug, not a board quirk. From `Arduino_RouterBridge`'s own
README (not obvious from the header/source alone):

> Thread-unsafe methods [registered via `Bridge.provide()`] are served in an
> update callback, whose execution is granted in a **separate thread**.
> Thread-safe methods [`Bridge.provide_safe()`] execution is granted in the
> main loop thread.

**If your `Bridge.provide()`-registered RPC handlers read/write the same
global state your `loop()` also touches, you have an unsynchronized data
race.** We hit this exactly: `set_assistance()`, `inject_sample()`, etc. all
used `Bridge.provide()` and mutated globals (`target_assistance`,
`inject_mode`, `injected_envelope`, `emergency_stop`, `current_mode`) that
`loop()` also read/wrote every 2ms. Symptom: rock solid with *one-directional*
traffic (e.g. just outbound `Bridge.notify()` from `loop()`), but froze the
MCU as soon as *inbound* RPC calls started arriving concurrently (e.g. a
Python-side replay script calling `inject_sample()` repeatedly).

**Fix: use `Bridge.provide_safe(name, handler)` instead of `Bridge.provide()`
for every handler that touches shared state.** The library automatically
runs safe-registered handlers on the main loop thread via a weak
`__loopHook()` — no manual mutex needed. Confirmed on hardware: the same
replay that used to freeze the MCU now completes ~4x faster with zero
issues.

If you truly need `provide()` (e.g. for performance, or because the handler
is independent of loop state), protect shared globals with a Zephyr mutex
(`K_MUTEX_DEFINE`) — see Arduino's own `led-matrix-painter` example app for
a worked example of exactly this pattern.

## 7. `Serial` does NOT reach the Mac over USB-C — `Bridge`/`Monitor` do, but only when an App is running

Device tree (`arduino_uno_q_stm32u585xx.overlay`): `serials = <&usart1>,
<&lpuart1>;`. `Serial` = `usart1`, routed to physical header pins (JCTL's
"SE4 UART console") — not the USB-C connector. `Serial1` = `lpuart1`, the
internal MCU↔QRB2210 link `Bridge` uses internally — also not exposed to
USB directly.

What you connect to over USB-C (`/dev/cu.usbmodemXXXX` on the Mac) is owned
by the QRB2210/Linux side — used for SWD-based flashing (via OpenOCD/adb) and
`arduino-app-cli`'s own monitor feature, **not** a direct passthrough to the
MCU's own UART.

- For MCU debug prints reachable from the Mac: use `Monitor.println()`
  (from `Arduino_RouterBridge.h`) instead of `Serial.println()` — but note
  `Monitor` is itself built on top of Bridge (`mon/write` RPC calls), so it
  only works once the router/App is actually running.
- `arduino-app-cli monitor` attaches to this Monitor channel from the Mac
  side (or via `adb shell`) — but again, only useful for sketches that
  actually call `Monitor.println()`, not plain `Serial.println()`.
- If you genuinely need classic raw-UART access to the MCU (e.g. for a
  sketch that doesn't use Bridge at all), wire an external USB-TTL adapter
  to the JCTL header's SE4 UART pins directly — bypasses Bridge/router
  entirely, closest to a classic Arduino Uno experience.

## 8. The real Bridge RPC API (ground truth, not docs)

Bridge is **not** a raw serial byte pipe — it's a msgpack-RPC mechanism.
Ground-truth sources (read directly, not inferred from web docs which are
JS-rendered and largely unfetchable):

- MCU side: `Arduino_RouterBridge.h` (bundled with the `arduino:zephyr`
  core) — `Bridge.begin()`, `Bridge.provide()`/`provide_safe()`,
  `Bridge.call()` (returns an async `RpcCall`, use `.result(out)` to block
  for the response), `Bridge.notify()` (fire-and-forget)
- Python/Linux side: `arduino.app_utils` (from the public
  `arduino/app-bricks-py` GitHub repo, `src/arduino/app_utils/bridge.py`) —
  same method names: `Bridge.provide()`, `Bridge.call()`, `Bridge.notify()`,
  plus decorator forms (`@provide()`, `@call()`, `@notify()`)
- The app's Python entrypoint needs `from arduino.app_utils import Bridge,
  App` and must call `App.run(user_loop)` (or `App.run()`) to keep the
  process alive servicing Bridge's background read thread
- `Bridge.call()` (blocking request/response) has real, measurable latency —
  measured at roughly 25-30ms per call round-trip in our testing
  (~36 calls/sec sustained). **For anything high-rate, use `Bridge.notify()`
  (fire-and-forget) instead of `Bridge.call()`.**

## 9. LED Matrix: use `matrix.draw()`, not `renderBitmap()`/`loadPixels()`

The 8x13 matrix is MCU-driven (`Arduino_LED_Matrix.h`, bundled with the core).
Two pixel-output code paths exist in the header; only one is proven:

- `matrix.draw(uint8_t flatArray[104])` — flat grayscale array, one byte per
  pixel, row-major (8 rows × 13 cols). **This is what Arduino's own official
  examples use** (`Basic.ino`, and the production `led-matrix-painter` App
  bundled with App Lab) — confirmed working on real hardware.
- `matrix.renderBitmap(arr2d, rows, cols)` / `matrix.loadPixels()` — exists
  in the header, but **produced zero visible output on real hardware** in
  our testing, and isn't exercised by any bundled example. Avoid.

**Grayscale bit depth matters**: `matrix.setGrayscaleBits(3)` (3 bits = 0..7
levels) is what every official example uses, with on-pixels set to value
`7` (not `1`). We initially tried `setGrayscaleBits(1)` with 0/1 values —
also produced zero output. Stick to the `setGrayscaleBits(3)` / 0-7 value
convention.

Text scrolling via the library's built-in `ArduinoGraphics`-based API
(`beginText()`/`endText()`/`endTextAnimation()` macros) has two real
problems, not just usage mistakes:
1. `ArduinoGraphics.h` is only pulled into the build if the **sketch itself**
   includes it directly — `arduino-cli`'s dependency scanner doesn't see
   through `Arduino_LED_Matrix.h`'s own conditional `#if __has_include(...)`,
   so without an explicit `#include <ArduinoGraphics.h>` in your sketch, all
   the ArduinoGraphics-dependent methods on `Arduino_LED_Matrix` silently
   don't exist (compile errors: "has no member named 'beginText'" etc.)
2. Even with that fixed, `endTextAnimation(dir, anim)` and
   `loadTextAnimationSequence(anim)` disagree on frame buffer stride
   (4 words/frame captured vs. 5 words/frame expected by the loader) — a
   real bug in `Arduino_LED_Matrix` v0.1.3, not a usage mistake.

**Workaround used here**: hand-roll a small 5x7 bitmap font (one
`const uint8_t[7]` per glyph, 5 bits/row) and scroll it manually by writing
successive flat frames via `matrix.draw()` in a simple offset loop — fully
within our control, no library text-API involvement. See
`matrix_test/matrix_test.ino`'s `getGlyph()`/`buildStrip()`/`scrollMessage()`.

## 10. Keep unrelated MCU features in separate sketches until each is proven

We initially added the LED matrix code directly into the production EMG/
Bridge sketch. When nothing displayed, it was genuinely hard to tell whether
the matrix code was wrong, or whether the (separate, real) Bridge threading
bug from section 6 was the actual cause — because both were deployed and
debugged together. Lesson: **prove new MCU functionality in an isolated
throwaway sketch/app first** (see `matrix_test/`), then port the
already-validated code into the production sketch. Cheap insurance against
exactly this kind of multi-bug confusion.

## 11. Never block a matplotlib animation callback on subprocess/network I/O

`visualize_board.py` (live Mac-side dashboard reading the board's logs over
`adb`) initially read the log stream directly inside `FuncAnimation`'s
`update()` callback, which runs on the GUI thread. Since the board only
printed a status line every 2s at the time, the **entire plot window froze
for up to 2 seconds at a time** between updates — looked like a hang, was
actually just blocking I/O on the GUI thread.

**Fix**: read the stream on a background thread, push parsed records into a
`queue.Queue`, and have `update()` only ever do non-blocking
`queue.get_nowait()` reads. Also shortened the board's own status print
interval (`STATUS_PRINT_INTERVAL_S` in `main.py`, 2.0s → 0.25s) for a
smoother-looking plot independent of the threading fix. General rule: any
GUI animation/timer callback must never block on I/O of unknown latency —
move the I/O to its own thread and hand data across via a thread-safe queue.

## 12. Practical board info gathered along the way

- Linux side: Debian 13 (trixie), `aarch64`, user `arduino`, accessible via
  `adb shell` (no separate SSH setup needed for local development)
- Key on-device paths:
  `/home/arduino/ArduinoApps/<app>/` — app source (`app.yaml`, `sketch/`,
  `python/`); `/var/lib/arduino-app-cli/examples/` — bundled example Apps'
  full source (sketch + Python + assets), readable directly, no import
  needed; `/var/run/arduino-router.sock` — Bridge's Unix socket
- Each App's Python side runs in its own Docker container
  (`<app>-main-1`) with its own venv — `docker exec <container> ...` works
  for ad-hoc debugging/running scripts inside it
- `systemctl status arduino-router.service` /
  `journalctl -u arduino-router.service` are the right places to check
  Bridge/router health independent of any specific App
