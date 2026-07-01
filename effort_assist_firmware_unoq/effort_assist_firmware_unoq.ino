/*
 * Effort-Based Assist-as-Needed Controller — Arduino UNO Q port (Bridge RPC version)
 *
 * Ported from: 5_hardware/demos/emg_angle_torque/effort_assist_firmware/effort_assist_firmware.ino
 * Runs on the STM32U585 MCU side of UNO Q (FQBN arduino:zephyr:unoq).
 *
 * IMPORTANT DIFFERENCE FROM THE ORIGINAL SKETCH:
 * The original sketch talked to a PC over USB Serial using a hand-rolled
 * "raw,envelope\n" text protocol. On UNO Q, that PC is gone — replaced by
 * this same board's own Linux side (QRB2210/Debian) — and the two sides
 * talk over Arduino's **Bridge** RPC library (Arduino_RouterBridge.h),
 * which runs internally over Serial1, NOT the USB Serial object. `Serial`
 * here is now free and only used for local debug logging.
 *
 * Bridge is a real RPC mechanism (msgpack-rpc), not a byte pipe: the sketch
 * *provides* named functions the Linux side can call/notify, and *notifies*
 * named events the Linux side has *provided* a handler for. So the old
 * "print raw,envelope\n at 500Hz" / "parse A<n> command" protocol is
 * reimplemented as RPC calls below — same logical messages, different
 * transport idiom. See ARDUINO_UNO_Q_REFERENCE.md and
 * arduino_uno_q_docs/ABX00162-english-section.txt for background, and
 * the bundled Arduino_RouterBridge examples (simple_bridge, test) for the
 * exact API this is based on:
 *   ~/Library/Arduino15/packages/arduino/hardware/zephyr/<ver>/libraries/Arduino_RouterBridge/examples/
 *
 * Operating Modes (unchanged):
 *   1. STANDALONE - EMG-to-servo direct (fallback)
 *   2. CONTROLLED - Linux side sends assistance level via Bridge.call("set_assistance", n)
 *
 * RPC surface this sketch *provides* (callable from the Linux-side main.py):
 *   set_assistance(int 0-100) -> bool      replaces "A<0-100>\n"
 *   emergency_stop()          -> bool      replaces "X"
 *   resume()                  -> bool      replaces "R"
 *   manual_servo(int angle)   -> bool      replaces "M<angle>"
 *   get_status()              -> String    replaces "S"
 *
 * RPC surface this sketch *notifies* (Linux side must Bridge.provide a
 * handler named "emg_sample" to receive these):
 *   emg_sample(int raw, int envelope)      replaces "raw,envelope\n" @ 500Hz
 *
 * OPEN RISK (flagged, not yet validated on real hardware — see plan):
 * The original protocol pushed a sample every 2ms (500Hz) over a dumb
 * UART byte stream, which is cheap. Bridge.notify() is a real RPC call
 * (msgpack-encode + mutex + transport write) — doing that 500 times/sec
 * has unknown overhead on this board until benchmarked. NOTIFY_DECIMATION
 * below lets you throttle the notify rate independently of the 500Hz
 * sampling/filtering rate (which stays full-rate on the MCU regardless).
 * Start with NOTIFY_DECIMATION=1 (full 500Hz) on the bench test, and raise
 * it (e.g. to 4 or 10) if Bridge falls behind or main.py reports drops.
 *
 * Connections (UNO Q, 3.3V domain — IMPORTANT CHANGE FROM ORIGINAL):
 *   BioAmp Patchy:
 *     - OUT -> A0  (JANALOG, STM32U585 PA4 — direct ADC, NOT 5V-tolerant,
 *                   absolute max VDD+0.3V ~3.6V. Power the BioAmp board
 *                   from the +3V3 OUT pin on JANALOG, NOT +5V, so its
 *                   output swing stays within the 0-3.3V ADC range.)
 *     - VCC -> +3V3 OUT (JANALOG pin 4) -- do NOT use 5V/VBUS here
 *     - GND -> GND
 *
 *   Servo:
 *     - Signal -> D9 (JDIGITAL, STM32U585 PB8, TIM4_CH3 — PWM-capable,
 *                 same pin number as the original Uno sketch)
 *     - VCC -> 5V_USB VBUS pin (JMISC) or external supply for larger servos
 *     - GND -> GND
 */

#include <Arduino_RouterBridge.h>
#include <Servo.h>

// Set to 1 to enable the LED matrix status display. Kept behind a flag
// because the matrix code lives in the same MCU sketch as the EMG/Bridge
// pipeline and runs in setup() BEFORE Bridge.begin() - if it hangs or
// crashes the MCU, Bridge never comes up and the whole EMG path goes dark.
// Disabled until the matrix is proven working in isolation (see
// benchtest/matrix_test). EMG path must never depend on the matrix.
#define MATRIX_ENABLED 1

#if MATRIX_ENABLED
#include <Arduino_LED_Matrix.h>
#endif

// ============ PIN CONFIGURATION ============
#define EMG_PIN A0
#define SERVO_PIN 9

// ============ OPERATING MODE ============
#define MODE_STANDALONE 0
#define MODE_CONTROLLED 1
int current_mode = MODE_STANDALONE;  // Switches to CONTROLLED when Linux side calls set_assistance()

// ============ SAFETY PARAMETERS ============
#define MAX_SERVO_ANGLE 120          // Maximum servo angle (degrees)
#define MIN_SERVO_ANGLE 0            // Minimum servo angle (degrees)
#define RAMP_RATE_DEG_S 100.0        // Max servo change rate (degrees/second)
#define EMERGENCY_STOP_TIMEOUT 3000  // ms without command = stop (in controlled mode)

// ============ EMG PARAMETERS ============
#define EMG_BASELINE 10              // Relaxed baseline measured 2026-07-01 (EXG Pill, bicep)
#define EMG_MVC 450                  // MVC envelope measured 2026-07-01 (EXG Pill, bicep, peak ~480)

// ============ SAMPLING ============
#define SAMPLE_RATE 500
#define BUFFER_SIZE 64
#define NOTIFY_DECIMATION 10         // Send 1 of every 10 samples = 50Hz over Bridge.notify.
                                     // The actual MCU freeze under bidirectional traffic was a
                                     // thread-safety bug (see provide_safe note below, in setup()) -
                                     // this decimation is just a secondary precaution against
                                     // unproven 500Hz bandwidth, kept modest since the controller
                                     // only needs ~50Hz anyway (electromechanical delay ~50ms).

// ============ GLOBALS ============
Servo myservo;
int circular_buffer[BUFFER_SIZE];
int data_index = 0;
int sum = 0;
int notify_counter = 0;

// Servo state
float current_servo_angle = 0;
float target_servo_angle = 0;
int target_assistance = 0;         // 0-100% from Linux side

// Timing
unsigned long last_command_time = 0;
bool emergency_stop = false;        // NOTE: distinct from emergency_stop_cmd() RPC handler below

// Bench/replay injection (bypasses analogRead so recorded EMG data can be
// replayed through the real filter/envelope/servo pipeline without any
// sensor wired up - see 5_hardware/demos/unoq_port/replay_emg.py)
bool inject_mode = false;
int injected_envelope = 0;

#if MATRIX_ENABLED
// ============ LED MATRIX STATUS DISPLAY ============
// UNO Q has a built-in 8x13 monochrome LED matrix (MCU-driven, see datasheet
// section 5 "UI & Indicators"). It already shows a boot logo during Linux
// startup (~20-30s, before our App even runs) - this is a separate, second
// display layer for *our App's* own lifecycle:
//   - Boot: scroll a message once across the matrix
//   - Idle (STANDALONE, no real muscle contact): slow 2-pixel "breathing"
//     pulse - visible proof the loop is alive, not frozen/crashed
//   - Active (CONTROLLED, assistance engaged): live vertical bar, height
//     proportional to current assistance % - readable at a glance
//   - Emergency stop: whole matrix flashes
//
// Proven working in isolation first in matrix_test/matrix_test.ino (see
// LEARNINGS.md section 10 on why that mattered) before being ported in here.
// Two real gotchas from that process, both documented in LEARNINGS.md:
//   - Text scrolling via the library's built-in ArduinoGraphics text API
//     (endTextAnimation/loadTextAnimationSequence macros) has both a missing
//     include-path issue and an internal frame-buffer stride bug - hence the
//     hand-rolled 5x7 font below instead.
//   - Pixel output must use matrix.draw() (flat 104-byte grayscale array,
//     setGrayscaleBits(3), values 0-7) - renderBitmap()/loadPixels() and
//     setGrayscaleBits(1) both produced zero visible output on real hardware.
Arduino_LED_Matrix matrix;
uint8_t matrix_frame[104];  // flat 8 rows x 13 cols, row-major, 0=off / 7=on (3-bit grayscale, 0..7)
unsigned long last_matrix_update = 0;
#define MATRIX_UPDATE_INTERVAL_MS 150

inline void setPixel(int row, int col, uint8_t value) {
    if (row < 0 || row >= 8 || col < 0 || col >= 13) return;
    matrix_frame[row * 13 + col] = value;
}

// 5x7 font. Each row's 5 columns are bits 4 (leftmost) down to 0 (rightmost).
// getGlyph() falls back to a blank glyph for any character not defined here -
// extend as needed for new boot messages.
const uint8_t GLYPH_SPACE[7] = {0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000};
const uint8_t GLYPH_DASH[7]  = {0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000};
const uint8_t GLYPH_S[7] = {0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110};
const uint8_t GLYPH_t[7] = {0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00100, 0b00011};
const uint8_t GLYPH_a[7] = {0b00000, 0b00000, 0b01110, 0b00001, 0b01111, 0b10001, 0b01111};
const uint8_t GLYPH_r[7] = {0b00000, 0b00000, 0b10110, 0b11001, 0b10000, 0b10000, 0b10000};
const uint8_t GLYPH_k[7] = {0b10000, 0b10000, 0b10110, 0b11000, 0b10100, 0b10010, 0b10001};
const uint8_t GLYPH_E[7] = {0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111};
const uint8_t GLYPH_x[7] = {0b00000, 0b00000, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001};
const uint8_t GLYPH_o[7] = {0b00000, 0b00000, 0b01110, 0b10001, 0b10001, 0b10001, 0b01110};
const uint8_t GLYPH_b[7] = {0b10000, 0b10000, 0b11110, 0b10001, 0b10001, 0b10001, 0b11110};
const uint8_t GLYPH_y[7] = {0b00000, 0b00000, 0b10001, 0b10001, 0b01111, 0b00001, 0b01110};
const uint8_t GLYPH_A[7] = {0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001};
const uint8_t GLYPH_h[7] = {0b10000, 0b10000, 0b11110, 0b10001, 0b10001, 0b10001, 0b10001};
const uint8_t GLYPH_e[7] = {0b00000, 0b00000, 0b01110, 0b10001, 0b11111, 0b10000, 0b01111};
const uint8_t GLYPH_j[7] = {0b00010, 0b00000, 0b00010, 0b00010, 0b00010, 0b10010, 0b01100};
const uint8_t GLYPH_i[7] = {0b00100, 0b00000, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100};

const uint8_t* getGlyph(char c) {
    switch (c) {
        case ' ': return GLYPH_SPACE;
        case '-': return GLYPH_DASH;
        case 'S': return GLYPH_S;
        case 't': return GLYPH_t;
        case 'a': return GLYPH_a;
        case 'r': return GLYPH_r;
        case 'k': return GLYPH_k;
        case 'E': return GLYPH_E;
        case 'x': return GLYPH_x;
        case 'o': return GLYPH_o;
        case 'b': return GLYPH_b;
        case 'y': return GLYPH_y;
        case 'A': return GLYPH_A;
        case 'h': return GLYPH_h;
        case 'e': return GLYPH_e;
        case 'j': return GLYPH_j;
        case 'i': return GLYPH_i;
        default:  return GLYPH_SPACE;
    }
}

#define GLYPH_WIDTH 5
#define GLYPH_SPACING 1
#define MAX_MESSAGE_LEN 32
#define STRIP_MAX_WIDTH (MAX_MESSAGE_LEN * (GLYPH_WIDTH + GLYPH_SPACING))

const char* BOOT_MESSAGE = "Stark-Exo by Abheejit";
bool boot_strip[7][STRIP_MAX_WIDTH];
int boot_strip_width = 0;

void buildBootStrip(const char* text) {
    int len = strlen(text);
    if (len > MAX_MESSAGE_LEN) len = MAX_MESSAGE_LEN;
    boot_strip_width = len * (GLYPH_WIDTH + GLYPH_SPACING);

    for (int i = 0; i < len; i++) {
        const uint8_t* glyph = getGlyph(text[i]);
        int col_base = i * (GLYPH_WIDTH + GLYPH_SPACING);
        for (int row = 0; row < 7; row++) {
            for (int col = 0; col < GLYPH_WIDTH; col++) {
                boot_strip[row][col_base + col] = (glyph[row] >> (GLYPH_WIDTH - 1 - col)) & 1;
            }
        }
    }
}

void showBootMessage() {
    buildBootStrip(BOOT_MESSAGE);
    // Scroll left: text starts fully off-screen right, ends fully off-screen
    // left. Matrix is 8 rows tall, font is 7 rows - vertically center with a
    // 1px top margin (row offset = 1).
    for (int offset = 13; offset >= -boot_strip_width; offset--) {
        memset(matrix_frame, 0, sizeof(matrix_frame));
        for (int col = 0; col < 13; col++) {
            int src_col = col - offset;
            if (src_col >= 0 && src_col < boot_strip_width) {
                for (int row = 0; row < 7; row++) {
                    setPixel(row + 1, col, boot_strip[row][src_col] ? 7 : 0);
                }
            }
        }
        matrix.draw(matrix_frame);
        delay(70);
    }
    memset(matrix_frame, 0, sizeof(matrix_frame));
    matrix.draw(matrix_frame);
}

void updateStatusMatrix() {
    unsigned long now = millis();
    if (now - last_matrix_update < MATRIX_UPDATE_INTERVAL_MS) return;
    last_matrix_update = now;

    memset(matrix_frame, 0, sizeof(matrix_frame));

    if (emergency_stop) {
        // Fast full-matrix flash - unmissable alarm state
        bool on = (now / 200) % 2 == 0;
        if (on) {
            for (int r = 0; r < 8; r++)
                for (int c = 0; c < 13; c++)
                    setPixel(r, c, 7);
        }
    }
    else if (current_mode == MODE_CONTROLLED && target_assistance > 0) {
        // Vertical bar, centered, height = assistance % (0-8 rows)
        int bar_height = constrain((target_assistance * 8) / 100, 0, 8);
        for (int r = 0; r < bar_height; r++) {
            int row = 7 - r;
            for (int c = 3; c < 10; c++) {
                setPixel(row, c, 7);
            }
        }
    }
    else {
        // Idle "breathing" - two center pixels blink slowly (~600ms) so a
        // glance tells you the loop is alive even with no contact/assistance
        bool blink_on = ((now / 600) % 2) == 0;
        if (blink_on) {
            setPixel(3, 6, 7);
            setPixel(4, 6, 7);
        }
    }

    matrix.draw(matrix_frame);
}
#endif // MATRIX_ENABLED

// ============ BRIDGE RPC HANDLERS (callable from Linux-side main.py) ============

bool inject_sample(int envelope_value) {
    injected_envelope = envelope_value;
    inject_mode = true;
    return true;
}

bool inject_stop() {
    inject_mode = false;
    return true;
}

bool set_assistance(int value) {
    target_assistance = constrain(value, 0, 100);
    last_command_time = millis();
    emergency_stop = false;

    if (current_mode != MODE_CONTROLLED) {
        current_mode = MODE_CONTROLLED;
        Serial.println("# Mode: CONTROLLED");
    }
    return true;
}

bool emergency_stop_cmd() {
    emergency_stop = true;
    target_assistance = 0;
    Serial.println("# EMERGENCY STOP");
    return true;
}

bool resume_cmd() {
    emergency_stop = false;
    Serial.println("# Resumed");
    return true;
}

bool manual_servo(int angle) {
    angle = constrain(angle, MIN_SERVO_ANGLE, MAX_SERVO_ANGLE);
    target_servo_angle = angle;
    current_servo_angle = angle;  // Immediate jump
    myservo.write(angle);
    Serial.print("# Manual: ");
    Serial.println(angle);
    return true;
}

String get_status() {
    String s = "mode=";
    s += (current_mode == MODE_CONTROLLED ? "CTRL" : "ALONE");
    s += " assist=";
    s += target_assistance;
    s += "% servo=";
    s += (int)current_servo_angle;
    s += " estop=";
    s += (emergency_stop ? "YES" : "NO");
    return s;
}

void setup() {
    Serial.begin(115200);
    // Force 10-bit ADC (0-1023) so the `- 512` mid-rail centering below is
    // correct. The zephyr core's default analogRead resolution is not
    // guaranteed to be 10-bit; if it were 12-bit (0-4095) the BioAmp's ~1.65V
    // mid-rail output would read ~2048 and the -512 offset would be wrong.
    analogReadResolution(10);
    myservo.attach(SERVO_PIN);
    myservo.write(MIN_SERVO_ANGLE);

#if MATRIX_ENABLED
    matrix.begin();
    matrix.setGrayscaleBits(3);  // 3 bits = 0..7 levels - matches Arduino's own led-matrix-painter example; 1-bit mode produced no output on real hardware
    showBootMessage();
#endif

    // Initialize buffer
    for (int i = 0; i < BUFFER_SIZE; i++) {
        circular_buffer[i] = 0;
    }

    delay(500);

    if (!Bridge.begin()) {
        Serial.println("# WARNING: Bridge.begin() failed - running STANDALONE only, no Linux-side link");
    } else {
        bool ok = true;
        // IMPORTANT: provide_safe (not provide) for every handler that touches
        // shared state. Bridge.provide() runs handlers on a separate
        // background thread; loop() below reads/writes the same globals
        // (target_assistance, inject_mode, injected_envelope, emergency_stop,
        // current_mode) with no locking. Mixing the two is a real race
        // condition - confirmed on hardware: EMG-only (one thread touching
        // state) was rock solid, but adding inbound inject_sample() calls
        // (a second thread touching the same state concurrently) froze the
        // MCU. provide_safe() runs handlers on the main loop thread instead,
        // via the library's automatic __loopHook - no manual locking needed.
        ok &= Bridge.provide_safe("set_assistance", set_assistance);
        ok &= Bridge.provide_safe("emergency_stop", emergency_stop_cmd);
        ok &= Bridge.provide_safe("resume", resume_cmd);
        ok &= Bridge.provide_safe("manual_servo", manual_servo);
        ok &= Bridge.provide_safe("get_status", get_status);
        ok &= Bridge.provide_safe("inject_sample", inject_sample);
        ok &= Bridge.provide_safe("inject_stop", inject_stop);
        if (!ok) {
            Serial.println("# WARNING: one or more Bridge.provide_safe() registrations failed");
        } else {
            Serial.println("# Bridge ready, all RPC methods registered");
        }
    }

    Serial.println("# Effort-Assist Controller Ready (UNO Q)");
    Serial.println("# Mode: STANDALONE (Linux side calls set_assistance(0-100) for CONTROLLED mode)");
}

void loop() {
#if MATRIX_ENABLED
    // Self-throttled to MATRIX_UPDATE_INTERVAL_MS internally, safe to call
    // every loop() iteration regardless of the 500Hz EMG tick below.
    updateStatusMatrix();
#endif

    // Timing for consistent 500Hz sampling
    unsigned long now = micros();
    static unsigned long timer = 0;
    static unsigned long last_micros = 0;

    unsigned long interval = now - last_micros;
    last_micros = now;
    timer += interval;

    // Main loop at 500Hz
    if (timer >= 2000) {  // 2000 microseconds = 500Hz
        timer = 0;

        // Read and process EMG (always at full 500Hz, regardless of notify rate)
        // - LIVE mode (default): real analogRead -> filter -> envelope, as before.
        // - INJECT mode (inject_sample() called from Linux side): bypass analogRead
        //   and the filter entirely, using a Python-pushed envelope value directly.
        //   This lets recorded EMG data exercise the same STANDALONE/CONTROLLED
        //   servo logic below without any sensor wired up.
        int filtered;
        int envelope;
        int raw_adc = 512;  // mid-rail default (inject mode has no real ADC read)
        if (inject_mode) {
            filtered = injected_envelope;
            envelope = injected_envelope;
        } else {
            raw_adc = analogRead(EMG_PIN);
            int centered = raw_adc - 512;
            filtered = EMGFilter(centered);
            envelope = getEnvelope(abs(filtered));
        }

        // Push EMG data to the Linux-side controller (see NOTIFY_DECIMATION above).
        // raw_adc (0-1023) is included for sensor bring-up diagnostics: it shows
        // the DC operating point (should rest near ~512) and whether the sensor
        // responds in raw counts before filtering.
        notify_counter++;
        if (notify_counter >= NOTIFY_DECIMATION) {
            notify_counter = 0;
            if (Bridge) {
                Bridge.notify("emg_sample", raw_adc, filtered, envelope);
            }
        }

        // Update servo based on mode
        if (emergency_stop) {
            // Emergency stop - move to rest position
            target_servo_angle = MIN_SERVO_ANGLE;
        }
        else if (current_mode == MODE_CONTROLLED) {
            // Use assistance level from Linux side
            target_servo_angle = map(target_assistance, 0, 100, MIN_SERVO_ANGLE, MAX_SERVO_ANGLE);

            // Check for command timeout (Bridge link lost, or Linux app stopped/crashed)
            if (millis() - last_command_time > EMERGENCY_STOP_TIMEOUT) {
                target_servo_angle = MIN_SERVO_ANGLE;
                current_mode = MODE_STANDALONE;
                Serial.println("# Timeout - switching to STANDALONE");
            }
        }
        else {
            // Standalone mode - direct EMG to servo mapping
            float normalized = (float)(envelope - EMG_BASELINE) / (float)(EMG_MVC - EMG_BASELINE);
            normalized = constrain(normalized, 0.0, 1.0);
            target_servo_angle = MIN_SERVO_ANGLE + normalized * (MAX_SERVO_ANGLE - MIN_SERVO_ANGLE);
        }

        // Apply ramp rate limiting
        float dt = 1.0 / SAMPLE_RATE;  // Time per sample
        float max_delta = RAMP_RATE_DEG_S * dt;
        float delta = target_servo_angle - current_servo_angle;

        if (abs(delta) > max_delta) {
            current_servo_angle += (delta > 0 ? max_delta : -max_delta);
        } else {
            current_servo_angle = target_servo_angle;
        }

        // Clamp and write to servo
        current_servo_angle = constrain(current_servo_angle, MIN_SERVO_ANGLE, MAX_SERVO_ANGLE);
        myservo.write((int)current_servo_angle);
    }
}

// Envelope detection (running average of rectified signal)
int getEnvelope(int abs_emg) {
    sum -= circular_buffer[data_index];
    sum += abs_emg;
    circular_buffer[data_index] = abs_emg;
    data_index = (data_index + 1) % BUFFER_SIZE;
    return (sum / BUFFER_SIZE) * 2;
}

// Band-Pass Butterworth IIR filter (74.5-149.5 Hz @ 500Hz sample rate)
float EMGFilter(float input) {
    float output = input;
    {
        static float z1, z2;
        float x = output - 0.05159732*z1 - 0.36347401*z2;
        output = 0.01856301*x + 0.03712602*z1 + 0.01856301*z2;
        z2 = z1;
        z1 = x;
    }
    {
        static float z1, z2;
        float x = output - -0.53945795*z1 - 0.39764934*z2;
        output = 1.00000000*x + -2.00000000*z1 + 1.00000000*z2;
        z2 = z1;
        z1 = x;
    }
    {
        static float z1, z2;
        float x = output - 0.47319594*z1 - 0.70744137*z2;
        output = 1.00000000*x + 2.00000000*z1 + 1.00000000*z2;
        z2 = z1;
        z1 = x;
    }
    {
        static float z1, z2;
        float x = output - -0.46327699*z1 - 0.78190138*z2;
        output = 1.00000000*x + -2.00000000*z1 + 1.00000000*z2;
        z2 = z1;
        z1 = x;
    }
    return output;
}
