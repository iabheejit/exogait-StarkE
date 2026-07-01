/*
 * Bench Test — Effort-Assist signal pipeline on UNO Q, NO Bridge.
 *
 * Purpose: isolate "does the filter/envelope/servo pipeline run correctly
 * on this board's MCU" from "does Bridge RPC work" (see plan file,
 * verification step 1). This sketch intentionally does NOT touch Bridge,
 * so it can be flashed and run standalone via `arduino-cli upload` without
 * any App Lab project/router running — Bridge.begin() would otherwise
 * block waiting for a router response that doesn't exist yet outside
 * App Lab.
 *
 * Two input modes, switchable live over USB Serial:
 *   - LIVE:      reads real EMG from A0 (default mode, same as production sketch)
 *   - INJECTED:  Mac sends "V<int>\n" lines to feed a recorded/synthetic
 *                value directly into the filter pipeline, bypassing
 *                analogRead(). Useful for replaying real recorded EMG data
 *                (e.g. 5_hardware/demos/bioamp_emg_test/emg_recording_*.csv)
 *                before any sensor is wired up.
 *
 * Output: prints "raw,filtered,envelope,servo_angle,mode\n" at 500Hz so the
 * Mac-side replay script can log/compare what the board actually produced.
 *
 * Other commands:
 *   L        -> switch back to LIVE (real analogRead) mode
 *   M<angle> -> manual servo angle test (0-120)
 *
 * Wiring (same as production sketch, only needed for LIVE mode):
 *   BioAmp OUT -> A0, BioAmp VCC -> +3V3 (NOT 5V, see ARDUINO_UNO_Q_REFERENCE.md)
 *   Servo signal -> D9
 */

#include <Servo.h>

#define EMG_PIN A0
#define SERVO_PIN 9

#define MAX_SERVO_ANGLE 120
#define MIN_SERVO_ANGLE 0
#define RAMP_RATE_DEG_S 100.0
#define EMG_BASELINE 5
#define EMG_MVC 160
#define SAMPLE_RATE 500
#define BUFFER_SIZE 64

Servo myservo;
int circular_buffer[BUFFER_SIZE];
int data_index = 0;
int sum = 0;

float current_servo_angle = 0;
float target_servo_angle = 0;

bool injected_mode = false;
int injected_value = 0;

char cmd_buffer[16];
int cmd_index = 0;

void setup() {
    Serial.begin(115200);
    myservo.attach(SERVO_PIN);
    myservo.write(MIN_SERVO_ANGLE);

    for (int i = 0; i < BUFFER_SIZE; i++) circular_buffer[i] = 0;

    delay(500);
    Serial.println("# Benchtest ready (no Bridge). Mode: LIVE (A0).");
    Serial.println("# Send V<int> to inject a value, L to go back to LIVE, M<angle> for manual servo.");
    Serial.println("raw,filtered,envelope,servo_angle,mode");
}

void loop() {
    unsigned long now = micros();
    static unsigned long timer = 0;
    static unsigned long last_micros = 0;

    unsigned long interval = now - last_micros;
    last_micros = now;
    timer += interval;

    processSerialCommands();

    if (timer >= 2000) {  // 500Hz
        timer = 0;

        int sensor_value;
        if (injected_mode) {
            sensor_value = injected_value;
        } else {
            sensor_value = analogRead(EMG_PIN);
        }

        int centered = injected_mode ? sensor_value : (sensor_value - 512);
        int filtered = EMGFilter(centered);
        int envelope = getEnvelope(abs(filtered));

        float normalized = (float)(envelope - EMG_BASELINE) / (float)(EMG_MVC - EMG_BASELINE);
        normalized = constrain(normalized, 0.0, 1.0);
        target_servo_angle = MIN_SERVO_ANGLE + normalized * (MAX_SERVO_ANGLE - MIN_SERVO_ANGLE);

        float dt = 1.0 / SAMPLE_RATE;
        float max_delta = RAMP_RATE_DEG_S * dt;
        float delta = target_servo_angle - current_servo_angle;
        if (abs(delta) > max_delta) {
            current_servo_angle += (delta > 0 ? max_delta : -max_delta);
        } else {
            current_servo_angle = target_servo_angle;
        }
        current_servo_angle = constrain(current_servo_angle, MIN_SERVO_ANGLE, MAX_SERVO_ANGLE);
        myservo.write((int)current_servo_angle);

        Serial.print(sensor_value);
        Serial.print(",");
        Serial.print(filtered);
        Serial.print(",");
        Serial.print(envelope);
        Serial.print(",");
        Serial.print((int)current_servo_angle);
        Serial.print(",");
        Serial.println(injected_mode ? "INJ" : "LIVE");
    }
}

void processSerialCommands() {
    while (Serial.available() > 0) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') {
            if (cmd_index > 0) {
                cmd_buffer[cmd_index] = '\0';
                executeCommand(cmd_buffer);
                cmd_index = 0;
            }
        } else if (cmd_index < 15) {
            cmd_buffer[cmd_index++] = c;
        }
    }
}

void executeCommand(char* cmd) {
    if (cmd[0] == 'V' || cmd[0] == 'v') {
        injected_value = atoi(cmd + 1);
        injected_mode = true;
    }
    else if (cmd[0] == 'L' || cmd[0] == 'l') {
        injected_mode = false;
        Serial.println("# Mode: LIVE");
    }
    else if (cmd[0] == 'M' || cmd[0] == 'm') {
        int angle = atoi(cmd + 1);
        angle = constrain(angle, MIN_SERVO_ANGLE, MAX_SERVO_ANGLE);
        target_servo_angle = angle;
        current_servo_angle = angle;
        myservo.write(angle);
        Serial.print("# Manual: ");
        Serial.println(angle);
    }
}

int getEnvelope(int abs_emg) {
    sum -= circular_buffer[data_index];
    sum += abs_emg;
    circular_buffer[data_index] = abs_emg;
    data_index = (data_index + 1) % BUFFER_SIZE;
    return (sum / BUFFER_SIZE) * 2;
}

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
