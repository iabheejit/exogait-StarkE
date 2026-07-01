/*
 * Arduino Direct Servo Controller for Gait Demo — Arduino UNO Q port
 *
 * Ported from: 5_hardware/demos/mac_arduino_gait_demo/arduino_firmware/servo_controller_direct/servo_controller_direct.ino
 * Talks to: 5_hardware/demos/mac_arduino_gait_demo/mac_demo.py / mac_demo_direct.py (unmodified)
 *
 * Deliberately plain USB Serial, no Bridge: this is the Mac-driven test path
 * (Mac runs the model, sends SERVO/PHASE commands over the same USB cable
 * used to flash the board), not the on-device Bridge architecture used by
 * the effort_assist_firmware_unoq port. Logic is otherwise unchanged.
 *
 * Hardware:
 * - Arduino UNO Q (FQBN arduino:zephyr:unoq)
 * - Up to 4 servos on pins 9, 10, 11, 6 — same pin numbers as the original
 *   Uno sketch; all four are PWM-capable on UNO Q's JDIGITAL header
 *   (D9=PB8 TIM4_CH3, D10=PB9 TIM4_CH4, D11=PB15 TIM1_CH3N, D6=PB1 TIM3_CH4
 *   per ARDUINO_UNO_Q_REFERENCE.md / the official datasheet) — no remap needed.
 *
 * Wiring (UNO Q is a 3.3V logic domain on JDIGITAL, servo VCC is separate):
 * Servo 0 (Ankle L) -> Pin 9
 * Servo 1 (Ankle R) -> Pin 10
 * Servo 2 (Knee L)  -> Pin 11
 * Servo 3 (Knee R)  -> Pin 6
 *
 * Each servo:
 * - Brown/black -> GND
 * - Red -> 5V_USB VBUS pin (JMISC) or external supply, NOT the 3.3V rail
 * - Orange/yellow -> Signal pin (3.3V logic out of these pins; most hobby
 *   servos tolerate a 3.3V control signal fine, but check your servo's specs)
 *
 * Serial Protocol (115200 baud) — unchanged from the original:
 * Commands from Mac:
 * - "SERVO,<channel>,<angle>" - Set servo angle (0-180 deg)
 * - "PHASE,<phase_num>" - Set gait phase (0-7)
 * - "HOME" - Return all servos to 90 deg
 * - "STATUS" - Report current positions
 *
 * OPEN RISK (flagged, not yet validated on real hardware): the original
 * sketch relies on the Arduino IDE's serialEvent() callback, which fires
 * automatically between loop() iterations whenever serial data arrives.
 * This is a classic AVR-core convenience hook; whether arduino:zephyr's
 * core implements the same weak-symbol callback needs confirming by
 * actually flashing this and sending a command — if serialEvent() never
 * fires, fall back to polling Serial.available() inside loop() instead
 * (see the commented-out alternative below).
 */

#include <Servo.h>

#define NUM_SERVOS 4

Servo servos[NUM_SERVOS];

const int SERVO_PINS[NUM_SERVOS] = {9, 10, 11, 6};

int servoPositions[NUM_SERVOS] = {90, 90, 90, 90};

const int phaseToAngle[8][NUM_SERVOS] = {
  {90, 90, 90, 90},     // Phase 0: Heel strike
  {85, 85, 85, 85},     // Phase 1: Loading response
  {80, 80, 80, 80},     // Phase 2: Mid-stance
  {75, 75, 75, 75},     // Phase 3: Terminal stance
  {120, 120, 120, 120}, // Phase 4: Toe-off
  {110, 110, 110, 110}, // Phase 5: Initial swing
  {100, 100, 100, 100}, // Phase 6: Mid-swing
  {95, 95, 95, 95}      // Phase 7: Terminal swing
};

String inputString = "";
boolean stringComplete = false;

void setup() {
  Serial.begin(115200);
  Serial.println("Direct Servo Gait Controller v1.0 (UNO Q)");
  Serial.println("Initializing servos...");

  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].attach(SERVO_PINS[i]);
    servos[i].write(90);
    delay(50);
  }

  Serial.println("Ready. Waiting for commands...");
  Serial.println("Commands: SERVO,<ch>,<angle> | PHASE,<num> | HOME | STATUS");

  inputString.reserve(200);
}

void loop() {
  // Fallback poll in case serialEvent() isn't wired up under arduino:zephyr
  // (see OPEN RISK above) - cheap to keep both paths active; whichever
  // fires first wins, and double-processing is harmless since stringComplete
  // is consumed and cleared immediately below.
  pollSerial();

  if (stringComplete) {
    processCommand(inputString);
    inputString = "";
    stringComplete = false;
  }
}

void pollSerial() {
  while (Serial.available()) {
    char inChar = (char)Serial.read();
    if (inChar == '\n') {
      stringComplete = true;
    } else {
      inputString += inChar;
    }
  }
}

void serialEvent() {
  pollSerial();
}

void processCommand(String command) {
  command.trim();

  int firstComma = command.indexOf(',');
  String cmd = command.substring(0, firstComma);
  cmd.toUpperCase();

  if (cmd == "SERVO") {
    int secondComma = command.indexOf(',', firstComma + 1);
    if (secondComma == -1) {
      Serial.println("ERROR,Invalid SERVO format");
      return;
    }

    int channel = command.substring(firstComma + 1, secondComma).toInt();
    int angle = command.substring(secondComma + 1).toInt();

    if (channel < 0 || channel >= NUM_SERVOS) {
      Serial.println("ERROR,Channel out of range (0-" + String(NUM_SERVOS-1) + ")");
      return;
    }

    if (angle < 0 || angle > 180) {
      Serial.println("ERROR,Angle out of range (0-180)");
      return;
    }

    setServoAngle(channel, angle);
    Serial.println("OK," + String(channel) + "," + String(angle));
  }
  else if (cmd == "PHASE") {
    int phase = command.substring(firstComma + 1).toInt();

    if (phase < 0 || phase > 7) {
      Serial.println("ERROR,Phase out of range (0-7)");
      return;
    }

    setGaitPhase(phase);
    Serial.println("OK,PHASE," + String(phase));
  }
  else if (cmd == "HOME") {
    homeAllServos();
    Serial.println("OK,HOME");
  }
  else if (cmd == "STATUS") {
    reportStatus();
  }
  else {
    Serial.println("ERROR,Unknown command: " + cmd);
  }
}

void setServoAngle(int channel, int angle) {
  angle = constrain(angle, 0, 180);
  servos[channel].write(angle);
  servoPositions[channel] = angle;
  delay(15);
}

void setGaitPhase(int phase) {
  for (int i = 0; i < NUM_SERVOS; i++) {
    setServoAngle(i, phaseToAngle[phase][i]);
  }
}

void homeAllServos() {
  for (int i = 0; i < NUM_SERVOS; i++) {
    setServoAngle(i, 90);
  }
}

void reportStatus() {
  Serial.print("STATUS");
  for (int i = 0; i < NUM_SERVOS; i++) {
    Serial.print(",");
    Serial.print(servoPositions[i]);
  }
  Serial.println();
}
