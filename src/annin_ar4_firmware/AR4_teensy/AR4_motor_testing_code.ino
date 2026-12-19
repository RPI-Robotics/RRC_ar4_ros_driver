#include <Encoder.h>
#include <AccelStepper.h>
#include <PWMServo.h> // Using PWMServo for Teensy hardware timers

// --- STEPPER DRIVER PINS ---
#define J1_PUL_PIN 0
#define J1_DIR_PIN 1
#define J2_PUL_PIN 2
#define J2_DIR_PIN 3
#define J3_PUL_PIN 4
#define J3_DIR_PIN 5
#define J4_PUL_PIN 6
#define J4_DIR_PIN 7
#define J5_PUL_PIN 8
#define J5_DIR_PIN 9
#define J6_PUL_PIN 10
#define J6_DIR_PIN 11

// --- GRIPPER SERVO PIN ---
#define GRIPPER_PIN 33

// --- ENCODER PINS ---
#define J1_ENC_BLU 14 // EB+
#define J1_ENC_BRN 15 // EA-
#define J2_ENC_BLU 16 // EB+
#define J2_ENC_BRN 17 // EA-
#define J3_ENC_BLU 18 // EB+
#define J3_ENC_BRN 19 // EA-
#define J4_ENC_BLU 20 // EB+
#define J4_ENC_BRN 21 // EA-
#define J5_ENC_BLU 22 // EB+
#define J5_ENC_BRN 23 // EA-
#define J6_ENC_BLU 24 // EB+
#define J6_ENC_BRN 25 // EA-

// --- CALIBRATION LIMIT SENSOR PINS ---
// J1-J3: Hall effect sensors, J4-J6: micro limit switches
#define J1_HALL_PIN  26
#define J2_HALL_PIN  27
#define J3_HALL_PIN  28
#define J4_LIMIT_PIN 29
#define J5_LIMIT_PIN 30
#define J6_LIMIT_PIN 31

// --- E-STOP BUTTON (pin 39 -> button -> GND, uses internal pull-up) ---
#define ESTOP_PIN 39
#define ESTOP_ACTIVE_STATE LOW // LOW = pressed (normally-open button to GND)

// --- MODBUS RS-485 MODULE (Teensy 4.1 Serial8: RX8 = pin 34, TX8 = pin 35) ---
#define RS485_PORT   Serial8
#define RS485_CONFIG SERIAL_8N1

// Initialize the encoders
Encoder encPosJ1(J1_ENC_BLU, J1_ENC_BRN);
Encoder encPosJ2(J2_ENC_BLU, J2_ENC_BRN);
Encoder encPosJ3(J3_ENC_BLU, J3_ENC_BRN);
Encoder encPosJ4(J4_ENC_BLU, J4_ENC_BRN);
Encoder encPosJ5(J5_ENC_BLU, J5_ENC_BRN);
Encoder encPosJ6(J6_ENC_BLU, J6_ENC_BRN);

// Initialize Gripper Servo
PWMServo gripperServo;
int currentServoPos = 105; // Default center
const int gripperToggleClosedPos = 0;
const int gripperToggleOpenPos = 105;
int zeroConfigServoPos = 0;
int customConfigServoPos = 105;
bool zeroConfigServoPosSaved = false;
bool customConfigServoPosSaved = false;
int servoJogDegrees = 1;  // Toggles between 1 and 10

// =============================================================================
// CONFIGURATION & CLOSED-LOOP PREDICTION SETTINGS
// =============================================================================
bool enableClosedLoopGoal = true;
bool estopActive = false; // E-Stop State Flag
volatile bool estopPinTriggered = false;

// Stop correcting when encoder is within this many ticks of the target goal
const long goalTolerance = 10;
const long zeroTolerance = 10;

// Default kinematic limits for AccelStepper
float speedLimit = 4000.0; // steps per second
float accelLimit = 8000.0; // steps per second^2

// Define testing mode flags
#define testSerialJog true
#define testOneMotor false
#define testAll false

#define safety false
// =============================================================================

#define NUM_MOTORS 6
#define GRIPPER_SEL NUM_MOTORS // activeMotorIdx value that selects the gripper servo

int pulPins[NUM_MOTORS] = {J1_PUL_PIN, J2_PUL_PIN, J3_PUL_PIN, J4_PUL_PIN, J5_PUL_PIN, J6_PUL_PIN};
int dirPins[NUM_MOTORS] = {J1_DIR_PIN, J2_DIR_PIN, J3_DIR_PIN, J4_DIR_PIN, J5_DIR_PIN, J6_DIR_PIN};
Encoder* encoders[NUM_MOTORS] = {&encPosJ1, &encPosJ2, &encPosJ3, &encPosJ4, &encPosJ5, &encPosJ6};

// Motor steps * encMult = Encoder ticks (MK4/MK5 = 5.0 for J1-J4, J6)
const float encMult[NUM_MOTORS] = {5.0, 5.0, 5.0, 5.0, 2.5, 5.0};
// !! Verify J4-J6 signs before trusting closed-loop: a wrong sign makes the correction run away.
const int encDir[NUM_MOTORS] = {-1, 1, -1, 1, 1, 1};

long targetEncGoal[NUM_MOTORS] = {0, 0, 0, 0, 0, 0};
bool goalInitialized[NUM_MOTORS] = {false, false, false, false, false, false};
bool motorEnabled[NUM_MOTORS] = {true, true, true, true, true, true};

// Per-motor OPEN-LOOP mode. When true for a motor:
//  - no encoder correction is applied to it,
//  - its position reference is the stepper's own step counter (steppers[i].currentPosition()),
//  - zero / custom position moves use absolute step counts instead of encoder counts.
// The encoder is still read and printed for monitoring.

// J4 and J5 are open loop due the the RRC's AR4 presently having faulty encoders on that positon
bool openLoop[NUM_MOTORS] = {false, false, false, true, true, false};

// Saved positions are rebased whenever an axis is zeroed, keeping them relative to its
// current origin in both encoder and step-count frames.
long customEncPosition[NUM_MOTORS] = {0, 0, 0, 0, 0, 0};
long customStepPosition[NUM_MOTORS] = {0, 0, 0, 0, 0, 0};
long zeroStepPosition[NUM_MOTORS] = {0, 0, 0, 0, 0, 0};
bool customPosSaved = true;

// --- LIMIT SENSOR / HOMING CONFIG ---
const int limitPins[NUM_MOTORS] = {J1_HALL_PIN, J2_HALL_PIN, J3_HALL_PIN,
                                   J4_LIMIT_PIN, J5_LIMIT_PIN, J6_LIMIT_PIN};
// Pin level that means "triggered". Hall modules normally pull LOW at the magnet;
// micro switches wired to GND with INPUT_PULLUP read LOW when pressed.
const uint8_t limitActiveState[NUM_MOTORS] = {LOW, LOW, LOW, LOW, LOW, LOW};
// Direction each axis travels toward its calibration sensor (+1 = HIGH/positive, -1 = LOW).
// !! Defaults are placeholders: set these for YOUR robot before using 'l'.
// J2 = -1: in the serial log J2's Hall sensor triggered after jogging LOW, i.e. it sits in the negative direction.
const int8_t homeDir[NUM_MOTORS] = {1, -1, 1, 1, 1, 1};
float homeSpeed = 800.0;      // steps/sec while homing (slow and constant speed)
long maxHomeSteps = 20000;    // abort a homing move after this many steps without finding the sensor
// A sensor must hold its new state this long (ms) before homing accepts it. Rejects noise/glitches
// (e.g. pickup from the STEP/DIR lines). At 800 steps/s, 10 ms is about 8 steps of travel.
unsigned long limitConfirmMs = 10;

// Diagnostics from the last runUntilLimit() call
long lastRunSteps = 0;
unsigned long lastRunMs = 0;
int lastGlitches = 0;

// --- RS-485 STATE ---
long rs485Baud = 9600;
bool rs485Monitor = true; // print received RS-485 frames

// Initialize AccelStepper instances
AccelStepper steppers[NUM_MOTORS] = {
  AccelStepper(AccelStepper::DRIVER, J1_PUL_PIN, J1_DIR_PIN),
  AccelStepper(AccelStepper::DRIVER, J2_PUL_PIN, J2_DIR_PIN),
  AccelStepper(AccelStepper::DRIVER, J3_PUL_PIN, J3_DIR_PIN),
  AccelStepper(AccelStepper::DRIVER, J4_PUL_PIN, J4_DIR_PIN),
  AccelStepper(AccelStepper::DRIVER, J5_PUL_PIN, J5_DIR_PIN),
  AccelStepper(AccelStepper::DRIVER, J6_PUL_PIN, J6_DIR_PIN)
};

const int stepsPer90 = 6400; 
int jogSteps = 200;
int activeMotorIdx = 0; // 0-5 for Steppers J1-J6, 6 (GRIPPER_SEL) for Gripper Servo

// --- PROTOTYPES ---
bool checkEstop();
void safeDelay(unsigned long ms);
void resetMotorPositionToZero(int motorIdx);

void estopPinISR() {
  estopPinTriggered = true;
}

void setup() {
  // Limit sensors
  for (int i = 0; i < NUM_MOTORS; i++) {
    pinMode(limitPins[i], INPUT_PULLUP);
  }

  // Hardware E-Stop button
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ESTOP_PIN), estopPinISR, FALLING);

  // Attach servo and set to default
  gripperServo.attach(GRIPPER_PIN);
  gripperServo.write(currentServoPos);

  for (int i = 0; i < NUM_MOTORS; i++) {
    if (pulPins[i] != -1) {
      steppers[i].setMaxSpeed(speedLimit);
      steppers[i].setAcceleration(accelLimit);
      steppers[i].setMinPulseWidth(10); // Standard for DM320T/DM542T
    }
    if (encoders[i] != nullptr) {
      targetEncGoal[i] = encoders[i]->read();
      goalInitialized[i] = true;
    }
  }

  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}

  RS485_PORT.begin(rs485Baud, RS485_CONFIG);

  Serial.println("=== Teensy 4.1 Motor, Encoder & Sensor Serial Jog Ready ===");
  Serial.println("Commands:");
  Serial.println("  + / d  : Jog selected Stepper HIGH");
  Serial.println("  - / a  : Jog selected Stepper LOW");
  Serial.println("  ] / o  : Jog Gripper Servo HIGH (Open)");
  Serial.println("  [ / k  : Jog Gripper Servo LOW (Close)");
  Serial.println("  t      : Toggle Gripper between open and closed");
  Serial.println("  1 to 6 : Select Stepper J1 to J6");
  Serial.println("  7      : Select Gripper Servo for status output");
  Serial.println("  f      : Disable selected Stepper motor");
  Serial.println("  F      : Enable selected Stepper motor");
  Serial.println("  n      : Selected Stepper -> OPEN-LOOP (track steps, ignore encoder)");
  Serial.println("  N      : Selected Stepper -> CLOSED-LOOP (encoder control)");
  Serial.println("  g      : Toggle Servo Jog Increment (1 or 10 degrees)");
  Serial.println("  s[num] : Set stepper jog step count (e.g., s800)");
  Serial.println("  v[num] : Set Max Speed steps/sec (e.g., v4000)");
  Serial.println("  q[num] : Set Acceleration steps/sec^2 (e.g., q8000)");
  Serial.println("  c      : Toggle closed-loop prediction & goal maintenance");
  Serial.println("  e      : Print current Active Motor Count/Position & Goal");
  Serial.println("  h      : Print all Hall / limit switch states (J1-J6)");
  Serial.println("  l      : Home selected stepper to its calibration sensor, then zero it");
  Serial.println("  r      : Reset all Stepper counts/encoders and save Gripper Zero config");
  Serial.println("  z      : Smoothly return all encoders/steps & servo to Zero");
  Serial.println("  m      : Save current positions as Custom Position");
  Serial.println("  p      : Return all to saved Custom Position");
  Serial.println("  x      : E-STOP (Immediate Halt) - also triggered by the E-stop button (pin 39)");
  Serial.println("  u      : Unlock / Clear E-STOP");
  Serial.println("  --- RS-485 (Serial8, pins 34/35) ---");
  Serial.println("  b[num] : Set RS-485 baud rate (e.g., b19200)");
  Serial.println("  w<hex> : Send raw hex bytes, e.g. w 01 03 00 00 00 01");
  Serial.println("  y<hex> : Send hex bytes + Modbus RTU CRC16 appended, e.g. y 01 03 00 00 00 01");
  Serial.println("  i      : Toggle printing of received RS-485 data");
  Serial.println("  (w / y need a line ending after the bytes)");
}

// =============================================================================
// E-STOP
// =============================================================================
void triggerEstop(const char* reason) {
  estopActive = true;
  for (int i = 0; i < NUM_MOTORS; i++) {
    if (pulPins[i] != -1) {
      // Cancel queued step motion and hold the encoder at its current position after unlock.
      steppers[i].setCurrentPosition(steppers[i].currentPosition());
      if (encoders[i] != nullptr) {
        targetEncGoal[i] = encoders[i]->read();
        goalInitialized[i] = true;
      }
    }
  }

  Serial.print("\n!!! E-STOP ACTIVATED (");
  Serial.print(reason);
  Serial.println(") !!! Motors halted immediately.");
  Serial.println("Active motion canceled; saved positions are retained.");
  Serial.println("Press 'u' to unlock.");
}

bool checkEstop() {
  if (estopActive) return true;

  // Physical E-Stop button
  if (estopPinTriggered || digitalRead(ESTOP_PIN) == ESTOP_ACTIVE_STATE) {
    triggerEstop("hardware button");
    return true;
  }
  
  if (Serial.available() > 0) {
    char c = Serial.peek();
    if (c == 'x' || c == 'X') {
      Serial.read(); 
      triggerEstop("serial command");
      return true;
    }
  }
  return false;
}

void safeDelay(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    if (checkEstop()) break;
    yield();
  }
}

// =============================================================================
// LIMIT SENSORS & HOMING
// =============================================================================
bool limitTriggered(int i) {
  return digitalRead(limitPins[i]) == limitActiveState[i];
}

void printLimitStatus() {
  Serial.println("--- Hall Effect / Limit Switch Status ---");
  for (int i = 0; i < NUM_MOTORS; i++) {
    Serial.print("J");
    Serial.print(i + 1);
    Serial.print(i < 3 ? " Hall   (Pin " : " Switch (Pin ");
    Serial.print(limitPins[i]);
    Serial.print("): ");
    Serial.print(digitalRead(limitPins[i]) ? "HIGH" : "LOW");
    Serial.println(limitTriggered(i) ? "  -> TRIGGERED" : "  -> open");
  }
}

// Runs stepper i at constant homing speed in 'dir' until the sensor reaches the
// wanted state. Returns 0 = reached, 1 = E-stop, 2 = travel limit exceeded,
// or 3 = motor disabled.
//
// The sensor must read the wanted state continuously for limitConfirmMs before it is accepted.
// A single raw read is not trusted: one noise spike right after the first STEP pulse would
// otherwise end the move after a step or two, so the axis never visibly moves.
int runUntilLimit(int i, int dir, bool waitForTrigger) {
  lastRunSteps = 0;
  lastRunMs = 0;
  lastGlitches = 0;
  if (!motorEnabled[i]) return 3;

  AccelStepper& s = steppers[i];
  s.setSpeed(dir * homeSpeed);
  long start = s.currentPosition();
  unsigned long t0 = millis();

  bool seen = false;            // sensor currently showing the wanted state
  unsigned long seenSince = 0;  // when it started showing it
  int result = 0;

  while (true) {
    if (checkEstop()) { result = 1; break; }
    if (labs(s.currentPosition() - start) >= maxHomeSteps) { result = 2; break; }

    if (limitTriggered(i) == waitForTrigger) {
      if (!seen) {
        seen = true;
        seenSince = millis();
      } else if (millis() - seenSince >= limitConfirmMs) {
        break; // stable for long enough: accept
      }
    } else if (seen) {
      seen = false;   // flickered back before it was confirmed: treat as noise
      lastGlitches++;
    }

    s.runSpeed();
  }

  lastRunSteps = labs(s.currentPosition() - start);
  lastRunMs = millis() - t0;
  return result;
}

void printHomingPhase(const char* label) {
  Serial.print("-> ");
  Serial.print(label);
  Serial.print(": moved ");
  Serial.print(lastRunSteps);
  Serial.print(" steps in ");
  Serial.print(lastRunMs);
  Serial.print(" ms");
  if (lastGlitches > 0) {
    Serial.print(" | rejected ");
    Serial.print(lastGlitches);
    Serial.print(" noisy sensor reading(s)");
  }
  Serial.println();
}

void homeMotor(int i) {
  if (!motorEnabled[i]) {
    Serial.println("Selected motor is disabled. Enable it before homing.");
    return;
  }

  if (pulPins[i] == -1 || encoders[i] == nullptr) {
    Serial.println("This axis cannot be homed.");
    return;
  }

  Serial.print("Homing J");
  Serial.print(i + 1);
  Serial.print(" at ");
  Serial.print(homeSpeed);
  Serial.println(" steps/sec...");

  int result = 0;

  // If already sitting on the sensor, back off first so the approach is repeatable
  if (limitTriggered(i)) {
    Serial.println("-> Sensor already active, backing off first...");
    result = runUntilLimit(i, -homeDir[i], false);
    printHomingPhase("Back-off");
  }
  if (result == 0) {
    result = runUntilLimit(i, homeDir[i], true);
    printHomingPhase("Approach");
  }

  if (result == 0) {
    resetMotorPositionToZero(i);
    Serial.print("J");
    Serial.print(i + 1);
    Serial.println(" homed. Step count, encoder count and goal set to 0.");
  } else {
    // Hold wherever we ended up so closed-loop doesn't chase a stale target
    steppers[i].setCurrentPosition(steppers[i].currentPosition());
    targetEncGoal[i] = encoders[i]->read();
    goalInitialized[i] = true;
    if (result == 2) {
      Serial.println("HOMING FAILED: sensor not found within maxHomeSteps. Check homeDir / wiring.");
    } else if (result == 3) {
      Serial.println("Homing aborted: selected motor is disabled.");
    } else {
      Serial.println("Homing aborted by E-STOP.");
    }
  }
}

// =============================================================================
// RS-485 / MODBUS
// =============================================================================
uint16_t modbusCRC16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}

void printHexBytes(const char* label, const uint8_t* data, size_t len) {
  Serial.print(label);
  for (size_t i = 0; i < len; i++) {
    Serial.printf("%02X ", data[i]);
  }
  Serial.println();
}

// Parses "01 03 0A,FF" style text into bytes. Returns the byte count, or 0 if invalid.
size_t parseHexBytes(const String& text, uint8_t* out, size_t maxLen) {
  int hi = -1;
  size_t n = 0;
  for (unsigned int i = 0; i < text.length(); i++) {
    char c = text[i];
    if (c == ' ' || c == ',' || c == '\t' || c == '\r' || c == '\n') continue;

    int v;
    if (c >= '0' && c <= '9') v = c - '0';
    else if (c >= 'a' && c <= 'f') v = c - 'a' + 10;
    else if (c >= 'A' && c <= 'F') v = c - 'A' + 10;
    else return 0;

    if (hi < 0) {
      hi = v;
    } else {
      if (n >= maxLen) return 0;
      out[n++] = (hi << 4) | v;
      hi = -1;
    }
  }
  if (hi >= 0) return 0; // odd number of hex digits
  return n;
}

// buf must have 2 spare bytes at the end when appendCrc is true
void sendRS485(uint8_t* buf, size_t len, bool appendCrc) {
  if (appendCrc) {
    uint16_t crc = modbusCRC16(buf, len);
    buf[len++] = crc & 0xFF;        // CRC low byte first (Modbus RTU)
    buf[len++] = (crc >> 8) & 0xFF;
  }
  RS485_PORT.write(buf, len);
  RS485_PORT.flush();
  printHexBytes("RS-485 TX: ", buf, len);
}

// Collects incoming bytes and prints a frame after a short silent gap
void pollRS485() {
  static uint8_t rxBuf[256];
  static size_t rxLen = 0;
  static unsigned long lastByteMs = 0;

  while (RS485_PORT.available() > 0) {
    uint8_t b = RS485_PORT.read();
    if (rxLen < sizeof(rxBuf)) rxBuf[rxLen++] = b;
    lastByteMs = millis();
  }

  if (rxLen > 0 && (millis() - lastByteMs) >= 5) {
    if (rs485Monitor) printHexBytes("RS-485 RX: ", rxBuf, rxLen);
    rxLen = 0;
  }
}

// =============================================================================
// MOTION
// =============================================================================

// --- Encoder <-> step conversion (same sign/scale convention as predictEncoderDelta) ---
// encoder ticks = steps * encMult * encDir
long encToSteps(int motorIdx, long ticks) {
  return lround((double)ticks * encDir[motorIdx] / encMult[motorIdx]);
}

long stepsToEnc(int motorIdx, long steps) {
  return lround((double)steps * encMult[motorIdx]) * encDir[motorIdx];
}

void resetMotorPositionToZero(int motorIdx) {
  long stepNow = steppers[motorIdx].currentPosition();
  long encNow = encoders[motorIdx] != nullptr ? encoders[motorIdx]->read() : 0;

  if (customPosSaved) {
    customStepPosition[motorIdx] -= stepNow;
    customEncPosition[motorIdx] -= encNow;
  }

  steppers[motorIdx].setCurrentPosition(0);
  zeroStepPosition[motorIdx] = 0;
  if (encoders[motorIdx] != nullptr) {
    encoders[motorIdx]->write(0);
    targetEncGoal[motorIdx] = 0;
    goalInitialized[motorIdx] = true;
  }
}

// Prints the position that matters for the axis' current mode
void printPositionReadout(int motorIdx) {
  if (motorIdx < 0 || motorIdx >= NUM_MOTORS) return;

  if (openLoop[motorIdx]) {
    Serial.print("-> Current Step Count: ");
    Serial.print(steppers[motorIdx].currentPosition());
    if (encoders[motorIdx] != nullptr) {
      Serial.print(" (Encoder, monitor only: ");
      Serial.print(encoders[motorIdx]->read());
      Serial.print(")");
    }
    Serial.println();
  } else if (encoders[motorIdx] != nullptr) {
    Serial.print("-> Current Encoder Count: ");
    Serial.println(encoders[motorIdx]->read());
  }
}

void setMotorEnabled(int motorIdx, bool enabled) {
  if (motorIdx < 0 || motorIdx >= NUM_MOTORS) {
    Serial.println("Motor enable setting applies only to steppers J1-J6.");
    return;
  }

  if (motorEnabled[motorIdx] == enabled) {
    Serial.print("J");
    Serial.print(motorIdx + 1);
    Serial.println(enabled ? " is already enabled." : " is already disabled.");
    return;
  }

  motorEnabled[motorIdx] = enabled;
  if (!enabled) {
    steppers[motorIdx].setCurrentPosition(steppers[motorIdx].currentPosition());
  }
  if (encoders[motorIdx] != nullptr) {
    targetEncGoal[motorIdx] = encoders[motorIdx]->read();
    goalInitialized[motorIdx] = true;
  }

  Serial.print("J");
  Serial.print(motorIdx + 1);
  Serial.println(enabled ? " enabled." : " disabled; motion commands ignored.");
}

void resetAllMotorsToZero() {
  for (int i = 0; i < NUM_MOTORS; i++) {
    resetMotorPositionToZero(i);
  }

  Serial.println("All Stepper Step Counts, Encoder Counts and Target Goals reset to 0.");
}

// Switch a single stepper between open-loop (step counting) and closed-loop (encoder) control.
void setOpenLoop(int motorIdx, bool open) {
  if (motorIdx < 0 || motorIdx >= NUM_MOTORS) {
    Serial.println("Open-loop setting applies only to steppers J1-J6.");
    return;
  }

  if (openLoop[motorIdx] == open) {
    Serial.print("J");
    Serial.print(motorIdx + 1);
    Serial.println(open ? " is already open-loop." : " is already closed-loop.");
    return;
  }

  Encoder* enc = encoders[motorIdx];

  if (open) {
    if (enc != nullptr) {
      long previousStepPosition = steppers[motorIdx].currentPosition();
      long seededStepPosition = encToSteps(motorIdx, enc->read());
      long frameShift = seededStepPosition - previousStepPosition;
      steppers[motorIdx].setCurrentPosition(seededStepPosition);
      customStepPosition[motorIdx] += frameShift;
      zeroStepPosition[motorIdx] += frameShift;
    }
    openLoop[motorIdx] = true;

    Serial.print("J");
    Serial.print(motorIdx + 1);
    Serial.print(" set to OPEN-LOOP. Step count seeded to ");
    Serial.print(steppers[motorIdx].currentPosition());
    Serial.println("; encoder correction is off for this axis.");
  } else {
    openLoop[motorIdx] = false;

    if (enc != nullptr) {
      // The encoder is the truth again. Report how far open-loop tracking drifted from it.
      long encNow = enc->read();
      long predicted = stepsToEnc(motorIdx, steppers[motorIdx].currentPosition());
      Serial.print("J");
      Serial.print(motorIdx + 1);
      Serial.print(" set to CLOSED-LOOP. Open-loop drift (encoder - step-predicted): ");
      Serial.print(encNow - predicted);
      Serial.println(" ticks");

      // Hold where the axis really is, same as enabling a motor
      targetEncGoal[motorIdx] = encNow;
      goalInitialized[motorIdx] = true;
    } else {
      Serial.print("J");
      Serial.print(motorIdx + 1);
      Serial.println(" set to CLOSED-LOOP.");
    }
  }
}

long predictEncoderDelta(int motorIdx, int steps, uint8_t direction) {
  int dirSign = (direction == HIGH) ? 1 : -1;
  return lround(steps * encMult[motorIdx]) * dirSign * encDir[motorIdx];
}

void stepMotorSmooth(int motorIdx, int steps, uint8_t direction) {
  if (motorIdx < 0 || motorIdx >= NUM_MOTORS) return;
  if (!motorEnabled[motorIdx] || pulPins[motorIdx] == -1) return;
  
  long stepTarget = (direction == HIGH) ? steps : -steps;
  steppers[motorIdx].move(stepTarget);

  while (steppers[motorIdx].distanceToGo() != 0) {
    if (checkEstop()) break;
    steppers[motorIdx].run();
  }
}

void maintainEncoderGoals() {
  if (!enableClosedLoopGoal || estopActive) return;

  bool movedThisCycle = false;
  for (int i = 0; i < NUM_MOTORS; i++) {
    // Open-loop axes are never corrected from the encoder
    if (motorEnabled[i] && !openLoop[i] && encoders[i] != nullptr && pulPins[i] != -1 && goalInitialized[i]) {
      long currentPos = encoders[i]->read();
      long errorTicks = targetEncGoal[i] - currentPos;

      if (abs(errorTicks) > goalTolerance) {
        long stepsToCorrect = abs(errorTicks) / encMult[i];
        if (stepsToCorrect == 0) stepsToCorrect = 1;

        if ((errorTicks * encDir[i]) < 0) {
          stepsToCorrect = -stepsToCorrect;
        }

        steppers[i].move(stepsToCorrect);
        movedThisCycle = true;
      }
    }
  }

  if (movedThisCycle) {
    bool stillRunning = true;
    while (stillRunning) {
      if (checkEstop()) break; 
      
      stillRunning = false;
      for (int i = 0; i < NUM_MOTORS; i++) {
        if (motorEnabled[i] && pulPins[i] != -1 && steppers[i].distanceToGo() != 0) {
          steppers[i].run();
          stillRunning = true;
        }
      }
    }
    safeDelay(50);
  }
}

void moveMotorWithPrediction(int motorIdx, int steps, uint8_t direction) {
  if (motorIdx < 0 || motorIdx >= NUM_MOTORS) return;
  if (!motorEnabled[motorIdx]) {
    Serial.print("J");
    Serial.print(motorIdx + 1);
    Serial.println(" is disabled; motion command ignored.");
    return;
  }

  Encoder* enc = encoders[motorIdx];

  // --- OPEN-LOOP: just move and let the step counter track position ---
  if (openLoop[motorIdx]) {
    Serial.print("-> [OPEN-LOOP] Start Steps: ");
    Serial.println(steppers[motorIdx].currentPosition());

    stepMotorSmooth(motorIdx, steps, direction);

    Serial.print("-> [OPEN-LOOP] Post-Move Steps: ");
    Serial.print(steppers[motorIdx].currentPosition());
    if (enc != nullptr) {
      Serial.print(" (Encoder, monitor only: ");
      Serial.print(enc->read());
      Serial.print(")");
    }
    Serial.println();
    return;
  }

  if (enc != nullptr) {
    long startEnc = enc->read();
    if (!goalInitialized[motorIdx]) {
      targetEncGoal[motorIdx] = startEnc;
      goalInitialized[motorIdx] = true;
    }

    long predictedDelta = predictEncoderDelta(motorIdx, steps, direction);
    
    if (enableClosedLoopGoal) {
      targetEncGoal[motorIdx] += predictedDelta;
    } else {
      targetEncGoal[motorIdx] = startEnc + predictedDelta;
    }

    Serial.print("-> Start Enc: ");
    Serial.print(startEnc);
    Serial.print(" | Target Goal: ");
    Serial.println(targetEncGoal[motorIdx]);

    stepMotorSmooth(motorIdx, steps, direction);

    long postOpenLoopEnc = enc->read();
    Serial.print("-> Post-Move Enc (Open-Loop): ");
    Serial.print(postOpenLoopEnc);
    Serial.print(" (Error: ");
    Serial.print(targetEncGoal[motorIdx] - postOpenLoopEnc);
    Serial.println(" ticks)");

    if (enableClosedLoopGoal && !estopActive) {
      int attempts = 0;
      while (abs(targetEncGoal[motorIdx] - enc->read()) > goalTolerance && attempts < 5) {
        if (checkEstop()) break;
        maintainEncoderGoals();
        attempts++;
      }
      Serial.print("-> Maintained Enc (Closed-Loop): ");
      Serial.println(enc->read());
    }
  } else {
    stepMotorSmooth(motorIdx, steps, direction);
  }
}

void saveCustomPosition() {
  Serial.println("Saving current positions as Custom Position...");
  
  // Save steppers
  for (int i = 0; i < NUM_MOTORS; i++) {
    if (encoders[i] != nullptr) {
      long encNow = encoders[i]->read();
      customEncPosition[i] = encNow;
      customStepPosition[i] = steppers[i].currentPosition();

      Serial.print("J"); Serial.print(i + 1);
      if (openLoop[i]) {
        Serial.print(" (open-loop) saved at steps: "); Serial.print(customStepPosition[i]);
        Serial.print(" (enc: "); Serial.print(customEncPosition[i]); Serial.println(")");
      } else {
        Serial.print(" saved at: "); Serial.println(customEncPosition[i]);
      }
    }
  }
  
  // Save servo
  customConfigServoPos = currentServoPos;
  customConfigServoPosSaved = true;
  Serial.print("Gripper marked-position angle saved at: ");
  Serial.println(customConfigServoPos);
  
  customPosSaved = true;
}

void moveGripperToSavedPosition(int position, const char* label) {
  if (currentServoPos == position) {
    Serial.print("Gripper is already at the saved ");
    Serial.print(label);
    Serial.println(" position.");
    return;
  }

  currentServoPos = position;
  gripperServo.write(currentServoPos);
  Serial.print("Gripper returned to saved ");
  Serial.print(label);
  Serial.print(" position: ");
  Serial.println(currentServoPos);
}

void returnToCustomPosition() {
  if (!customPosSaved) {
    Serial.println("No custom position saved yet. Use 'm' to save first.");
    return;
  }
  
  Serial.println("Smoothly returning to Custom Position...");
  
  // Closed-loop axes get an encoder goal; open-loop axes use absolute step targets below
  for (int i = 0; i < NUM_MOTORS; i++) {
    if (motorEnabled[i] && !openLoop[i] && encoders[i] != nullptr) {
      targetEncGoal[i] = customEncPosition[i];
      goalInitialized[i] = true;
    }
  }

  bool movedThisCycle = false;
  for (int i = 0; i < NUM_MOTORS; i++) {
    if (!motorEnabled[i] || pulPins[i] == -1) continue;

    if (openLoop[i]) {
      // Open-loop: drive to the saved absolute step count
      steppers[i].moveTo(customStepPosition[i]);
      if (steppers[i].distanceToGo() != 0) movedThisCycle = true;
    } else if (encoders[i] != nullptr) {
      long errorTicks = customEncPosition[i] - encoders[i]->read();
      
      if (abs(errorTicks) > goalTolerance) {
        long stepsNeeded = abs(errorTicks) / encMult[i];
        if (stepsNeeded == 0) stepsNeeded = 1;
        
        if ((errorTicks * encDir[i]) < 0) {
          stepsNeeded = -stepsNeeded;
        }

        steppers[i].move(stepsNeeded);
        movedThisCycle = true;
      }
    }
  }

  if (movedThisCycle) {
    bool stillRunning = true;
    while (stillRunning) {
      if (checkEstop()) break; 
      
      stillRunning = false;
      for (int i = 0; i < NUM_MOTORS; i++) {
        if (motorEnabled[i] && pulPins[i] != -1 && steppers[i].distanceToGo() != 0) {
          steppers[i].run();
          stillRunning = true;
        }
      }
    }
    safeDelay(50);
  }

  if (!estopActive) {
    if (zeroConfigServoPosSaved && customConfigServoPosSaved &&
        zeroConfigServoPos != customConfigServoPos) {
      moveGripperToSavedPosition(customConfigServoPos, "marked");
    }
    Serial.println("All active axes successfully returned to Custom Position.");
    if (activeMotorIdx < NUM_MOTORS) {
      printPositionReadout(activeMotorIdx);
    }
  }
}

void returnToZero() {
  Serial.println("Smoothly returning active encoders/steps and servo to zero...");

  // Closed-loop axes get an encoder goal of 0; open-loop axes move to step count 0 below
  for (int i = 0; i < NUM_MOTORS; i++) {
    if (motorEnabled[i] && !openLoop[i] && encoders[i] != nullptr) {
      targetEncGoal[i] = 0;
      goalInitialized[i] = true;
    }
  }

  bool movedThisCycle = false;
  for (int i = 0; i < NUM_MOTORS; i++) {
    if (!motorEnabled[i] || pulPins[i] == -1) continue;

    if (openLoop[i]) {
      // Open-loop: drive to the saved step count for the current zero.
      steppers[i].moveTo(zeroStepPosition[i]);
      if (steppers[i].distanceToGo() != 0) movedThisCycle = true;
    } else if (encoders[i] != nullptr) {
      long errorTicks = 0 - encoders[i]->read();
      
      if (abs(errorTicks) > zeroTolerance) {
        long stepsNeeded = abs(errorTicks) / encMult[i];
        if (stepsNeeded == 0) stepsNeeded = 1;
        
        if ((errorTicks * encDir[i]) < 0) {
          stepsNeeded = -stepsNeeded;
        }

        steppers[i].move(stepsNeeded);
        movedThisCycle = true;
      }
    }
  }

  if (movedThisCycle) {
    bool stillRunning = true;
    while (stillRunning) {
      if (checkEstop()) break; 
      
      stillRunning = false;
      for (int i = 0; i < NUM_MOTORS; i++) {
        if (motorEnabled[i] && pulPins[i] != -1 && steppers[i].distanceToGo() != 0) {
          steppers[i].run();
          stillRunning = true;
        }
      }
    }
    safeDelay(50);
  }

  if (!estopActive) {
    if (zeroConfigServoPosSaved && customConfigServoPosSaved &&
        zeroConfigServoPos != customConfigServoPos) {
      moveGripperToSavedPosition(zeroConfigServoPos, "zero");
    }
    Serial.println("All active axes successfully returned to zero.");
    if (activeMotorIdx < NUM_MOTORS) {
      printPositionReadout(activeMotorIdx);
    }
  }
}

void jogMotorSerial() {
  if (checkEstop()) {
    if (Serial.available() > 0) {
      char c = Serial.peek();
      if (c == 'u' || c == 'U') {
        Serial.read(); 
        if (digitalRead(ESTOP_PIN) == ESTOP_ACTIVE_STATE) {
          Serial.println("Cannot unlock: release the E-STOP button first.");
          return;
        }
        estopActive = false;
        estopPinTriggered = false;
        Serial.println("E-STOP Disabled. System Ready.");
        Serial.println("Canceled motion will not resume. New commands are enabled.");
      } else if (c == 'e' || c == 'E' || c == 'h' || c == 'H') {
        // Allow readouts
      } else {
        c = Serial.read();
        if (c != '\n' && c != '\r' && c != ' ') {
          Serial.println("System is in E-STOP. Movement locked. Press 'u' to unlock.");
        }
        return; 
      }
    } else {
      return;
    }
  }

  if (Serial.available() > 0) {
    char cmd = Serial.read();

    switch (cmd) {
      // --- DEDICATED STEPPER JOG KEYS ---
      case '+':
      case 'd':
      case 'D':
        if (activeMotorIdx < NUM_MOTORS) {
          Serial.print("Jogging Stepper HIGH: ");
          Serial.print(jogSteps);
          Serial.println(" steps");
          moveMotorWithPrediction(activeMotorIdx, jogSteps, HIGH);
        } else {
          Serial.println("Gripper selected. Use ']' or 'o' to jog Gripper HIGH.");
        }
        break;

      case '-':
      case 'a':
      case 'A':
        if (activeMotorIdx < NUM_MOTORS) {
          Serial.print("Jogging Stepper LOW: ");
          Serial.print(jogSteps);
          Serial.println(" steps");
          moveMotorWithPrediction(activeMotorIdx, jogSteps, LOW);
        } else {
          Serial.println("Gripper selected. Use '[' or 'k' to jog Gripper LOW.");
        }
        break;

      // --- DEDICATED GRIPPER JOG KEYS ---
      case ']':
      case 'o':
      case 'O':
        currentServoPos = constrain(currentServoPos + servoJogDegrees, 0, 180);
        gripperServo.write(currentServoPos);
        Serial.print("Jogging Gripper HIGH to: ");
        Serial.print(currentServoPos);
        Serial.println(" degrees");
        break;

      case '[':
      case 'k':
      case 'K':
        currentServoPos = constrain(currentServoPos - servoJogDegrees, 0, 180);
        gripperServo.write(currentServoPos);
        Serial.print("Jogging Gripper LOW to: ");
        Serial.print(currentServoPos);
        Serial.println(" degrees");
        break;

      case 't':
      case 'T':
        if (currentServoPos == gripperToggleOpenPos) {
          currentServoPos = gripperToggleClosedPos;
          Serial.print("Toggled Gripper to closed preset: ");
        } else {
          currentServoPos = gripperToggleOpenPos;
          Serial.print("Toggled Gripper to open preset: ");
        }
        gripperServo.write(currentServoPos);
        Serial.println(currentServoPos);
        break;

      // --- MOTOR SELECTION ---
      case '1':
        activeMotorIdx = 0;
        Serial.println("Selected Motor: J1");
        break;
      case '2':
        activeMotorIdx = 1;
        Serial.println("Selected Motor: J2");
        break; 
      case '3':
        activeMotorIdx = 2;
        Serial.println("Selected Motor: J3");
        break; 
      case '4':
        activeMotorIdx = 3;
        Serial.println("Selected Motor: J4");
        break; 
      case '5':
        activeMotorIdx = 4;
        Serial.println("Selected Motor: J5");
        break; 
      case '6':
        activeMotorIdx = 5;
        Serial.println("Selected Motor: J6");
        break;
      case '7':
        activeMotorIdx = GRIPPER_SEL;
        Serial.println("Selected: Gripper Servo (for status/zeroing)");
        break;

      case 'f':
        setMotorEnabled(activeMotorIdx, false);
        break;
      case 'F':
        setMotorEnabled(activeMotorIdx, true);
        break;

      // --- OPEN / CLOSED LOOP (selected stepper) ---
      case 'n':
        setOpenLoop(activeMotorIdx, true);
        break;
      case 'N':
        setOpenLoop(activeMotorIdx, false);
        break;

      // --- CONFIGURATION ---
      case 'g':
      case 'G':
        servoJogDegrees = (servoJogDegrees == 1) ? 10 : 1;
        Serial.print("Servo jog increment set to: ");
        Serial.print(servoJogDegrees);
        Serial.println(" degrees");
        break;

      case 's':
      case 'S': {
        int newSteps = Serial.parseInt();
        if (newSteps > 0) {
          jogSteps = newSteps;
          Serial.print("Updated jogSteps to: ");
          Serial.println(jogSteps);
        }
        break;
      }
      
      case 'v':
      case 'V': {
        float newSpeed = Serial.parseFloat();
        if (newSpeed > 0) {
          speedLimit = newSpeed;
          for (int i = 0; i < NUM_MOTORS; i++) {
            if (pulPins[i] != -1) steppers[i].setMaxSpeed(speedLimit);
          }
          Serial.print("Updated Max Speed to: ");
          Serial.println(speedLimit);
        }
        break;
      }

      case 'q':
      case 'Q': {
        float newAccel = Serial.parseFloat();
        if (newAccel > 0) {
          accelLimit = newAccel;
          for (int i = 0; i < NUM_MOTORS; i++) {
            if (pulPins[i] != -1) steppers[i].setAcceleration(accelLimit);
          }
          Serial.print("Updated Acceleration to: ");
          Serial.println(accelLimit);
        }
        break;
      }

      case 'c':
      case 'C':
        enableClosedLoopGoal = !enableClosedLoopGoal;
        if (enableClosedLoopGoal) {
          for (int i = 0; i < NUM_MOTORS; i++) {
            if (encoders[i] != nullptr) targetEncGoal[i] = encoders[i]->read();
          }
        }
        Serial.print("Closed-Loop Goal Maintenance: ");
        Serial.println(enableClosedLoopGoal ? "ENABLED" : "DISABLED");
        break;

      // --- SYSTEM ACTIONS ---
      case 'e':
      case 'E':
        if (activeMotorIdx == GRIPPER_SEL) {
          Serial.print("Gripper Servo Position: ");
          Serial.print(currentServoPos);
          Serial.print(" | Zero Config Pos: ");
          Serial.print(zeroConfigServoPos);
          Serial.print(" | Marked Config Pos: ");
          Serial.println(customConfigServoPos);
        } else if (encoders[activeMotorIdx] != nullptr) {
          Serial.print("Active Motor Encoder Count: ");
          Serial.print(encoders[activeMotorIdx]->read());
          Serial.print(" | Target Goal: ");
          if (openLoop[activeMotorIdx]) Serial.print("n/a");
          else Serial.print(targetEncGoal[activeMotorIdx]);
          Serial.print(" | Loop: ");
          Serial.print(openLoop[activeMotorIdx] ? "OPEN" : "CLOSED");
          Serial.print(" | Step Count: ");
          Serial.print(steppers[activeMotorIdx].currentPosition());
          Serial.print(" | Motion: ");
          Serial.println(motorEnabled[activeMotorIdx] ? "ENABLED" : "DISABLED");
        } else {
          Serial.println("No encoder on active motor.");
        }
        break;
        
      case 'h':
      case 'H':
        printLimitStatus();
        break;

      case 'l':
      case 'L':
        if (activeMotorIdx == GRIPPER_SEL) {
          Serial.println("Homing does not apply to the gripper servo. Select J1-J6 first.");
        } else {
          homeMotor(activeMotorIdx);
        }
        break;

      case 'r':
      case 'R':
        resetAllMotorsToZero();
        zeroConfigServoPos = currentServoPos;
        zeroConfigServoPosSaved = true;
        Serial.print("Gripper zero-configuration angle saved at: ");
        Serial.println(zeroConfigServoPos);
        break;

      case 'z':
      case 'Z':
        returnToZero();
        break;

      case 'm':
      case 'M':
        saveCustomPosition();
        break;

      case 'p':
      case 'P':
        returnToCustomPosition();
        break;

      case 'u': 
      case 'U':
        Serial.println("System is not in E-STOP.");
        break;
        
      case 'x':
      case 'X':
        // The checkEstop() routine catches this early
        break;

      // --- RS-485 / MODBUS ---
      case 'b':
      case 'B': {
        long newBaud = Serial.parseInt();
        if (newBaud > 0) {
          rs485Baud = newBaud;
          RS485_PORT.end();
          RS485_PORT.begin(rs485Baud, RS485_CONFIG);
          Serial.print("RS-485 baud rate set to: ");
          Serial.println(rs485Baud);
        } else {
          Serial.print("RS-485 baud rate is: ");
          Serial.println(rs485Baud);
        }
        break;
      }

      case 'w':
      case 'W':
      case 'y':
      case 'Y': {
        bool withCrc = (cmd == 'y' || cmd == 'Y');
        String line = Serial.readStringUntil('\n');
        uint8_t buf[66];
        size_t n = parseHexBytes(line, buf, sizeof(buf) - 2);
        if (n == 0) {
          Serial.println("Usage: w 01 03 00 00 00 01   (hex bytes; y appends Modbus CRC16)");
        } else {
          sendRS485(buf, n, withCrc);
        }
        break;
      }

      case 'i':
      case 'I':
        rs485Monitor = !rs485Monitor;
        Serial.print("RS-485 receive printing: ");
        Serial.println(rs485Monitor ? "ENABLED" : "DISABLED");
        break;

      case '\n':
      case '\r':
      case ' ':
        break;

      default:
        Serial.print("Unknown command: ");
        Serial.println(cmd);
        break;
    }
  }
}

void testAllMotors(int steps, uint8_t direction) {
  long stepTarget = (direction == HIGH) ? steps : -steps;
  
  for (int i = 0; i < NUM_MOTORS; i++) {
    if (motorEnabled[i] && pulPins[i] != -1) steppers[i].move(stepTarget);
  }

  bool stillRunning = true;
  while (stillRunning) {
    if (checkEstop()) break;
    
    stillRunning = false;
    for (int i = 0; i < NUM_MOTORS; i++) {
      if (motorEnabled[i] && pulPins[i] != -1 && steppers[i].distanceToGo() != 0) {
        steppers[i].run();
        stillRunning = true;
      }
    }
  }
}

void loop() {
  while (testSerialJog && !testOneMotor && !testAll) {
    jogMotorSerial();
    maintainEncoderGoals();
    pollRS485();
  }

  while (testOneMotor && !testAll) {
    moveMotorWithPrediction(0, stepsPer90, LOW);
    safeDelay(500);
    moveMotorWithPrediction(0, stepsPer90, HIGH);
    safeDelay(1000);
    moveMotorWithPrediction(0, stepsPer90, HIGH);
    safeDelay(500);
    moveMotorWithPrediction(0, stepsPer90, LOW);
    safeDelay(1000);
  }

  while (testAll && safety && !testOneMotor) {
    testAllMotors(stepsPer90, LOW);
    safeDelay(500);
    testAllMotors(stepsPer90, HIGH);
    safeDelay(1000);
    testAllMotors(stepsPer90, HIGH);
    safeDelay(500);
    testAllMotors(stepsPer90, LOW);
    safeDelay(1000);
  }
}