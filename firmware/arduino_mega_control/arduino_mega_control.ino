#include <Servo.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// --- Pin & Motor Polarity Definitions ---
constexpr uint8_t LEFT_ESC_PIN = 9;
constexpr uint8_t RIGHT_ESC_PIN = 10;
constexpr int LEFT_DIR = 1;    // +1 = normal polarity
constexpr int RIGHT_DIR = -1;  // -1 = inverted polarity for mirrored chassis mounting

// --- Mtronics Viper Marine 15A ESC PWM Bounds (microseconds) ---
constexpr int PWM_MIN_US = 1000;      // Full reverse
constexpr int PWM_NEUTRAL_US = 1500;  // Neutral / Stop / Arming pulse
constexpr int PWM_MAX_US = 2000;      // Full forward

// --- Safety & Timing Constants ---
constexpr unsigned long SERIAL_BAUD = 115200;
constexpr unsigned long FAILSAFE_TIMEOUT_MS = 250;  // <250 ms watchdog requirement
constexpr unsigned long TELEMETRY_PERIOD_MS = 40;   // 25 Hz telemetry output
constexpr unsigned long ESC_ARM_DELAY_MS = 2500;    // 2.5 s neutral pulse to arm ESC
constexpr unsigned long CALIBRATE_DURATION_MS = 3000;  // 3 s slow-spin window for encoder calibration
constexpr unsigned long BENCH_MAX_DURATION_MS = 60000;  // 60 s hard cap on bench mode

// --- Closed-loop velocity PID constants ---
// AMT102-V factory preset: 2048 PPR * 4x quadrature = 8192 counts per revolution.
constexpr float WHEEL_RADIUS_M = 0.130f;
constexpr float COUNTS_PER_REV = 8192.0f;
constexpr float METERS_PER_TICK = (2.0f * 3.14159265f * WHEEL_RADIUS_M) / COUNTS_PER_REV;
constexpr float MAX_WHEEL_SPEED_MPS = 0.50f;      // Matches arduino_bridge_node max_linear_speed_mps
constexpr unsigned long PID_PERIOD_MS = 40;       // 25 Hz fixed control loop (dt = 0.040 s)
constexpr float PID_DT_S = PID_PERIOD_MS / 1000.0f;
constexpr float STALL_CMD_THRESHOLD = 0.15f;      // |normCmd| above this counts as "commanded motion"
constexpr unsigned long STALL_TIMEOUT_MS = 200;   // zero ticks for this long while commanded -> stall
constexpr float PID_STOP_EPS_MPS = 0.005f;        // target below this -> integrator reset, output 0
constexpr float PID_INTEGRAL_LIMIT = 0.40f;       // anti-windup clamp on the integral term

// --- Encoder pins (AMT102-V quadrature, factory preset 2048 PPR -> 4x = 8192 CPR) ---
// NOTE: The encoders are mounted at their factory DIP preset (2048 PPR), so the
// DIP switches no longer define the resolution. 4x quadrature decoding yields
// 8192 counts per revolution.
constexpr uint8_t LEFT_ENC_A = 2;
constexpr uint8_t LEFT_ENC_B = 3;
constexpr uint8_t RIGHT_ENC_A = 18;
constexpr uint8_t RIGHT_ENC_B = 19;

// 4x Quadrature state lookup table: index = (prevState << 2) | currState
const int8_t QEM_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

volatile uint8_t prevLeftState = 0;
volatile uint8_t prevRightState = 0;

Servo leftEsc;
Servo rightEsc;

// Serial frame buffer for "<L_speed,R_speed\n>"
constexpr size_t RX_BUF_SIZE = 48;
char rxBuffer[RX_BUF_SIZE];
size_t rxIndex = 0;
bool inFrame = false;

unsigned long lastValidCmdMs = 0;
unsigned long lastTelemetryMs = 0;
bool failsafeEngaged = true;

// Encoder tick counters (updated by quadrature ISRs on pins 2/3/18/19)
volatile long leftTicks = 0;
volatile long rightTicks = 0;

// Encoder calibration state: while active, wheels are driven slowly so the
// bridge can count ticks per wheel revolution and compute counts_per_rev.
bool calibrating = false;
unsigned long calibrateStartMs = 0;
// 0.30 (was 0.15): at 8192 CPR the slower speed produced too few ticks in the
// 3 s window for a statistically meaningful counts-per-rev measurement.
constexpr float CALIBRATE_SPEED = 0.30f;  // slow, safe spin speed during calibration

// Bench mode state: manual pulse-width control for hardware bring-up and
// diagnosis, replacing the standalone motor_bench_calibration sketch.
// Entered only while the failsafe is engaged (never hijacks active driving),
// auto-exits after BENCH_MAX_DURATION_MS, and is killed by the 250 ms
// serial-timeout failsafe like any other mode.
bool benchMode = false;
unsigned long benchStartMs = 0;
int benchLeftUs = PWM_NEUTRAL_US;
int benchRightUs = PWM_NEUTRAL_US;

// --- Closed-loop velocity PID state ---
// Defaults to OPEN-LOOP on boot for demonstration safety; enable via "<PID,1>".
bool closedLoopEnabled = false;
float targetLeftNorm = 0.0f;   // latest normalized drive command (open-loop or PID target)
float targetRightNorm = 0.0f;
long prevLeftTicks = 0;
long prevRightTicks = 0;
unsigned long lastPidMs = 0;
unsigned long leftStallMs = 0;
unsigned long rightStallMs = 0;
bool stallLatched = false;     // latches on stall until command cleared or <PID,0>

// Discrete velocity PID with feedforward, derivative-on-measurement and
// clamped-integral anti-windup. One instance per wheel.
struct VelocityPID {
  float kp = 0.80f;
  float ki = 1.20f;
  float kd = 0.02f;
  float integral = 0.0f;
  float prevMeasMps = 0.0f;
  float integralLimit = PID_INTEGRAL_LIMIT;

  void reset() {
    integral = 0.0f;
    prevMeasMps = 0.0f;
  }

  float compute(float targetMps, float measMps, float dt) {
    // Stop command: zero output and reset so no windup survives a halt.
    if (fabs(targetMps) < PID_STOP_EPS_MPS) {
      reset();
      return 0.0f;
    }
    float error = targetMps - measMps;
    integral += error * dt;
    if (integral > integralLimit) integral = integralLimit;
    if (integral < -integralLimit) integral = -integralLimit;

    // Derivative on measurement avoids setpoint-step derivative kick.
    float dMeas = (measMps - prevMeasMps) / dt;
    prevMeasMps = measMps;

    float ffNorm = targetMps / MAX_WHEEL_SPEED_MPS;
    float pidTrim = (kp * error) + (ki * integral) - (kd * dMeas);
    float outNorm = ffNorm + pidTrim;

    if (outNorm > 1.0f) outNorm = 1.0f;
    if (outNorm < -1.0f) outNorm = -1.0f;
    return outNorm;
  }
};

VelocityPID leftPid;
VelocityPID rightPid;

void updateLeftEncoder() {
  uint8_t curr = (digitalRead(LEFT_ENC_A) << 1) | digitalRead(LEFT_ENC_B);
  leftTicks += QEM_TABLE[(prevLeftState << 2) | curr];
  prevLeftState = curr;
}

void updateRightEncoder() {
  uint8_t curr = (digitalRead(RIGHT_ENC_A) << 1) | digitalRead(RIGHT_ENC_B);
  // Negate (-=) if right motor is physically mirrored on the chassis
  rightTicks += QEM_TABLE[(prevRightState << 2) | curr];
  prevRightState = curr;
}

float clampFloat(float val, float low, float high) {
  if (val < low) return low;
  if (val > high) return high;
  return val;
}

int speedToMicroseconds(float normSpeed, int dirSign) {
  float signedSpeed = clampFloat(normSpeed * static_cast<float>(dirSign), -1.0f, 1.0f);
  // Deadband around 0.0 to prevent ESC crawl
  if (signedSpeed > -0.01f && signedSpeed < 0.01f) {
    return PWM_NEUTRAL_US;
  }
  return PWM_NEUTRAL_US + static_cast<int>(signedSpeed * 500.0f);
}

void applyNeutralFailsafe() {
  leftEsc.writeMicroseconds(PWM_NEUTRAL_US);
  rightEsc.writeMicroseconds(PWM_NEUTRAL_US);
}

void startCalibration() {
  calibrating = true;
  calibrateStartMs = millis();
  noInterrupts();
  leftTicks = 0;
  rightTicks = 0;
  interrupts();
  Serial.println("<CAL_START>");
}

void endCalibration() {
  calibrating = false;
  applyNeutralFailsafe();
  noInterrupts();
  long lCopy = leftTicks;
  long rCopy = rightTicks;
  interrupts();
  Serial.print("<CAL_DONE,");
  Serial.print(lCopy);
  Serial.print(',');
  Serial.println(rCopy);
}

void enterBenchMode() {
  benchMode = true;
  benchStartMs = millis();
  benchLeftUs = PWM_NEUTRAL_US;
  benchRightUs = PWM_NEUTRAL_US;
  applyNeutralFailsafe();
  Serial.println("<BENCH_ON>");
}

void exitBenchMode() {
  benchMode = false;
  applyNeutralFailsafe();
  Serial.println("<BENCH_OFF>");
}

// Handle a "BENCH,..." packet. Defined before parsePacket() so no forward
// declaration is needed.
//   "BENCH,1"                        -> enter (only while failsafe engaged & not calibrating)
//   "BENCH,0"                        -> exit
//   "BENCH,P" / "BENCH,P,L" / "BENCH,P,R" -> set pulse width in microseconds
void handleBenchPacket(const char* packet, char* firstComma) {
  char* secondComma = strchr(firstComma + 1, ',');

  if (secondComma == nullptr) {
    // Two-field form: BENCH,<action>
    if (firstComma[1] == '1') {
      if (!benchMode && !calibrating && failsafeEngaged) {
        enterBenchMode();
      } else {
        Serial.println("<BENCH_REJECT>");  // refused: driving, calibrating, or already on
      }
    } else if (firstComma[1] == '0') {
      if (benchMode) {
        exitBenchMode();
      } else {
        Serial.println("<BENCH_OFF>");  // idempotent confirm
      }
    } else {
      Serial.println("<BENCH_ERR>");
    }
    return;
  }

  // Three-field form: BENCH,<pulse>,<wheel?>
  if (!benchMode) {
    Serial.println("<BENCH_REJECT>");  // pulse commands only valid inside bench mode
    return;
  }

  long pulseUs = strtol(firstComma + 1, nullptr, 10);
  if (pulseUs < PWM_MIN_US || pulseUs > PWM_MAX_US) {
    Serial.println("<BENCH_ERR>");
    return;
  }

  char wheel = secondComma[1];
  if (wheel == 'L') {
    benchLeftUs = static_cast<int>(pulseUs);
  } else if (wheel == 'R') {
    benchRightUs = static_cast<int>(pulseUs);
  } else if (wheel == '\0') {
    benchLeftUs = static_cast<int>(pulseUs);   // both wheels
    benchRightUs = static_cast<int>(pulseUs);
  } else {
    Serial.println("<BENCH_ERR>");
    return;
  }

  Serial.print("<BENCH_SET,");
  Serial.print(benchLeftUs);
  Serial.print(',');
  Serial.println(benchRightUs);
}

// Handle a "PID,..." or "GAIN,..." packet.
//   "PID,1"            -> enable closed-loop velocity PID (resets integrators)
//   "PID,0"            -> revert to pure open-loop (resets integrators, clears stall latch)
//   "GAIN,kp,ki,kd"    -> live-update gains during Foxglove step-response tuning
// Replies: <PID_ON> / <PID_OFF> / <GAIN_SET,kp,ki,kd> / <PID_ERR>
void handlePidPacket(const char* packet, char* firstComma) {
  if (strncmp(packet, "PID", 3) == 0) {
    char* secondComma = strchr(firstComma + 1, ',');
    if (secondComma == nullptr) {
      // Two-field form: PID,<0|1>
      if (firstComma[1] == '1') {
        closedLoopEnabled = true;
        stallLatched = false;
        leftPid.reset();
        rightPid.reset();
        Serial.println("<PID_ON>");
      } else if (firstComma[1] == '0') {
        closedLoopEnabled = false;
        stallLatched = false;
        leftPid.reset();
        rightPid.reset();
        Serial.println("<PID_OFF>");
      } else {
        Serial.println("<PID_ERR>");
      }
    } else {
      Serial.println("<PID_ERR>");
    }
    return;
  }

  if (strncmp(packet, "GAIN", 4) == 0) {
    char* p1 = strchr(firstComma + 1, ',');
    char* p2 = (p1 != nullptr) ? strchr(p1 + 1, ',') : nullptr;
    if (p1 == nullptr || p2 == nullptr) {
      Serial.println("<PID_ERR>");
      return;
    }
    float kp = static_cast<float>(strtod(firstComma + 1, nullptr));
    float ki = static_cast<float>(strtod(p1 + 1, nullptr));
    float kd = static_cast<float>(strtod(p2 + 1, nullptr));
    // Sanity bounds: reject NaN/garbage and absurd gains that would slam the ESCs.
    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
        fabs(kp) > 20.0f || fabs(ki) > 50.0f || fabs(kd) > 5.0f) {
      Serial.println("<PID_ERR>");
      return;
    }
    leftPid.kp = rightPid.kp = kp;
    leftPid.ki = rightPid.ki = ki;
    leftPid.kd = rightPid.kd = kd;
    leftPid.reset();
    rightPid.reset();
    Serial.print("<GAIN_SET,");
    Serial.print(kp, 3);
    Serial.print(',');
    Serial.print(ki, 3);
    Serial.print(',');
    Serial.println(kd, 3);
    return;
  }

  Serial.println("<PID_ERR>");
}

void parsePacket(const char* packet) {
  // Expected formats:
  //   "L_speed,R_speed"  (e.g., "0.500,-0.250")  -> drive command
  //   "CAL,1" / "CAL,0"                          -> start / stop encoder calibration
  //   "BENCH,1" / "BENCH,0"                      -> enter / exit bench mode
  //   "BENCH,P" / "BENCH,P,L" / "BENCH,P,R"      -> set pulse width (1000-2000 us)
  //   "PID,1" / "PID,0"                          -> enable / disable closed-loop velocity PID
  //   "GAIN,kp,ki,kd"                            -> live-update PID gains
  char* commaPtr = strchr(packet, ',');
  if (commaPtr == nullptr) {
    return;
  }

  if (strncmp(packet, "PID", 3) == 0 || strncmp(packet, "GAIN", 4) == 0) {
    // Strip the trailing ",CK" checksum field first (readSerialStream() already
    // validated it), then dispatch the PID/GAIN command.
    char* ckComma = strrchr(packet, ',');
    if (ckComma != nullptr) {
      *ckComma = '\0';
    }
    char* pidComma = strchr(packet, ',');
    if (pidComma == nullptr) {
      return;
    }
    handlePidPacket(packet, pidComma);
    lastValidCmdMs = millis();
    return;
  }

  if (strncmp(packet, "BENCH", 5) == 0) {
    // Strip the trailing ",CK" checksum field first (readSerialStream() already
    // validated it), then dispatch the BENCH command.
    char* ckComma = strrchr(packet, ',');
    if (ckComma != nullptr) {
      *ckComma = '\0';
    }
    // Re-locate the first comma after the checksum field was removed.
    char* benchComma = strchr(packet, ',');
    if (benchComma == nullptr) {
      return;
    }
    handleBenchPacket(packet, benchComma);
    lastValidCmdMs = millis();
    return;
  }

  if (strncmp(packet, "CAL", 3) == 0) {
    bool startCal = (commaPtr[1] == '1');
    if (startCal && !calibrating) {
      startCalibration();
    } else if (!startCal && calibrating) {
      endCalibration();
    } else if (!startCal) {
      // CAL,0 while not calibrating: nothing to abort, just confirm.
      Serial.println("<CAL_ABORT>");
    }
    lastValidCmdMs = millis();
    return;
  }

  // Strip the trailing ",CK" checksum field the bridge appends before parsing
  // the drive command (readSerialStream() already validated it).
  char* ckComma = strrchr(packet, ',');
  if (ckComma != nullptr) {
    *ckComma = '\0';
  }

  // Re-locate the L,R separator after stripping the checksum field.
  commaPtr = strchr(packet, ',');
  if (commaPtr == nullptr) {
    return;
  }

  float leftCmd = static_cast<float>(strtod(packet, nullptr));
  float rightCmd = static_cast<float>(strtod(commaPtr + 1, nullptr));

  // Cache the normalized targets. When closed-loop PID is enabled the actual
  // PWM is computed by updateVelocityControl() at 25 Hz; open-loop mode still
  // writes PWM directly here for zero-latency bench response.
  targetLeftNorm = clampFloat(leftCmd, -1.0f, 1.0f);
  targetRightNorm = clampFloat(rightCmd, -1.0f, 1.0f);

  if (!closedLoopEnabled) {
    int leftUs = speedToMicroseconds(targetLeftNorm, LEFT_DIR);
    int rightUs = speedToMicroseconds(targetRightNorm, RIGHT_DIR);
    leftEsc.writeMicroseconds(leftUs);
    rightEsc.writeMicroseconds(rightUs);
  }

  lastValidCmdMs = millis();
  failsafeEngaged = false;
  digitalWrite(LED_BUILTIN, HIGH);
}

// Fixed-rate 25 Hz closed-loop velocity control.
// Called from loop() whenever the sketch is actively driving (not calibrating,
// not in bench mode, failsafe disengaged). Computes wheel speeds from the
// quadrature tick deltas, runs the per-wheel PID, and writes the resulting PWM.
void updateVelocityControl(unsigned long now) {
  if ((now - lastPidMs) < PID_PERIOD_MS) {
    return;
  }
  lastPidMs = now;

  noInterrupts();
  long lTicksNow = leftTicks;
  long rTicksNow = rightTicks;
  interrupts();

  long dLeft = lTicksNow - prevLeftTicks;
  long dRight = rTicksNow - prevRightTicks;
  prevLeftTicks = lTicksNow;
  prevRightTicks = rTicksNow;

  // Encoder stall/disconnect watchdog: commanded motion with zero ticks for
  // STALL_TIMEOUT_MS -> snap to neutral and LATCH until the command is cleared
  // (|target| <= threshold) or closed-loop is disabled via <PID,0>.
  bool leftCommanded = fabs(targetLeftNorm) > STALL_CMD_THRESHOLD;
  bool rightCommanded = fabs(targetRightNorm) > STALL_CMD_THRESHOLD;
  leftStallMs = (leftCommanded && dLeft == 0) ? (leftStallMs + PID_PERIOD_MS) : 0;
  rightStallMs = (rightCommanded && dRight == 0) ? (rightStallMs + PID_PERIOD_MS) : 0;
  if (!stallLatched && (leftStallMs > STALL_TIMEOUT_MS || rightStallMs > STALL_TIMEOUT_MS)) {
    stallLatched = true;
    leftPid.reset();
    rightPid.reset();
    applyNeutralFailsafe();
    Serial.print("<STALL,");
    Serial.println((leftStallMs > STALL_TIMEOUT_MS) ? 'L' : 'R');
    return;
  }
  // Latch re-arm: a cleared command or an explicit <PID,0> releases it.
  if (stallLatched && !leftCommanded && !rightCommanded) {
    stallLatched = false;
    leftPid.reset();
    rightPid.reset();
  }
  if (stallLatched) {
    return;  // hold neutral while latched
  }

  float measLeftMps = (static_cast<float>(dLeft) * METERS_PER_TICK) / PID_DT_S;
  float measRightMps = (static_cast<float>(dRight) * METERS_PER_TICK) / PID_DT_S;

  float targetLeftMps = targetLeftNorm * MAX_WHEEL_SPEED_MPS;
  float targetRightMps = targetRightNorm * MAX_WHEEL_SPEED_MPS;

  float uLeft = leftPid.compute(targetLeftMps, measLeftMps, PID_DT_S);
  float uRight = rightPid.compute(targetRightMps, measRightMps, PID_DT_S);

  leftEsc.writeMicroseconds(speedToMicroseconds(uLeft, LEFT_DIR));
  rightEsc.writeMicroseconds(speedToMicroseconds(uRight, RIGHT_DIR));
}

// Simple additive checksum: sum of all bytes in the frame body (between '<' and '>'),
// masked to 8 bits. The bridge appends it as ",CK" before the closing '>'.
// A mismatch means a corrupted/garbled packet (EMI on long leads, brown-out glitch),
// so the packet is discarded instead of driving the motors with garbage values.
uint8_t frameChecksum(const char* body) {
  uint8_t sum = 0;
  for (size_t i = 0; body[i] != '\0'; i++) {
    sum += static_cast<uint8_t>(body[i]);
  }
  return sum;
}

void readSerialStream() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '<') {
      inFrame = true;
      rxIndex = 0;
    } else if (c == '>' && inFrame) {
      rxBuffer[rxIndex] = '\0';
      // Checksum validation: last comma-separated field is the expected sum.
      char* lastComma = strrchr(rxBuffer, ',');
      bool checksumOk = true;
      if (lastComma != nullptr) {
        char* ckEnd = lastComma;
        unsigned long expected = strtoul(lastComma + 1, &ckEnd, 10);
        if (ckEnd == lastComma + 1 || *ckEnd != '\0') {
          checksumOk = false;  // trailing garbage after checksum
        } else if (expected != frameChecksum(rxBuffer)) {
          checksumOk = false;
        }
        if (!checksumOk) {
          Serial.println("<CK_ERR>");
        }
      }
      if (checksumOk) {
        parsePacket(rxBuffer);
      }
      inFrame = false;
      rxIndex = 0;
    } else if (inFrame) {
      if (rxIndex < RX_BUF_SIZE - 1) {
        rxBuffer[rxIndex++] = c;
      } else {
        // Buffer overflow protection: discard malformed frame
        inFrame = false;
        rxIndex = 0;
      }
    }
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  // Encoder quadrature inputs with rising-edge ISRs (pins 2/3 on Mega are INT4/INT3)
  pinMode(LEFT_ENC_A, INPUT);
  pinMode(LEFT_ENC_B, INPUT);
  pinMode(RIGHT_ENC_A, INPUT);
  pinMode(RIGHT_ENC_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A), updateLeftEncoder, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), updateRightEncoder, RISING);

  Serial.begin(SERIAL_BAUD);

  leftEsc.attach(LEFT_ESC_PIN, PWM_MIN_US, PWM_MAX_US);
  rightEsc.attach(RIGHT_ESC_PIN, PWM_MIN_US, PWM_MAX_US);

  // Arm Mtronics ESCs by holding neutral 1500 us pulse on boot
  applyNeutralFailsafe();
  delay(ESC_ARM_DELAY_MS);

  lastValidCmdMs = millis();
  lastTelemetryMs = millis();
  lastPidMs = millis();

  // Tell the bridge the sketch is running and ESCs are armed.
  // (The bridge stays silent until it sees this or a telemetry frame, so the
  //  STK500 bootloader can exit cleanly after the DTR reset on port open.)
  Serial.println("<READY>");
}

void loop() {
  readSerialStream();

  unsigned long now = millis();

  // Auto-stop calibration after the fixed spin window so the wheels never keep turning
  if (calibrating && (now - calibrateStartMs) > CALIBRATE_DURATION_MS) {
    endCalibration();
  }

  // Auto-exit bench mode after the hard cap
  if (benchMode && (now - benchStartMs) > BENCH_MAX_DURATION_MS) {
    exitBenchMode();
    Serial.println("<BENCH_TIMEOUT>");
  }

  // Drive both wheels slowly forward while calibrating so the encoders
  // accumulate a known number of ticks for the counts-per-rev calculation.
  if (calibrating) {
    int calLeftUs = speedToMicroseconds(CALIBRATE_SPEED, LEFT_DIR);
    int calRightUs = speedToMicroseconds(CALIBRATE_SPEED, RIGHT_DIR);
    leftEsc.writeMicroseconds(calLeftUs);
    rightEsc.writeMicroseconds(calRightUs);
  } else if (benchMode) {
    // Bench mode: apply the manually-set pulse widths (already clamped by
    // handleBenchPacket) with the same polarity mapping as drive commands.
    leftEsc.writeMicroseconds(PWM_NEUTRAL_US +
                              static_cast<int>((benchLeftUs - PWM_NEUTRAL_US) * LEFT_DIR));
    rightEsc.writeMicroseconds(PWM_NEUTRAL_US +
                               static_cast<int>((benchRightUs - PWM_NEUTRAL_US) * RIGHT_DIR));
  } else if (closedLoopEnabled && !failsafeEngaged) {
    // Closed-loop velocity PID (task 4.2d): 25 Hz trim on top of the cached
    // normalized drive targets. Open-loop mode writes PWM directly in
    // parsePacket() instead, so this branch is the only actuator path here.
    updateVelocityControl(now);
  }

  // Microcontroller-level <250 ms serial timeout failsafe
  // (skipped while calibrating: the bridge drives the slow spin itself)
  if (!calibrating && (now - lastValidCmdMs) > FAILSAFE_TIMEOUT_MS) {
    if (!failsafeEngaged) {
      applyNeutralFailsafe();
      failsafeEngaged = true;
      digitalWrite(LED_BUILTIN, LOW);
    }
    // Zero windup across a link drop: reset both integrators and release any
    // stall latch so the next command starts from a clean PID state.
    leftPid.reset();
    rightPid.reset();
    stallLatched = false;
    leftStallMs = 0;
    rightStallMs = 0;
    // Serial silence always kills bench mode: pulses snap to neutral and
    // the mode exits, so a disconnected/corrupted link can never leave the
    // wheels driven by a stale bench pulse.
    if (benchMode) {
      benchMode = false;
      applyNeutralFailsafe();
      Serial.println("<BENCH_TIMEOUT>");
    }
  }

  // Stream structured telemetry back to arduino_bridge_node at 25 Hz
  if ((now - lastTelemetryMs) >= TELEMETRY_PERIOD_MS) {
    lastTelemetryMs = now;
    noInterrupts();
    long lCopy = leftTicks;
    long rCopy = rightTicks;
    interrupts();

    Serial.print('<');
    Serial.print(lCopy);
    Serial.print(',');
    Serial.print(rCopy);
    Serial.println(",0.00>");
  }
}