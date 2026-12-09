#include <Servo.h>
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

// --- Encoder pins (AMT102-V quadrature, DIP switches 0 0 1 1 = 256 PPR / 1024 CPR) ---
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
constexpr float CALIBRATE_SPEED = 0.15f;  // slow, safe spin speed during calibration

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

void parsePacket(const char* packet) {
  // Expected formats:
  //   "L_speed,R_speed"  (e.g., "0.500,-0.250")  -> drive command
  //   "CAL,1" / "CAL,0"                          -> start / stop encoder calibration
  char* commaPtr = strchr(packet, ',');
  if (commaPtr == nullptr) {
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

  int leftUs = speedToMicroseconds(leftCmd, LEFT_DIR);
  int rightUs = speedToMicroseconds(rightCmd, RIGHT_DIR);

  leftEsc.writeMicroseconds(leftUs);
  rightEsc.writeMicroseconds(rightUs);

  lastValidCmdMs = millis();
  failsafeEngaged = false;
  digitalWrite(LED_BUILTIN, HIGH);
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

  // Drive both wheels slowly forward while calibrating so the encoders
  // accumulate a known number of ticks for the counts-per-rev calculation.
  if (calibrating) {
    int calLeftUs = speedToMicroseconds(CALIBRATE_SPEED, LEFT_DIR);
    int calRightUs = speedToMicroseconds(CALIBRATE_SPEED, RIGHT_DIR);
    leftEsc.writeMicroseconds(calLeftUs);
    rightEsc.writeMicroseconds(calRightUs);
  }

  // Microcontroller-level <250 ms serial timeout failsafe
  // (skipped while calibrating: the bridge drives the slow spin itself)
  if (!calibrating && (now - lastValidCmdMs) > FAILSAFE_TIMEOUT_MS) {
    if (!failsafeEngaged) {
      applyNeutralFailsafe();
      failsafeEngaged = true;
      digitalWrite(LED_BUILTIN, LOW);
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