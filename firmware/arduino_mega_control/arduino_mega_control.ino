#include <Arduino.h>
#include <Servo.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "esc_calibration.h"

// ------ ESC Pins and Motor Direction ------
constexpr uint8_t LEFT_ESC_PIN = 9;     // Arduino signal pin for the left ESC
constexpr uint8_t RIGHT_ESC_PIN = 10;   // Arduino signal pin for the right ESC
constexpr int LEFT_ESC_DIR = -1;         // Invert the left ESC command for the mirrored motor mounting.
constexpr int RIGHT_ESC_DIR = 1;       // Keep the right ESC command direction unchanged.

// ------ Mtronics Viper Marine 15A ESC Pulse Width Limits (us) ------
constexpr int PWM_MIN_US = 1000;      // Minimum ESC pulse width
constexpr int PWM_NEUTRAL_US = 1500;  // Neutral pulse width used for stop, arming and failsafe
constexpr int PWM_MAX_US = 2000;      // Maximum ESC pulse width

// ------ Safety and Timing Constants ------
constexpr unsigned long SERIAL_BAUD = 115200;       // Serial baud rate
constexpr unsigned long FAILSAFE_TIMEOUT_MS = 250;  // Serial command timeout in milliseconds (currently 25,000,000 ms).
constexpr unsigned long TELEMETRY_PERIOD_MS = 40;   // Telemetry interval (25 Hz)
constexpr unsigned long ESC_ARM_DELAY_MS = 2500;    // Hold both ESCs at neutral for 2.5 s to arm them.

Servo leftEsc;
Servo rightEsc;

// ------ Receive Buffer for Serial Frames in the Form "<L_speed,R_speed>" ------
constexpr size_t RX_BUF_SIZE = 48;  // Receive buffer capacity, including the null terminator
char rxBuffer[RX_BUF_SIZE];         // Buffer for the current serial frame
size_t rxIndex = 0;                 // Next write position in the receive buffer
bool inFrame = false;               // True between '<' and '>': store incoming bytes in rxBuffer. Otherwise, ignore them.

unsigned long lastValidCmdMs = 0;   // Time when the last valid command was accepted (ms)
unsigned long lastTelemetryMs = 0;  // Time when telemetry was last sent (ms)
bool failsafeEngaged = true;        // Start in failsafe and clear it when a valid command arrives.

float leftNormalizedCmd = 0.0;
float rightNormalizedCmd = 0.0;

// ------ Encoder Configuration ------
// AMT102-V configuration: 2048 PPR, with both A/B channels decoded at 4x.
constexpr int ENCODER_PPR = 2048;                          // Pulses per encoder shaft revolution on one channel
constexpr int ENCODER_COUNTS_PER_REV = ENCODER_PPR * 4;   // Counts per encoder shaft revolution after 4x decoding

constexpr float MAX_ENCODER_RPM = 100.0;                    // Target encoder shaft speed at full normalized command (RPM)

constexpr uint8_t LEFT_ENC_A = 2;                         // Arduino pin for channel A of the left encoder
constexpr uint8_t LEFT_ENC_B = 3;                         // Arduino pin for channel B of the left encoder
constexpr uint8_t RIGHT_ENC_A = 18;                       // Arduino pin for channel A of the right encoder
constexpr uint8_t RIGHT_ENC_B = 19;                       // Arduino pin for channel B of the right encoder

// Set the signs so both counts increase when the wheels turn toward the front of the chassis.
// Set these signs independently of LEFT_ESC_DIR and RIGHT_ESC_DIR.
constexpr int LEFT_ENC_DIR = 1;                           // Left encoder sign: +1 keeps the lookup result; -1 reverses it.
constexpr int RIGHT_ENC_DIR = -1;                          // Right encoder sign: +1 keeps the lookup result; -1 reverses it.

// Encoder state: cumulative counts and previous A/B levels
volatile long leftTicks = 0;                              // Cumulative left encoder count
volatile long rightTicks = 0;                             // Cumulative right encoder count
volatile uint8_t prevLeftState = 0;                       // Previous A/B logic state of the left encoder
volatile uint8_t prevRightState = 0;                      // Previous A/B logic state of the right encoder

// 4x quadrature decoding lookup table
// Use the previous and current A/B states to obtain the count change: +1, -1, or 0.
constexpr int8_t QEM_TABLE[16] = {
   0,  1, -1,  0,     // Previous state 00; columns represent current states 00, 01, 10, and 11.
  -1,  0,  0,  1,     // Previous state 01
   1,  0,  0, -1,     // Previous state 10
   0, -1,  1,  0      // Previous state 11
};

// ------ RPM Measurement ------
constexpr unsigned long RPM_SAMPLE_PERIOD_MS = 50;    // RPM update period (20 Hz)

unsigned long lastRpmSampleMs = 0;                    // Timestamp of the previous RPM sample (ms)
long lastLeftTicks = 0;                               // Left encoder count at the previous RPM sample
long lastRightTicks = 0;                              // Right encoder count at the previous RPM sample

float leftRpm = 0.0;                                  // Most recently calculated left encoder shaft speed (RPM)
float rightRpm = 0.0;                                 // Most recently calculated right encoder shaft speed (RPM)

// ------ PID State and Configuration ------
// Store the PID history for one wheel.
struct WheelPidState
{
  float integralRpmSec;     // Accumulated speed error for the integral term (RPM multiplied by seconds)
  float previousRpm;        // Measured speed from the previous PID update (RPM)
  bool hasPreviousRpm;      // True when a previous RPM measurement is available.
};

WheelPidState leftPid = {};
WheelPidState rightPid = {};

// PID gains
constexpr float WHEEL_KP = 0.7;     // Kp
constexpr float WHEEL_KI = 0.4;     // Ki
constexpr float WHEEL_KD = 0.1;     // Kd

// Clear the PID history and invalidate the previous RPM measurement.
void resetPidHistory(WheelPidState &pid)
{
  pid.integralRpmSec = 0.0;
  pid.previousRpm = 0.0;
  pid.hasPreviousRpm = false;
}

// Read the current A/B logic state of an encoder.
uint8_t readEncoderState(uint8_t pinA, uint8_t pinB)
{
  return (digitalRead(pinA) << 1) | digitalRead(pinB);
}

// Interrupt handler for the left encoder
void updateLeftEncoder()
{
  const uint8_t current = readEncoderState(LEFT_ENC_A, LEFT_ENC_B);
  const uint8_t index = (prevLeftState << 2) | current;
  leftTicks += LEFT_ENC_DIR * QEM_TABLE[index];
  prevLeftState = current;
}

// Interrupt handler for the right encoder
void updateRightEncoder()
{
  const uint8_t current = readEncoderState(RIGHT_ENC_A, RIGHT_ENC_B);
  const uint8_t index = (prevRightState << 2) | current;
  rightTicks += RIGHT_ENC_DIR * QEM_TABLE[index];
  prevRightState = current;
}

// Calculate and update both encoder shaft speeds.
void updateWheelRpm(float dtSec)
{
  noInterrupts();
  const long currentLeftTicks = leftTicks;
  const long currentRightTicks = rightTicks;
  interrupts();

  const long deltaLeftTicks = currentLeftTicks - lastLeftTicks;
  const long deltaRightTicks = currentRightTicks - lastRightTicks;

  const float rpmPerTick = 60.0 / (ENCODER_COUNTS_PER_REV * dtSec);

  leftRpm = deltaLeftTicks * rpmPerTick;
  rightRpm = deltaRightTicks * rpmPerTick;

  lastLeftTicks = currentLeftTicks;
  lastRightTicks = currentRightTicks;
}

// Clamp a value to the specified range.
float clampFloat(float val, float low, float high)
{
  if (val < low) return low;
  if (val > high) return high;
  return val;
}

// Calculate the pulse width offset using feedforward and PID feedback.
float calculateWheelPidEffortUs(WheelPidState &pid,
                               float targetRpm, float measuredRpm,
                               float dtSec, float baseEffortUs)
{
  if (targetRpm == 0.0 || dtSec <= 0.0)
  {
    resetPidHistory(pid);
    return 0.0;
  }

  const float errorRpm = targetRpm - measuredRpm;
  const float pUs = WHEEL_KP * errorRpm;

  float dUs = 0.0;
  if (pid.hasPreviousRpm && WHEEL_KD != 0.0)
  {
    dUs = -WHEEL_KD * (measuredRpm - pid.previousRpm) / dtSec;
  }

  const float maxEffortUs = PWM_MAX_US - PWM_NEUTRAL_US;
  const float lowUs = (targetRpm > 0.0) ? 0.0 : -maxEffortUs;
  const float highUs = (targetRpm > 0.0) ? maxEffortUs : 0.0;

  if (WHEEL_KI > 0.0)
  {
    const float nextIntegral = pid.integralRpmSec + errorRpm * dtSec;
    const float trialUs = baseEffortUs + pUs + WHEEL_KI * nextIntegral + dUs;
    const bool pushingPastLimit =
        (trialUs > highUs && errorRpm > 0.0) ||
        (trialUs < lowUs && errorRpm < 0.0);

    if (!pushingPastLimit)
    {
      pid.integralRpmSec = nextIntegral;
    }
  }

  const float iUs = WHEEL_KI * pid.integralRpmSec;
  const float effortUs = clampFloat(baseEffortUs + pUs + iUs + dUs,
                                    lowUs, highUs);

  pid.previousRpm = measuredRpm;
  pid.hasPreviousRpm = true;

  return effortUs;
}

// Convert a normalized wheel command to a target encoder shaft speed in RPM.
float normalizedCmdToTargetRpm(float normalizedCmd)
{
  return normalizedCmd * MAX_ENCODER_RPM;
}

// Look up the baseline pulse width offset from neutral for the target RPM.
bool targetRpmToBaseEffortUs(float targetRpm, bool isLeftWheel,float &baseEffortUs)
{
  if (!isfinite(targetRpm)) return false;

  const int escDir = isLeftWheel ? LEFT_ESC_DIR : RIGHT_ESC_DIR;
  const float pulseUs =
      EscCalibration::pulseUsFromRpm(isLeftWheel, targetRpm * escDir);

  baseEffortUs = (pulseUs - PWM_NEUTRAL_US) * escDir;
  return true;
}

// Calculate the closed-loop ESC pulse width for one wheel.
int calculateWheelPulseUs(WheelPidState &pid, float normalizedCmd,
                          float measuredRpm, float dtSec,
                          bool isLeftWheel, int escDir)
{
  if (fabsf(normalizedCmd) < 0.01)
  {
    resetPidHistory(pid);
    return PWM_NEUTRAL_US;
  }

  const float targetRpm = normalizedCmdToTargetRpm(normalizedCmd);
  float baseEffortUs = 0.0;

  if (!isfinite(targetRpm) || targetRpm == 0.0 ||
      !targetRpmToBaseEffortUs(targetRpm, isLeftWheel, baseEffortUs) ||
      !isfinite(baseEffortUs))
  {
    resetPidHistory(pid);
    return PWM_NEUTRAL_US;
  }

  const float effortUs = calculateWheelPidEffortUs(
      pid, targetRpm, measuredRpm, dtSec, baseEffortUs);

  const int escOffsetUs = static_cast<int>(roundf(effortUs * escDir));
  return PWM_NEUTRAL_US + escOffsetUs;
}

// Convert a normalized speed command to an ESC pulse width.
// int speedToMicroseconds(float normSpeed, int dirSign)
// {
//   float signedSpeed = clampFloat(normSpeed * static_cast<float>(dirSign), -1.0f, 1.0f);
//   // Deadband around 0.0 to prevent ESC crawl
//   if (signedSpeed > -0.01f && signedSpeed < 0.01f)
//   {
//     return PWM_NEUTRAL_US;
//   }
//   return PWM_NEUTRAL_US + static_cast<int>(signedSpeed * 500.0f);
// }

// Set both ESC outputs to neutral.
void applyNeutralFailsafe()
{
  leftEsc.writeMicroseconds(PWM_NEUTRAL_US);
  rightEsc.writeMicroseconds(PWM_NEUTRAL_US);
}

// Parse and validate the left and right wheel commands in a complete frame.
bool parseWheelCommands(const char *packet, float &leftCmd, float &rightCmd)
{
  char *leftEnd = nullptr;
  const double left = strtod(packet, &leftEnd);

  if (leftEnd == packet || *leftEnd != ',' || !isfinite(left) || left < -1.0 || left > 1.0)
  {
    return false;
  }

  const char *rightStart = leftEnd + 1;
  char *rightEnd = nullptr;
  const double right = strtod(rightStart, &rightEnd);

  if (rightEnd == rightStart || *rightEnd != '\0' || !isfinite(right) || right < -1.0 || right > 1.0)
  {
    return false;
  }

  leftCmd = static_cast<float>(left);
  rightCmd = static_cast<float>(right);
  return true;
}

// Validate and store wheel commands, then release failsafe and turn on the built-in LED.
void parsePacket(const char *packet)
{
  // Expected payload: "L_speed,R_speed" (e.g., "0.500,-0.250").
  // char *commaPtr = strchr(packet, ',');                 // Find the comma separating the two values.
  // if (commaPtr == nullptr)
  // {
  //   return;
  // }

  // float leftCmd = static_cast<float>(strtod(packet, nullptr));
  // float rightCmd = static_cast<float>(strtod(commaPtr + 1, nullptr));

  float leftCmd = 0.0;
  float rightCmd = 0.0;

  if (!parseWheelCommands(packet, leftCmd, rightCmd))   // Ignore the frame if either wheel command is invalid.
  {
    return;
  }

  leftNormalizedCmd = leftCmd;
  rightNormalizedCmd = rightCmd;

  if (fabsf(leftCmd) < 0.01f)
  {
    leftEsc.writeMicroseconds(PWM_NEUTRAL_US);
    resetPidHistory(leftPid);
  }

  if (fabsf(rightCmd) < 0.01f)
  {
    rightEsc.writeMicroseconds(PWM_NEUTRAL_US);
    resetPidHistory(rightPid);
  }

  lastValidCmdMs = millis();
  failsafeEngaged = false;
  digitalWrite(LED_BUILTIN, HIGH);                      // Turn on the built-in LED to indicate that a valid command was accepted and failsafe is inactive.
}

// Assemble incoming serial bytes into complete command frames.
void readSerialStream()
{
  while (Serial.available() > 0)
  {
    char c = static_cast<char>(Serial.read());
    if (c == '<')
    {
      inFrame = true;
      rxIndex = 0;
    } else if (c == '>' && inFrame)
    {
      rxBuffer[rxIndex] = '\0';
      parsePacket(rxBuffer);
      inFrame = false;
      rxIndex = 0;
    } else if (inFrame)
    {
      if (c != '\0' && rxIndex < RX_BUF_SIZE - 1)
      {
        rxBuffer[rxIndex++] = c;
      } else
      {
        // Discard the frame if it contains a null byte or exceeds the receive buffer capacity.
        inFrame = false;
        rxIndex = 0;
      }
    }
  }
}

void setup()
{
  // Initialize the built-in LED.
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  // Configure the encoder pins as inputs.
  pinMode(LEFT_ENC_A, INPUT);
  pinMode(LEFT_ENC_B, INPUT);
  pinMode(RIGHT_ENC_A, INPUT);
  pinMode(RIGHT_ENC_B, INPUT);

  // Read the initial A/B states before enabling interrupts so the first transition has a valid previous state.
  prevLeftState = readEncoderState(LEFT_ENC_A, LEFT_ENC_B);
  prevRightState = readEncoderState(RIGHT_ENC_A, RIGHT_ENC_B);

  // Enable interrupts on both channels of each encoder.
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A), updateLeftEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_B), updateLeftEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), updateRightEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B), updateRightEncoder, CHANGE);

  Serial.begin(SERIAL_BAUD);

  // Attach the left and right ESCs to D9 and D10, respectively, and set their pulse width limits.
  leftEsc.attach(LEFT_ESC_PIN, PWM_MIN_US, PWM_MAX_US);
  rightEsc.attach(RIGHT_ESC_PIN, PWM_MIN_US, PWM_MAX_US);

  // Hold both ESCs at the 1500 us neutral pulse during startup to arm them.
  applyNeutralFailsafe();
  delay(ESC_ARM_DELAY_MS);
  Serial.println("<READY>");

  // Save the starting encoder counts and timestamp for RPM measurement.
  noInterrupts();
  lastLeftTicks = leftTicks;
  lastRightTicks = rightTicks;
  interrupts();
  lastRpmSampleMs = millis();

  // Initialize the serial timeout and telemetry timestamps before entering loop().
  lastValidCmdMs = millis();
  lastTelemetryMs = millis();
}

void loop()
{
  readSerialStream();

  unsigned long now = millis();

  // Return both ESCs to neutral when the configured serial command timeout expires.
  if ((now - lastValidCmdMs) > FAILSAFE_TIMEOUT_MS)
  {
    if (!failsafeEngaged)
    {
      applyNeutralFailsafe();
      leftNormalizedCmd = 0.0;
      rightNormalizedCmd = 0.0;
      resetPidHistory(leftPid);
      resetPidHistory(rightPid);
      failsafeEngaged = true;
      digitalWrite(LED_BUILTIN, LOW);
    }
  }

  // Update encoder RPM and calculate the PID pulse width offsets at 20 Hz.
  const unsigned long elapsedMs = now - lastRpmSampleMs;

  if (elapsedMs >= RPM_SAMPLE_PERIOD_MS)
  {
    const float dtSec = elapsedMs / 1000.0;
    updateWheelRpm(dtSec);
    lastRpmSampleMs = now;

    if (!failsafeEngaged)
    {
      const int leftUs = calculateWheelPulseUs(
          leftPid, leftNormalizedCmd, leftRpm, dtSec, true, LEFT_ESC_DIR);

      const int rightUs = calculateWheelPulseUs(
          rightPid, rightNormalizedCmd, rightRpm, dtSec, false, RIGHT_ESC_DIR);

      leftEsc.writeMicroseconds(leftUs);
      rightEsc.writeMicroseconds(rightUs);
    }
  }

  // Send structured telemetry to arduino_bridge_node at 25 Hz.
  // Frame layout: <leftTicks,rightTicks,leftRpm,rightRpm,batteryV>
  //   leftTicks/rightTicks : cumulative encoder counts (long)
  //   leftRpm/rightRpm     : signed encoder shaft speed in RPM, positive = forward
  //                          (updated at 20 Hz, so a sample may be one period stale)
  //   batteryV             : placeholder 0.00 until battery sensing is implemented
  if ((now - lastTelemetryMs) >= TELEMETRY_PERIOD_MS)
  {
    lastTelemetryMs = now;
    noInterrupts();
    long lCopy = leftTicks;
    long rCopy = rightTicks;
    interrupts();

    Serial.print('<');
    Serial.print(lCopy);
    Serial.print(',');
    Serial.print(rCopy);
    Serial.print(',');
    Serial.print(leftRpm);
    Serial.print(',');
    Serial.print(rightRpm);
    Serial.println(",0.00>");
  }
}