#include <Arduino.h>
#include <Servo.h>
#include <stdlib.h>
#include <math.h>

Servo esc;
const int escPin = 9;
int pulseWidthUs = 1500;
float targetRpm = 0.0;

// Encoder reading declarations

const int encoderPinA = 2;
const int encoderPinB = 4;
const float countPerCyle = 500.0; // Encoder counts per revolution
// Using float here so the revolution calculation result stays a floating-point number and isn't truncated later

// Modified by the interrupt; use signed long so counts can be negative.
volatile long encoderCount = 0;

const unsigned long sampleIntervalMs = 50; // Sample and run PID once every 50 ms
const unsigned long printIntervalMs = 200; // Print to serial once every 200 ms

unsigned long lastSampleMs = 0; // Time of the last sample and PID computation
unsigned long lastPrintMs = 0; // Time of the last serial print
long lastCount = 0; // Previous accumulated count
long lastCountCopy = 0; // Most recent accumulated count, for serial printing
float lastRpm = 0; // Most recent measured RPM, for serial printing

// PID control section
const float kp = 0.5;
const float ki = 0.0;
const float kd = 0.0;
float basePulseUs = 1500.0;
float suggestedPulseUs = 1500.0;

float integralRpmSeconds = 0.0; // How much error has accumulated so far
float previousRpm = 0.0; // Last measured RPM
bool hasPreviousRpm = false; // Whether the previous RPM value is valid

// Encoder direction detection function

// When the encoder rotates in different directions, the level read on B while A is high changes
// For example, this is set so that on A's rising edge, B high means forward rotation and B low means reverse
void countPulse()
  {
  if (digitalRead(encoderPinB) == HIGH)
  {
    encoderCount++;
  } else
  {
    encoderCount--;
  }
}

// Read the input RPM
void readTargetRpm()
{
  static char input[16];
  static byte length = 0;
  static bool tooLong = false;

  if (Serial.available() == 0)
    return;
  
  char c = Serial.read();

  if (c == '\r')
    return;
  
  if (c == '\n')
  {
    input[length] = '\0'; // Terminate the string
    
    char *end;
    float value = strtod(input, &end);

    if (!tooLong && end != input && *end == '\0' && isfinite(value))
      targetRpm = value;
    
    length = 0;
    tooLong = false;
  }
  else if (length < sizeof(input) - 1)
  {
    input[length] = c;
    length++;
  }
  else
    tooLong = true;
}

// Convert RPM to pulse width (still a placeholder; the actual conversion formula needs to be written after testing)
float rpmToBasePulseUs(float requestedRpm)
{
  if (requestedRpm == 0.0)
    return 1500.0;
  
  
  return -1.0;
}

void setup() {
  Serial.begin(9600);
  esc.attach(escPin);
  esc.writeMicroseconds(pulseWidthUs);
  
  // Encoder setup

  pinMode(encoderPinA, INPUT);
  pinMode(encoderPinB, INPUT);

  // Every time phase A goes from LOW to HIGH, countPulse() is executed once.
  attachInterrupt(digitalPinToInterrupt(encoderPinA),
                  countPulse, RISING);
}

void loop() 
{
  //readTargetRpm(); // Current testing still requires the previous reading logic, so temporarily not activated

  if (Serial.available() > 0)
  {
    char command = Serial.read();

    if (command == '+' || command == '-' || command == '0')
    {
      if (command == '+')
      {
        pulseWidthUs += 10;
      } else if (command == '-')
      {
        pulseWidthUs -= 10;
      } else if (command == '0')
      {
        pulseWidthUs = 1500;
      }

      pulseWidthUs = constrain(pulseWidthUs, 500, 2000);
      esc.writeMicroseconds(pulseWidthUs);

      Serial.print("Pulse width (us): ");
      Serial.println(pulseWidthUs);
    }
  }

  unsigned long now = millis();
  unsigned long timeSinceLastSampleMs = now - lastSampleMs;

  // Check whether it's time to print data to serial
  if (now - lastPrintMs >= printIntervalMs)
  {
    Serial.print("Target: ");
    Serial.print(targetRpm, 1);
    Serial.print("  Pulse width (us): ");
    Serial.print(pulseWidthUs);
    Serial.print("  ");

    Serial.print("Count: ");
    Serial.print(lastCountCopy);
    Serial.print("  RPM: ");
    Serial.println(lastRpm, 1);

    lastPrintMs = now;
  }

  // Check whether it's time to update RPM and PID
  if (timeSinceLastSampleMs < sampleIntervalMs)
  {
    return; // Time hasn't arrived yet; check again on the next loop iteration
  }

  // Encoder loop section
  // Briefly disable interrupts to avoid the count being modified mid-copy.
  // If multiple rising edges arrive while interrupts are disabled, they get merged into a single interrupt
  // when it's next handled, causing missed counts.
  // Also, if an A rising edge occurs while interrupts are disabled but B's level hasn't been read yet,
  // and the interrupt is delayed too long, B may have already changed by the time the function reads it.
  // In that case the direction could be judged incorrectly, so the interrupt-disabled window should be as short as possible.
  noInterrupts();
  long countCopy = encoderCount;
  interrupts();

  long deltaCount = countCopy - lastCount;
  float dtSeconds = timeSinceLastSampleMs / 1000.0;
  float rpm = (deltaCount / countPerCyle) * (60.0 / dtSeconds);

  // PID section
  basePulseUs = rpmToBasePulseUs(targetRpm);

  if (targetRpm == 0.0 || basePulseUs < 0.0)
  {
    // When the target is zero or not calibrated, hold neutral and clear the previous PID history
    suggestedPulseUs = 1500.0;
    integralRpmSeconds = 0.0;
    hasPreviousRpm = false;
  }
  else
  {
    float errorRpm = targetRpm - rpm;
    float pUs = kp * errorRpm; // Compute the pulse contribution from kp

    float dUs = 0.0;
    if (hasPreviousRpm)
      dUs = -kd * (rpm - previousRpm) / dtSeconds; // Compute the pulse contribution from kd

    // Forward rotation is only allowed above neutral; reverse only below neutral
    // Determine the pulse width range based on the target direction
    float lowUs  = (targetRpm > 0.0) ? 1500.0 : 1000.0;
    float highUs = (targetRpm > 0.0) ? 2000.0 : 1500.0;

    // First, trial-compute what adding this round's integral would do
    float nextIntegral = integralRpmSeconds + errorRpm * dtSeconds;
    float trialUs = basePulseUs + pUs + ki * nextIntegral + dUs;

    // If the integral would only push the output further past the limit, don't accumulate this round
    bool pushingPastLimit = (trialUs > highUs && errorRpm > 0.0) ||
                            (trialUs < lowUs  && errorRpm < 0.0);
    if (ki > 0.0 && !pushingPastLimit)
      integralRpmSeconds = nextIntegral;

    float iUs = ki * integralRpmSeconds;
    suggestedPulseUs = constrain(basePulseUs + pUs + iUs + dUs,
                                lowUs, highUs);

    previousRpm = rpm;
    hasPreviousRpm = true;
  }

  //esc.writeMicroseconds((int)roundf(suggestedPulseUs));

  lastCount = countCopy;
  lastCountCopy = lastCount;
  lastRpm = rpm;
  lastSampleMs = now;
}