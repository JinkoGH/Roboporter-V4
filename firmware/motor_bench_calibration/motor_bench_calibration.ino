Servo esc;
const int escPin = 10;
int pulseWidthUs = 1500;
float targetRpm = 0.0;

// Encoder reading declarations

const int encoderPinA = 2;
const int encoderPinB = 3;
const float countPerCyle = 2048.0; // Encoder counts per revolution
// float is used here so that the revolution count can retain floating-point results later without being truncated

// The interrupt modifies this; use signed long so the count can be negative.
volatile long encoderCount = 0;

const unsigned long sampleIntervalMs = 50; // Sample and run PID every 50 ms
const unsigned long printIntervalMs = 100; // Print to serial every 100 ms

unsigned long lastSampleMs = 0; // Last sample and PID computation time
unsigned long lastPrintMs = 0; // Last serial print time
long lastCount = 0; // Previous cumulative count
long lastCountCopy = 0; // Most recently measured cumulative count, for serial printing
float lastRpm = 0; // Most recently measured RPM, for serial printing

// PID control section
const float kp = 0.5;
const float ki = 0.0;
const float kd = 0.0;
float basePulseUs = 1500.0;
float suggestedPulseUs = 1500.0;

float integralRpmSeconds = 0.0; // Accumulated error so far
float previousRpm = 0.0; // Previous measured RPM
bool hasPreviousRpm = false; // Whether the previous RPM is valid

// Encoder direction detection function

// When the encoder rotates in different directions, the B level read when A is HIGH changes.
// For example, here it's set so that reading B as HIGH on A's rising edge means forward, LOW means reverse.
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
    input[length] = '\0'; // Terminate string
    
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

// RPM to pulse width
float rpmToBasePulseUs(float requestedRpm) // Currently a placeholder; an actual conversion formula needs to be written after testing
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

  // Every time phase A goes from LOW to HIGH, execute countPulse() once.
  attachInterrupt(digitalPinToInterrupt(encoderPinA),
                  countPulse, RISING);
}

void loop() 
{
  //readTargetRpm(); // Currently still using the previous reading logic for testing, temporarily not activated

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

      pulseWidthUs = constrain(pulseWidthUs, 1000, 2000);
      esc.writeMicroseconds(pulseWidthUs);

      Serial.print("Pulse width (us): ");
      Serial.println(pulseWidthUs);
    }
  }

  unsigned long now = millis();
  unsigned long timeSinceLastSampleMs = now - lastSampleMs;

  // Check whether it's time to print serial data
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
    return; // Not time yet; check again on the next loop iteration
  }

  // Encoder loop section
  // Briefly disable interrupts to avoid reading a half-modified count.
  // If multiple rising edges arrive while interrupts are disabled, the next interrupt handling
  // may merge them into one, causing missed counts.
  // Also, if A has a rising edge just as interrupts are disabled but B's level hasn't been read yet,
  // and the interrupt is delayed too long, B may have already changed by the time the function reads it.
  // The direction could then be judged incorrectly, so the interrupt-disabled interval must be as short as possible.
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
    // When target is zero or there is no calibration, stay at neutral and clear PID history
    suggestedPulseUs = 1500.0;
    integralRpmSeconds = 0.0;
    hasPreviousRpm = false;
  }
  else
  {
    float errorRpm = targetRpm - rpm;
    float pUs = kp * errorRpm; // Calculate the speed contribution from kp

    float dUs = 0.0;
    if (hasPreviousRpm)
      dUs = -kd * (rpm - previousRpm) / dtSeconds; // Calculate the speed contribution from kd

    // Forward rotation only allows above neutral, reverse only allows below neutral
    // Determine pulse width range based on target direction
    float lowUs  = (targetRpm > 0.0) ? 1500.0 : 1000.0;
    float highUs = (targetRpm > 0.0) ? 2000.0 : 1500.0;

    // First try what adding this round of integral would do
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