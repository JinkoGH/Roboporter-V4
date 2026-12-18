// --- Pins ---
constexpr uint8_t ESC_PIN = 10;
constexpr uint8_t ENCODER_PIN_A = 2;
constexpr uint8_t ENCODER_PIN_B = 3;

// --- Sweep settings ---
constexpr int MIN_PULSE_US = 1000;
constexpr int NEUTRAL_PULSE_US = 1500;
constexpr int MAX_PULSE_US = 2000;

constexpr int PULSE_STEP_US = 5;                // How many µs to change per step
constexpr unsigned long HOLD_TIME_MS = 5000;    // How long to hold each pulse width
constexpr uint8_t SWEEP_REPEATS = 1;            // How many test cycles

// --- Speed measurement and output settings ---
constexpr float COUNTS_PER_REV = 2048.0f;
constexpr int8_t ENCODER_SIGN = -1;  // +1 keeps direction, -1 reverses direction
constexpr unsigned long SAMPLE_INTERVAL_MS = 50;

// true: average all RPM samples during the same pulse-width hold, output only one line.
// false: output one line each time an RPM is calculated.
constexpr bool OUTPUT_AVERAGE_RPM = false;

// Default 0: start sampling immediately after changing pulse width.
// For example, set to 1000: wait 1 second for speed to stabilize, then only sample the last 4 seconds.
constexpr unsigned long SETTLE_TIME_MS = 0;

static_assert(PULSE_STEP_US > 0, "Pulse step must be positive.");
static_assert(SAMPLE_INTERVAL_MS > 0, "Sample interval must be positive.");
static_assert(HOLD_TIME_MS >= SETTLE_TIME_MS + SAMPLE_INTERVAL_MS,
              "Each pulse must allow time for at least one RPM sample.");

constexpr int FORWARD_STEPS =
    (MAX_PULSE_US - NEUTRAL_PULSE_US + PULSE_STEP_US - 1) / PULSE_STEP_US;
constexpr int REVERSE_STEPS =
    (NEUTRAL_PULSE_US - MIN_PULSE_US + PULSE_STEP_US - 1) / PULSE_STEP_US;
constexpr int STEPS_PER_SWEEP = 2 * (FORWARD_STEPS + REVERSE_STEPS);

Servo esc;

// Only accumulate counts within the current speed measurement window; read and clear on each sample.
volatile long encoderCount = 0;

bool running = false;
bool sampling = false;
uint8_t completedSweeps = 0;
int sweepStep = 0;
int pulseWidthUs = NEUTRAL_PULSE_US;

unsigned long pulseStartedMs = 0;
unsigned long lastSampleMs = 0;
float rpmSum = 0.0f;
unsigned int rpmSampleCount = 0;

void countPulse()
{
  if (digitalRead(ENCODER_PIN_B) == HIGH)
  {
    encoderCount++;
  }
  else
  {
    encoderCount--;
  }
}

long readAndClearEncoderCount()
{
  noInterrupts();
  const long count = encoderCount;
  encoderCount = 0;
  interrupts();
  return count;
}

void printRpm(int pulseUs, float rpm)
{
  Serial.print(pulseUs);
  Serial.print('\t');
  Serial.println(rpm, 2);
}

int pulseForStep(int step)
{
  if (step <= FORWARD_STEPS)
  {
    return min(NEUTRAL_PULSE_US + step * PULSE_STEP_US, MAX_PULSE_US);
  }

  if (step <= 2 * FORWARD_STEPS)
  {
    const int stepsFromNeutral = 2 * FORWARD_STEPS - step;
    return min(NEUTRAL_PULSE_US + stepsFromNeutral * PULSE_STEP_US,
               MAX_PULSE_US);
  }

  const int reverseStep = step - 2 * FORWARD_STEPS;

  if (reverseStep <= REVERSE_STEPS)
  {
    return max(NEUTRAL_PULSE_US - reverseStep * PULSE_STEP_US, MIN_PULSE_US);
  }

  const int stepsFromNeutral = 2 * REVERSE_STEPS - reverseStep;
  return max(NEUTRAL_PULSE_US - stepsFromNeutral * PULSE_STEP_US,
             MIN_PULSE_US);
}

void beginPulse(int newPulseUs)
{
  pulseWidthUs = newPulseUs;
  esc.writeMicroseconds(pulseWidthUs);

  pulseStartedMs = millis();
  lastSampleMs = pulseStartedMs;
  readAndClearEncoderCount();

  rpmSum = 0.0f;
  rpmSampleCount = 0;
  sampling = (SETTLE_TIME_MS == 0);
}

void stopSweep()
{
  running = false;
  esc.writeMicroseconds(NEUTRAL_PULSE_US);
}

void setup()
{
  Serial.begin(115200);

  pinMode(ENCODER_PIN_A, INPUT);
  pinMode(ENCODER_PIN_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN_A), countPulse, RISING);

  esc.attach(ESC_PIN, MIN_PULSE_US, MAX_PULSE_US);
  esc.writeMicroseconds(NEUTRAL_PULSE_US);
}

void loop()
{
  if (Serial.available() > 0)
  {
    const char command = Serial.read();

    if (command == '0')
    {
      stopSweep();
      return;
    }

    if (command == 's' && !running)
    {
      completedSweeps = 0;
      sweepStep = 0;
      beginPulse(NEUTRAL_PULSE_US);
      running = true;
    }
  }

  if (!running)
  {
    return;
  }

  const unsigned long now = millis();
  const unsigned long pulseElapsedMs = now - pulseStartedMs;

  if (!sampling && pulseElapsedMs >= SETTLE_TIME_MS)
  {
    // Discard counts during the settle wait; start the first speed measurement window here.
    readAndClearEncoderCount();
    lastSampleMs = now;
    sampling = true;
  }

  const unsigned long elapsedMs = now - lastSampleMs;

  if (sampling && elapsedMs >= SAMPLE_INTERVAL_MS)
  {
    const long deltaCount = readAndClearEncoderCount();
    const float dtSeconds = elapsedMs / 1000.0f;
    const float rpm = ENCODER_SIGN * (deltaCount / COUNTS_PER_REV) * (60.0f / dtSeconds);
    lastSampleMs = now;

    if (OUTPUT_AVERAGE_RPM)
    {
      rpmSum += rpm;
      rpmSampleCount++;
    }
    else
    {
      printRpm(pulseWidthUs, rpm);
    }
  }

  if (pulseElapsedMs < HOLD_TIME_MS)
  {
    return;
  }

  // Current pulse width finished; output its result first, then switch to the next step.
  if (OUTPUT_AVERAGE_RPM && rpmSampleCount > 0)
  {
    printRpm(pulseWidthUs, rpmSum / rpmSampleCount);
  }

  if (sweepStep == STEPS_PER_SWEEP)
  {
    completedSweeps++;

    if (completedSweeps >= SWEEP_REPEATS)
    {
      stopSweep();
      return;
    }

    // The previous sweep already tested 1500 µs on the way back; next sweep starts at 1505 µs.
    sweepStep = 0;
  }

  sweepStep++;
  beginPulse(pulseForStep(sweepStep));
}