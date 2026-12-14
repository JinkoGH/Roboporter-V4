#include <Arduino.h>
#include <Servo.h>

// --- 引脚 ---
constexpr uint8_t ESC_PIN = 10;
constexpr uint8_t ENCODER_PIN_A = 2;
constexpr uint8_t ENCODER_PIN_B = 3;

// --- 扫描设置 ---
constexpr int MIN_PULSE_US = 1000;
constexpr int NEUTRAL_PULSE_US = 1500;
constexpr int MAX_PULSE_US = 2000;

constexpr int PULSE_STEP_US = 5;                // 每步改变多少 µs
constexpr unsigned long HOLD_TIME_MS = 5000;    // 每个脉宽保持多久
constexpr uint8_t SWEEP_REPEATS = 1;            // 测试几个循环

// --- 测速与输出设置 ---
constexpr float COUNTS_PER_REV = 2048.0f;
constexpr int8_t ENCODER_SIGN = -1;  // +1 保留方向，-1 反转方向
constexpr unsigned long SAMPLE_INTERVAL_MS = 50;

// true：同一脉宽保持期间的所有 RPM 样本取平均，只发一行。
// false：每算出一次 RPM，就发一行。
constexpr bool OUTPUT_AVERAGE_RPM = false;

// 默认 0：从改变脉宽后立即开始采样。
// 例如改为 1000：前 1 秒等转速稳定，只采后 4 秒。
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

// 只累计当前测速窗口内的计数，每次采样时读取并清零。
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
    // 丢掉等待稳定期间的计数，从这里开启第一个测速窗口。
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

  // 当前脉宽结束，先输出它的结果，再切到下一档。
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

    // 上一遍已经测过返回时的 1500 µs，下一遍从 1505 µs 开始。
    sweepStep = 0;
  }

  sweepStep++;
  beginPulse(pulseForStep(sweepStep));
}