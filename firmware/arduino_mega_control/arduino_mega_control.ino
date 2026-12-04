#include <Servo.h>
#include <stdlib.h>
#include <math.h>

Servo esc;
const int escPin = 9;
int pulseWidthUs = 1500;
float targetRpm = 0.0;

//编码器读取声明

const int encoderPinA = 2;
const int encoderPinB = 4;

// 中断会修改它；用有符号的 long，计数可以是负数。
volatile long encoderCount = 0;

const unsigned long sampleIntervalMs = 500;  // 每半秒算一次
unsigned long lastSampleMs = 0;              // 上次采样时刻
long lastCount = 0;                          // 上次的累计计数

// pid控制部分
const float kp = 0.5;
const int basePulseUs = 1700;

//编码器判定正反转函数

// 编码器向不同方向旋转时A高电平时读取到的B电位会有变化
// 比如这里设置为A上升沿时读到B是高电平就是正转，低电平就是反转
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

// 读取输入的rpm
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
    input[length] = '\0'; // 结束字符串
    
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

// rpm转脉宽
float rpmToBasePulseUs(float requestedRpm) //目前还是占位，后续需要测试后写实际的转换公式
{
  if (requestedRpm == 0.0)
    return 1500.0;
  
  
  return -1.0;
}

void setup() {
  Serial.begin(9600);
  esc.attach(escPin);
  esc.writeMicroseconds(pulseWidthUs);
  
  //编码器setup

  pinMode(encoderPinA, INPUT);
  pinMode(encoderPinB, INPUT);

  // 每次 A 相从 LOW 变成 HIGH，就执行一次 countPulse()。
  attachInterrupt(digitalPinToInterrupt(encoderPinA),
                  countPulse, RISING);
}

void loop() 
{
  //readTargetRpm; // 目前测试还是需要之前的读取逻辑，暂时不激活
  //pulseWidthUs = rpmToBasePulseUs(targetRpm);

  if (Serial.available() > 0)
  {
    char command = Serial.read();

    targetRpm = command;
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

  //编码器loop部分

  unsigned long now = millis();
  unsigned long timeSinceLastSampleMs = now - lastSampleMs;

  if (timeSinceLastSampleMs < sampleIntervalMs)
  {
    return; // 时间还没到，下一轮loop再检查
  }

  // 短暂关中断，避免复制计数时读到一半被改掉。
  // 关中断时如果来了多个上升沿那在下一次处理中断的时候会把这几次中断合并成一次导致漏计
  // 还有假如关中断时正好读到A出现上升沿，但还没判断B的电位，如果中断延迟太久，再等函数去读取B的时候它可能就已经变了
  // 这时方向就可能判断错，所以关中断的区间要尽可能短
  noInterrupts();
  long countCopy = encoderCount;
  interrupts();

  long deltaCount = countCopy - lastCount;
  float rpm = (deltaCount / 500.0) * (60.0 / timeSinceLastSampleMs * 1000.0);

  // kp部分
  if (pulseWidthUs < 0.0)
    Serial.print("No calibration for this target RPM yet.");
  else
  {
    float errorRpm = targetRpm - rpm;
    float suggestPulseUs = targetRpm + kp * errorRpm;

    Serial.print("P suggest (us): ");
    Serial.print(suggestPulseUs, 1);
    Serial.print(" ");
  }

  lastCount = countCopy;
  lastSampleMs = now;

  Serial.print("Count: ");
  Serial.print(countCopy);
  Serial.print("  RPM: ");
  Serial.println(rpm, 1);

  
}