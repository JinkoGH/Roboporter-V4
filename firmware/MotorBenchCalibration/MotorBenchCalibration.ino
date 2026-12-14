#include <Arduino.h>
#include <Servo.h>
#include <stdlib.h>
#include <math.h>

Servo esc;
const int escPin = 10;
int pulseWidthUs = 1500;
float targetRpm = 0.0;

//编码器读取声明

const int encoderPinA = 2;
const int encoderPinB = 3;
const float countPerCyle = 2048.0; // 每圈编码器计数
// 这里用float是为了之后计算圈数时可以保留计算结果为浮点数而不会被截断

// 中断会修改它；用有符号的 long，计数可以是负数。
volatile long encoderCount = 0;

const unsigned long sampleIntervalMs = 50; // 每50毫秒采样和pid运算一次
const unsigned long printIntervalMs = 100; // 每100毫秒串口打印一次

unsigned long lastSampleMs = 0; // 上次采样和pid运算时刻
unsigned long lastPrintMs = 0; // 上次串口打印时刻
long lastCount = 0; // 上次的累计计数
long lastCountCopy = 0; // 最近一次测得的累计计数，供串口打印
float lastRpm = 0; // 最近一次测得的RPM，供串口打印

// pid控制部分
const float kp = 0.5;
const float ki = 0.0;
const float kd = 0.0;
float basePulseUs = 1500.0;
float suggestedPulseUs = 1500.0;

float integralRpmSeconds = 0.0; // 到目前为止累积了多少误差
float previousRpm = 0.0; // 上一次测得的 RPM
bool hasPreviousRpm = false; // 上一次的转速是否可用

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
  //readTargetRpm(); // 目前测试还是需要之前的读取逻辑，暂时不激活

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

  // 检测是否到该串口打印数据的时间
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

  // 检测是否到rpm和pid更新时间
  if (timeSinceLastSampleMs < sampleIntervalMs)
  {
    return; // 时间还没到，下一轮loop再检查
  }

  //编码器loop部分
  // 短暂关中断，避免复制计数时读到一半被改掉。
  // 关中断时如果来了多个上升沿那在下一次处理中断的时候会把这几次中断合并成一次导致漏计
  // 还有假如关中断时正好读到A出现上升沿，但还没判断B的电位，如果中断延迟太久，再等函数去读取B的时候它可能就已经变了
  // 这时方向就可能判断错，所以关中断的区间要尽可能短
  noInterrupts();
  long countCopy = encoderCount;
  interrupts();

  long deltaCount = countCopy - lastCount;
  float dtSeconds = timeSinceLastSampleMs / 1000.0;
  float rpm = (deltaCount / countPerCyle) * (60.0 / dtSeconds);

  // pid部分
  basePulseUs = rpmToBasePulseUs(targetRpm);

  if (targetRpm == 0.0 || basePulseUs < 0.0)
  {
    // 目标为零或没有标定时，保持中位，并清掉上次的 PID 历史
    suggestedPulseUs = 1500.0;
    integralRpmSeconds = 0.0;
    hasPreviousRpm = false;
  }
  else
  {
    float errorRpm = targetRpm - rpm;
    float pUs = kp * errorRpm; // 计算kp影响的转速

    float dUs = 0.0;
    if (hasPreviousRpm)
      dUs = -kd * (rpm - previousRpm) / dtSeconds; // 计算kd影响的转速

    // 正转只允许在中位以上，反转只允许在中位以下
    // 根据目标方向确定脉宽范围
    float lowUs  = (targetRpm > 0.0) ? 1500.0 : 1000.0;
    float highUs = (targetRpm > 0.0) ? 2000.0 : 1500.0;

    // 先试算加上这一轮积分会怎样
    float nextIntegral = integralRpmSeconds + errorRpm * dtSeconds;
    float trialUs = basePulseUs + pUs + ki * nextIntegral + dUs;

    // 如果积分只会把输出进一步推过限幅，就不累积这一轮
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