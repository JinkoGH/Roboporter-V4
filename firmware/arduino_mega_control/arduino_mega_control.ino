#include <Arduino.h>
#include <Servo.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

// ------ ESC引脚和电机极性定义 ------
constexpr uint8_t LEFT_ESC_PIN = 9;     // 左侧esc连接的arduino引脚
constexpr uint8_t RIGHT_ESC_PIN = 10;   // 右侧esc连接的arduino引脚
constexpr int LEFT_ESC_DIR = 1;         // +1 = 正接
constexpr int RIGHT_ESC_DIR = -1;       // -1 = 反向极性用于镜像底盘安装

// ------ Mtronics Viper Marine 15A 电调 PWM 范围（微秒） ------
constexpr int PWM_MIN_US = 1000;      // 全速倒退脉冲
constexpr int PWM_NEUTRAL_US = 1500;  // 中位 / 停止 / 报警脉冲
constexpr int PWM_MAX_US = 2000;      // 全速前进脉冲

// ------ 安全与定时常数 ------
constexpr unsigned long SERIAL_BAUD = 115200;       // 串行监视器波特率
constexpr unsigned long FAILSAFE_TIMEOUT_MS = 250;  // <250毫秒看门狗定时器要求
constexpr unsigned long TELEMETRY_PERIOD_MS = 40;   // 25Hz遥测输出
constexpr unsigned long ESC_ARM_DELAY_MS = 2500;    // 2.5s中位脉冲至臂电调

Servo leftEsc;
Servo rightEsc;

// ------ 用于存储 "<L_speed,R_speed\n>" 格式数据的串行帧缓冲区 ------
constexpr size_t RX_BUF_SIZE = 48;  // 输入缓冲区数组大小
char rxBuffer[RX_BUF_SIZE];         // 输入缓冲区
size_t rxIndex = 0;                 // 输入缓冲区数组索引
bool inFrame = false;               // 用来告诉程序现在是不是正在接收一条用 < 和 > 包起来的指令，false：目前不在一条指令里面，普通字符先忽略，true：刚收到 < ，接下来的字符要存进rxBuffer

unsigned long lastValidCmdMs = 0;   // 记录上一次被解析器接受的指令是什么时候收到的
unsigned long lastTelemetryMs = 0;  // 记录上一次回传数据的时刻
bool failsafeEngaged = true;        // 是否是保护状态，启动时先把状态设为「处于保护」。等收到指令再切出去。

float leftNormalizedCmd = 0.0;
float rightNormalizedCmd = 0.0;

// Placeholder encoder counters for Task 4.1 (replaced by ISRs in Task 4.2)（问一下ivan这边为什么是4.1）
// volatile long leftTicks = 0;
// volatile long rightTicks = 0;

// constexpr uint8_t LEFT_ENC_A = 2;
// constexpr uint8_t LEFT_ENC_B = 3;
// constexpr uint8_t RIGHT_ENC_A = 18;
// constexpr uint8_t RIGHT_ENC_B = 19;

// // 4x Quadrature state lookup table: index = (prevState << 2) | currState
// const int8_t QEM_TABLE[16] = {
//    0, -1,  1,  0,
//    1,  0,  0, -1,
//   -1,  0,  0,  1,
//    0,  1, -1,  0
// };

// volatile uint8_t prevLeftState = 0;
// volatile uint8_t prevRightState = 0;

// void updateLeftEncoder() {
//   uint8_t curr = (digitalRead(LEFT_ENC_A) << 1) | digitalRead(LEFT_ENC_B);
//   leftTicks += QEM_TABLE[(prevLeftState << 2) | curr];
//   prevLeftState = curr;
// }

// void updateRightEncoder() {
//   uint8_t curr = (digitalRead(RIGHT_ENC_A) << 1) | digitalRead(RIGHT_ENC_B);
//   // Negate (-=) if right motor is physically mirrored on the chassis
//   rightTicks += QEM_TABLE[(prevRightState << 2) | curr];
//   prevRightState = curr;
// }

// ------ 编码器配置 ------
// AMT102-V拨到256PPR，A/B两项四倍解码
constexpr int ENCODER_PPR = 256;                          // 编码器选择的PPR模式（编码器轴转一圈A/B项输出多少个脉冲）
constexpr int ENCODER_COUNTS_PER_REV = ENCODER_PPR * 4;   // 四倍解码后，编码器轴每转一圈产生的计数次数

constexpr float MAX_ENCODER_RPM = 0.0;                    // 全速时编码器轴的最大转速

constexpr uint8_t LEFT_ENC_A = 2;                         // 左侧编码器A项连接的arduino引脚
constexpr uint8_t LEFT_ENC_B = 3;                         // 左侧编码器B项连接的arduino引脚
constexpr uint8_t RIGHT_ENC_A = 18;                       // 右侧编码器A项连接的arduino引脚
constexpr uint8_t RIGHT_ENC_B = 19;                       // 右侧编码器B项连接的arduino引脚

// 让两侧车轮朝车身前进方向转时，计数都增加
// 这两个方向系数和ESC的LEFT_ESC_DIR和RIGHT_ESC_DIR分开设置
constexpr int LEFT_ENC_DIR = 1;                           // 左侧编码器计数方向：+1保留查表结果，-1反转符号
constexpr int RIGHT_ENC_DIR = 1;                          // 右侧编码器计数方向：+1保留查表结果，-1反转符号

// 编码器运行状态：累计计数和上次A/B状态
volatile long leftTicks = 0;                              // 左侧编码器的累计计数
volatile long rightTicks = 0;                             // 右侧编码器的累计计数
volatile uint8_t prevLeftState = 0;                       //左侧编码器上次的A/B项电平组合
volatile uint8_t prevRightState = 0;                      //右侧编码器上次的A/B项电平组合

// 四倍正交解码查找表
// 用「上次A/B状态」和「本次A/B状态」查出计数器应该+1，-1还是0不变
constexpr int8_t QEM_TABLE[16] = {
   0,  1, -1,  0,     // 上次状态为00，本次状态依次为00、01、10、11时计数器的变化
  -1,  0,  0,  1,     // 上次状态为01
   1,  0,  0, -1,     // 上次状态为10
   0, -1,  1,  0      // 上次状态为11
};

// ------ RPM计算 ------
constexpr unsigned long RPM_SAMPLE_PERIOD_MS = 50;    // 20Hz RPM更新

unsigned long lastRpmSampleMs = 0;                    // 记录上一次测速的时刻
long lastLeftTicks = 0;                               // 记录上一次测速时的累计计数
long lastRightTicks = 0;                              // 记录上一次测速时的累计计数

float leftRpm = 0.0;                                  // 存最新算出来的RPM
float rightRpm = 0.0;                                 // 存最新算出来的RPM

// ------ pid数据与配置 ------
// 放轮子的pid历史数据的结构
struct WheelPidState
{
  float integralRpmSec;     // 保存I项积累的误差
  float previousRpm;        // 保存上一次参与PID计算的实测转速
  bool hasPreviousRpm;      // 表示上一次转速是否可用
};

WheelPidState leftPid = {};
WheelPidState rightPid = {};

//pid参数
constexpr float WHEEL_KP = 0.5;     // Kp
constexpr float WHEEL_KI = 0.0;     // Ki
constexpr float WHEEL_KD = 0.0;     // Kd

// 清空pid历史数据并让它改为不可用状态
void resetPidHistory(WheelPidState &pid)
{
  pid.integralRpmSec = 0.0;
  pid.previousRpm = 0.0;
  pid.hasPreviousRpm = false;
}

// 编码器读取
uint8_t readEncoderState(uint8_t pinA, uint8_t pinB)
{
  return (digitalRead(pinA) << 1) | digitalRead(pinB);
}

// 左编码器中断处理
void updateLeftEncoder()
{
  const uint8_t current = readEncoderState(LEFT_ENC_A, LEFT_ENC_B);
  const uint8_t index = (prevLeftState << 2) | current;
  leftTicks += LEFT_ENC_DIR * QEM_TABLE[index];
  prevLeftState = current;
}

// 右编码器中断处理
void updateRightEncoder()
{
  const uint8_t current = readEncoderState(RIGHT_ENC_A, RIGHT_ENC_B);
  const uint8_t index = (prevRightState << 2) | current;
  rightTicks += RIGHT_ENC_DIR * QEM_TABLE[index];
  prevRightState = current;
}

// 计算并更新编码器轴的转速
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

// 限制输入速度指令范围
float clampFloat(float val, float low, float high)
{
  if (val < low) return low;
  if (val > high) return high;
  return val;
}

// 通过pid计算需要的脉宽偏移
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

// 归一化指令 -> 编码器轴的目标RPM
float normalizedCmdToTargetRpm(float normalizedCmd)
{
  return normalizedCmd * MAX_ENCODER_RPM;
}

// 目标 RPM -> 相对中位的基础脉宽偏移
bool targetRpmToBaseEffortUs(float targetRpm, bool isLeftWheel,float &baseEffortUs)
{
  (void)targetRpm;
  (void)isLeftWheel;
  baseEffortUs = 0.0;
  return false;
}

// 计算一侧ESC应该收到的闭环脉宽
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

// 把速度指令换成 ESC 脉宽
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

// 应用中位/故障保险
void applyNeutralFailsafe()
{
  leftEsc.writeMicroseconds(PWM_NEUTRAL_US);
  rightEsc.writeMicroseconds(PWM_NEUTRAL_US);
}

// 从一条完整消息里读出左右轮指令并检查它们是否合法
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

// 把一条完整消息变成左右轮输出并校验是否合法，合法状态下点亮arduino上的led
void parsePacket(const char *packet)
{
  // 预期的格式： "L_speed,R_speed" (e.g., "0.500,-0.250")
  // char *commaPtr = strchr(packet, ',');                 // 找到分隔符的位置
  // if (commaPtr == nullptr)
  // {
  //   return;
  // }

  // float leftCmd = static_cast<float>(strtod(packet, nullptr));
  // float rightCmd = static_cast<float>(strtod(commaPtr + 1, nullptr));

  float leftCmd = 0.0;
  float rightCmd = 0.0;

  if (!parseWheelCommands(packet, leftCmd, rightCmd))   // 把一条完整消息变成左右轮输出并校验是否合法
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
  digitalWrite(LED_BUILTIN, HIGH);                      // 点亮Arduino板载LED,表示程序接受了指令并且不在保护模式
}

// 把串口监视器里散着到达的字符拼成消息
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
        // 缓冲区溢出保护：丢弃格式错误的帧
        inFrame = false;
        rxIndex = 0;
      }
    }
  }
}

void setup()
{
  // 初始化板载led
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  // 初始化编码器输入
  pinMode(LEFT_ENC_A, INPUT);
  pinMode(LEFT_ENC_B, INPUT);
  pinMode(RIGHT_ENC_A, INPUT);
  pinMode(RIGHT_ENC_B, INPUT);

  // 先记录实际的初始状态，再开启中断，这样第一次变化也有正确的旧状态可比较
  prevLeftState = readEncoderState(LEFT_ENC_A, LEFT_ENC_B);
  prevRightState = readEncoderState(RIGHT_ENC_A, RIGHT_ENC_B);

  // 初始化编码器中断
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A), updateLeftEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_B), updateLeftEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), updateRightEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B), updateRightEncoder, CHANGE);

  Serial.begin(SERIAL_BAUD);

  //把 leftEsc、rightEsc 分别绑定到 D9、D10，并设置允许的脉宽范围
  leftEsc.attach(LEFT_ESC_PIN, PWM_MIN_US, PWM_MAX_US);
  rightEsc.attach(RIGHT_ESC_PIN, PWM_MIN_US, PWM_MAX_US);

  // 在启动时通过保持中位状态施加1500微秒脉冲来控制Arm Mtronics电调
  applyNeutralFailsafe();
  delay(ESC_ARM_DELAY_MS);

  // 记一份测速起始的计数和时间
  noInterrupts();
  lastLeftTicks = leftTicks;
  lastRightTicks = rightTicks;
  interrupts();
  lastRpmSampleMs = millis();

  // 记录loop什么时候开始，让数据的接收和发送校验有可靠对比
  lastValidCmdMs = millis();
  lastTelemetryMs = millis();
}

void loop()
{
  readSerialStream();

  unsigned long now = millis();

  // 微控制器级<250毫秒串行超时故障安全机制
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

  // 以20Hz的频率计算rpm和通过pid计算需要的脉宽偏移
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

  // 以25Hz的频率将结构化遥测数据流回传至arduino_bridge_node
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
    Serial.println(",0.00>");
  }
}