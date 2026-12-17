#include <Arduino.h>
#include <float.h>
#include <soc/gpio_reg.h>
#include <soc/soc.h>
#include "SpindleEncoder.h"

// ===== ピンアサイン =====
constexpr uint8_t PIN_VREF = 12;  // TB67H450 VREF（PWM + RCフィルタで電圧を作る）
constexpr uint8_t PIN_IN1  = 14;  // TB67H450 IN1
constexpr uint8_t PIN_IN2  = 27;  // TB67H450 IN2
constexpr uint8_t PIN_ISENSE = 32;  // ACS37041 VIOUT（ADC1）
constexpr uint8_t PIN_BLDC_DIR = 26;  // Nidec 24H 5番ピン CW/CCW（HIGH=CW, LOW=CCW）
constexpr uint8_t PIN_BLDC_PWM = 25;  // Nidec 24H 4番ピン PWM（負論理: Duty 0%=最高速, 100%=停止）

// 24H404H070 の8番がA、7番がB。出力軸の正方向1回転あたりのモーター回転数は要校正。
#ifndef SPINDLE_ENCODER_A
#define SPINDLE_ENCODER_A 18
#endif
#ifndef SPINDLE_ENCODER_B
#define SPINDLE_ENCODER_B 19
#endif
#ifndef SPINDLE_MOTOR_TURNS_PER_OUTPUT_TURN
#define SPINDLE_MOTOR_TURNS_PER_OUTPUT_TURN 0.0
#endif

constexpr bool encoderPinAllowed(int pin) {
  // Both inputs must be on the same 32-bit GPIO register. Exclude flash, UART and motor pins.
  return pin == 4 || pin == 13 || (pin >= 16 && pin <= 19) || (pin >= 21 && pin <= 23);
}
static_assert(encoderPinAllowed(SPINDLE_ENCODER_A) && encoderPinAllowed(SPINDLE_ENCODER_B) &&
              SPINDLE_ENCODER_A != SPINDLE_ENCODER_B, "Use two independent encoder GPIOs");
constexpr double MOTOR_TURNS = SPINDLE_MOTOR_TURNS_PER_OUTPUT_TURN;
static_assert(MOTOR_TURNS == 0 || (MOTOR_TURNS >= 1 && MOTOR_TURNS <= DBL_MAX) ||
              (MOTOR_TURNS <= -1 && MOTOR_TURNS >= -DBL_MAX), "Expected a signed reduction ratio or zero");

SpindleEncoder spindleEncoder;
portMUX_TYPE encoderLock = portMUX_INITIALIZER_UNLOCKED;

uint8_t IRAM_ATTR readEncoderAB() {
  const uint32_t inputs = REG_READ(GPIO_IN_REG);
  return (((inputs >> SPINDLE_ENCODER_A) & 1u) << 1) | ((inputs >> SPINDLE_ENCODER_B) & 1u);
}

void IRAM_ATTR onEncoderEdge() {
  portENTER_CRITICAL_ISR(&encoderLock);
  spindleEncoder.edge(readEncoderAB());
  portEXIT_CRITICAL_ISR(&encoderLock);
}

void reportEncoder(uint32_t nowMs) {
  portENTER_CRITICAL(&encoderLock);
  const EncoderSample sample = spindleEncoder.sample(nowMs);
  portEXIT_CRITICAL(&encoderLock);
  if (!sample.valid) return;
  double degrees;
  if (sample.spindleDegrees(MOTOR_TURNS, degrees)) {
    Serial.printf(">spindle_relative_deg:%.4f\n", degrees);
    // Reserve serial bandwidth for the output angle. Motor diagnostics run at 10 Hz.
    static uint32_t lastMotorMs = 0;
    if (nowMs - lastMotorMs < 100) return;
    lastMotorMs = nowMs;
  }
  Serial.printf(">motor_relative_deg:%.1f\n", sample.motorDegrees());
}

// ===== Nidec 24H BLDC設定 =====
constexpr uint32_t BLDC_PWM_FREQ = 20000;  // 20〜30kHz推奨
constexpr uint8_t  BLDC_PWM_BITS = 8;      // 0〜255
constexpr uint32_t BLDC_PWM_MAX  = (1u << BLDC_PWM_BITS) - 1;
constexpr int      BLDC_SPEED_STEP = 10;   // +/- コマンドでの速度変化（%）

// ===== VREF設定 =====
// VREFは電流制限値を決める: Iout(max) = VREF / (10 × RS)
// ESP32のGPIO12はDAC非対応のため、PWM出力をRCフィルタで平滑してVREFに入力する。
constexpr uint32_t VREF_PWM_FREQ = 20000;  // 20kHz
constexpr uint8_t  VREF_PWM_BITS = 8;      // 0〜255
constexpr uint32_t VREF_DUTY     = 255;    // 255 = 約3.3V（電流制限を最大側に）

// ===== ACS37041設定（3.3V電源） =====
// 感度は型番で異なる: 030B3 = 44 mV/A, 015B3 = 88 mV/A, 010B3 = 132 mV/A
constexpr float SENSITIVITY_MV_PER_A = 132.0f;
constexpr int   ADC_AVG_SAMPLES      = 16;   // 1回の測定でのADC平均回数
constexpr uint32_t PLOT_INTERVAL_MS  = 10;   // 測定・Teleplot送信周期
constexpr uint32_t MOVING_AVG_MS     = 100;  // 移動平均の窓幅（0.1秒）
constexpr size_t   MOVING_AVG_LEN    = MOVING_AVG_MS / PLOT_INTERVAL_MS;  // 10点

constexpr uint32_t STEP_MS = 1000;  // 各状態の時間

enum class Motor { Forward, Brake, Reverse, Coast };

// 正転 → 停止 → 逆転 → 停止
const Motor SEQUENCE[] = {Motor::Forward, Motor::Brake, Motor::Reverse, Motor::Brake};
constexpr size_t SEQ_LEN = sizeof(SEQUENCE) / sizeof(SEQUENCE[0]);

float zeroOffsetMv = 1650.0f;  // 0A時の出力（起動時に校正）

// 移動平均用リングバッファ
float  avgBuf[MOVING_AVG_LEN] = {};
size_t avgIdx = 0;
size_t avgCount = 0;
float  avgSum = 0;

float movingAverage(float x) {
  avgSum -= avgBuf[avgIdx];
  avgBuf[avgIdx] = x;
  avgSum += x;
  avgIdx = (avgIdx + 1) % MOVING_AVG_LEN;
  if (avgCount < MOVING_AVG_LEN) avgCount++;
  return avgSum / avgCount;
}

void setMotor(Motor m) {
  switch (m) {
    case Motor::Forward: digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, LOW);  break;
    case Motor::Reverse: digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, HIGH); break;
    case Motor::Brake:   digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, HIGH); break;
    case Motor::Coast:   digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, LOW);  break;
  }
}

// 状態をTeleplotで見やすい数値にする（1=正転, 0=停止, -1=逆転）
int motorStateValue(Motor m) {
  switch (m) {
    case Motor::Forward: return 1;
    case Motor::Reverse: return -1;
    default:             return 0;
  }
}

float readSensorMv() {
  uint32_t sum = 0;
  for (int i = 0; i < ADC_AVG_SAMPLES; i++) {
    sum += analogReadMilliVolts(PIN_ISENSE);
  }
  return static_cast<float>(sum) / ADC_AVG_SAMPLES;
}

void calibrateZero() {
  // モーター停止中に0A時の出力電圧を測る
  float sum = 0;
  constexpr int N = 200;
  for (int i = 0; i < N; i++) {
    sum += readSensorMv();
    delay(1);
  }
  zeroOffsetMv = sum / N;
}

// ===== Nidec 24H BLDC制御 =====
int  bldcSpeedPct = 0;     // 0〜100%（0=停止）
bool bldcCw       = true;  // true=CW, false=CCW

#if ESP_ARDUINO_VERSION_MAJOR < 3
constexpr uint8_t BLDC_CH = 2;  // VREF(ch0)とは別タイマー
#endif

void bldcWriteDuty(uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_BLDC_PWM, duty);
#else
  ledcWrite(BLDC_CH, duty);
#endif
}

// 速度%を負論理のDutyに変換して出力（100%速度 = Duty 0、0%速度 = Duty最大）
void bldcApplySpeed() {
  uint32_t duty = BLDC_PWM_MAX - (BLDC_PWM_MAX * bldcSpeedPct) / 100;
  bldcWriteDuty(duty);
}

void bldcSetSpeed(int pct) {
  bldcSpeedPct = constrain(pct, 0, 100);
  const uint32_t nowMs = millis();
  portENTER_CRITICAL(&encoderLock);
  spindleEncoder.setSpeed(bldcSpeedPct, readEncoderAB(), nowMs);
  portEXIT_CRITICAL(&encoderLock);
  bldcApplySpeed();
  Serial.printf("BLDC speed: %d%% (%s)\n", bldcSpeedPct, bldcCw ? "CW" : "CCW");
}

void bldcSetDirection(bool cw) {
  if (cw == bldcCw) {
    Serial.printf("BLDC dir: %s\n", cw ? "CW" : "CCW");
    return;
  }
  // 回転中の反転は一度止めてから切り替える
  if (bldcSpeedPct > 0) {
    bldcWriteDuty(BLDC_PWM_MAX);
    const uint32_t brakeStartMs = millis();
    delay(200);
    const uint32_t brakeDurationMs = millis() - brakeStartMs;
    portENTER_CRITICAL(&encoderLock);
    spindleEncoder.excludeBrakeTime(brakeDurationMs);
    portEXIT_CRITICAL(&encoderLock);
  }
  bldcCw = cw;
  digitalWrite(PIN_BLDC_DIR, cw ? HIGH : LOW);
  bldcApplySpeed();
  Serial.printf("BLDC dir: %s\n", cw ? "CW" : "CCW");
}

void bldcBegin() {
  pinMode(PIN_BLDC_DIR, OUTPUT);
  digitalWrite(PIN_BLDC_DIR, HIGH);  // CW
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_BLDC_PWM, BLDC_PWM_FREQ, BLDC_PWM_BITS);
#else
  ledcSetup(BLDC_CH, BLDC_PWM_FREQ, BLDC_PWM_BITS);
  ledcAttachPin(PIN_BLDC_PWM, BLDC_CH);
#endif
  bldcApplySpeed();  // 速度0 = Duty最大（停止）
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  setMotor(Motor::Brake);
  bldcBegin();
  pinMode(SPINDLE_ENCODER_A, INPUT_PULLUP);
  pinMode(SPINDLE_ENCODER_B, INPUT_PULLUP);
  attachInterrupt(SPINDLE_ENCODER_A, onEncoderEdge, CHANGE);
  attachInterrupt(SPINDLE_ENCODER_B, onEncoderEdge, CHANGE);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_VREF, VREF_PWM_FREQ, VREF_PWM_BITS);
  ledcWrite(PIN_VREF, VREF_DUTY);
#else
  constexpr uint8_t VREF_CH = 0;
  ledcSetup(VREF_CH, VREF_PWM_FREQ, VREF_PWM_BITS);
  ledcAttachPin(PIN_VREF, VREF_CH);
  ledcWrite(VREF_CH, VREF_DUTY);
#endif

  analogSetPinAttenuation(PIN_ISENSE, ADC_11db);  // 0〜約3.1V
  delay(100);
  calibrateZero();
  Serial.printf("Zero offset: %.1f mV\n", zeroOffsetMv);
}

Motor currentMotor = Motor::Brake;

// シリアルからのキー入力でモーター操作
//   TB67H450:  v 正転 / l 停止
//   Nidec 24H: w CW / c CCW / x 停止 / 0〜9 速度0〜90% / m 最高速 / + - 速度±10%
void handleSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    switch (c) {
      case 'v': case 'V':
        currentMotor = Motor::Forward;
        setMotor(currentMotor);
        Serial.println("Forward");
        break;
      case 'l': case 'L':
        currentMotor = Motor::Brake;
        setMotor(currentMotor);
        Serial.println("Stop");
        break;
      case 'w': case 'W': bldcSetDirection(true);  break;
      case 'c': case 'C': bldcSetDirection(false); break;
      case 'x': case 'X': bldcSetSpeed(0);         break;
      case 'm': case 'M': bldcSetSpeed(100);       break;
      case '+': bldcSetSpeed(bldcSpeedPct + BLDC_SPEED_STEP); break;
      case '-': bldcSetSpeed(bldcSpeedPct - BLDC_SPEED_STEP); break;
      case '0': case '1': case '2': case '3': case '4':
      case '5': case '6': case '7': case '8': case '9':
        bldcSetSpeed((c - '0') * 10);
        break;
      default:
        break;  // 改行などは無視
    }
  }
}

void loop() {
  static uint32_t lastPlotMs = 0;

  uint32_t now = millis();

  handleSerial();

  if (now - lastPlotMs >= PLOT_INTERVAL_MS) {
    lastPlotMs = now;
    float mv = readSensorMv();
    float currentA = (mv - zeroOffsetMv) / SENSITIVITY_MV_PER_A;
    float currentAvgA = movingAverage(currentA);

    // Teleplot形式: ">名前:値"
    //Serial.printf(">current_A:%.3f\n", currentA);
    Serial.printf(">current_avg_A:%.3f\n", currentAvgA);
    //Serial.printf(">sensor_mV:%.1f\n", mv);
    Serial.printf(">state:%d\n", motorStateValue(currentMotor));
    Serial.printf(">bldc_speed_pct:%d\n", bldcCw ? bldcSpeedPct : -bldcSpeedPct);
    reportEncoder(millis());
  }
}
