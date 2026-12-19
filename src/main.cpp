#include <Arduino.h>

// ===== ピンアサイン =====
// ポンプ（TB67H450 1個目）
constexpr uint8_t PIN_PUMP_IN1  = 22;
constexpr uint8_t PIN_PUMP_IN2  = 23;
constexpr uint8_t PIN_PUMP_VREF = 21;  // PWM + RCフィルタで電圧を作る
// 電磁弁（TB67H450 2個目）
constexpr uint8_t PIN_VALVE_IN1  = 12;  // 起動時ストラッピングピン: 起動中はLOWであること
constexpr uint8_t PIN_VALVE_IN2  = 13;
constexpr uint8_t PIN_VALVE_VREF = 14;  // PWM + RCフィルタで電圧を作る
// スピンドル（Nidec 24H）
constexpr uint8_t PIN_BLDC_PWM = 27;  // 4番ピン PWM（負論理: Duty 0%=最高速, 100%=停止）
constexpr uint8_t PIN_BLDC_DIR = 26;  // 5番ピン CW/CCW（HIGH=CW, LOW=CCW）
constexpr uint8_t PIN_ENC_A    = 32;  // 8番ピン CH A
constexpr uint8_t PIN_ENC_B    = 33;  // 7番ピン CH B

// ===== ポンプ電流センサー（ACS37041） =====
// センサーを外すときは 0 にする
#define USE_CURRENT_SENSE 1

#if USE_CURRENT_SENSE
constexpr uint8_t PIN_ISENSE = 4;  // ACS37041 VIOUT（ADC2: Wi-Fi使用中は読めない）
// 感度は型番で異なる: 030B3 = 44 mV/A, 015B3 = 88 mV/A, 010B3 = 132 mV/A
constexpr float SENSITIVITY_MV_PER_A = 132.0f;
constexpr int   ADC_AVG_SAMPLES      = 16;   // 1回の測定でのADC平均回数
#endif

// ===== Nidec 24H BLDC設定 =====
constexpr uint32_t BLDC_PWM_FREQ = 20000;  // 20〜30kHz推奨
constexpr uint8_t  BLDC_PWM_BITS = 8;      // 0〜255
constexpr uint32_t BLDC_PWM_MAX  = (1u << BLDC_PWM_BITS) - 1;
constexpr int      BLDC_SPEED_STEP = 10;   // +/- コマンドでの速度変化（%）

// ===== Nidec 24H エンコーダ設定 =====
// A/B相 100ppr。A・B両方の立ち上がり/立ち下がりを数える4逓倍で 400カウント/回転
constexpr int32_t  ENC_PPR            = 100;
constexpr int32_t  ENC_COUNTS_PER_REV = ENC_PPR * 4;
constexpr uint32_t ENC_RPM_INTERVAL_MS = 100;  // 回転数の計算周期
constexpr int8_t   ENC_SIGN           = 1;     // CWで回転数がマイナスになる場合は -1 にする

// ===== VREF設定（TB67H450 2個共通） =====
// VREFは電流制限値を決める: Iout(max) = VREF / (10 × RS)
// ESP32のこれらのピンはDAC非対応のため、PWM出力をRCフィルタで平滑してVREFに入力する。
constexpr uint32_t VREF_PWM_FREQ   = 20000;  // 20kHz
constexpr uint8_t  VREF_PWM_BITS   = 8;      // 0〜255
constexpr uint32_t PUMP_VREF_DUTY  = 255;    // 255 = 約3.3V（電流制限を最大側に）
constexpr uint32_t VALVE_VREF_DUTY = 255;

constexpr uint32_t PLOT_INTERVAL_MS = 10;   // 測定・Teleplot送信周期
constexpr uint32_t MOVING_AVG_MS    = 100;  // 移動平均の窓幅（0.1秒）
constexpr size_t   MOVING_AVG_LEN   = MOVING_AVG_MS / PLOT_INTERVAL_MS;  // 10点

// ===== TB67H450 =====
enum class Motor { Forward, Brake, Reverse, Coast };

struct Driver {
  uint8_t in1;
  uint8_t in2;
  Motor   state;
};

Driver pump  = {PIN_PUMP_IN1,  PIN_PUMP_IN2,  Motor::Brake};
Driver valve = {PIN_VALVE_IN1, PIN_VALVE_IN2, Motor::Coast};

void setMotor(Driver &d, Motor m) {
  d.state = m;
  switch (m) {
    case Motor::Forward: digitalWrite(d.in1, HIGH); digitalWrite(d.in2, LOW);  break;
    case Motor::Reverse: digitalWrite(d.in1, LOW);  digitalWrite(d.in2, HIGH); break;
    case Motor::Brake:   digitalWrite(d.in1, HIGH); digitalWrite(d.in2, HIGH); break;
    case Motor::Coast:   digitalWrite(d.in1, LOW);  digitalWrite(d.in2, LOW);  break;
  }
}

// 状態をTeleplotで見やすい数値にする（1=正転/ON, 0=停止/OFF, -1=逆転）
int motorStateValue(Motor m) {
  switch (m) {
    case Motor::Forward: return 1;
    case Motor::Reverse: return -1;
    default:             return 0;
  }
}

void driverBegin(Driver &d, Motor initial) {
  pinMode(d.in1, OUTPUT);
  pinMode(d.in2, OUTPUT);
  setMotor(d, initial);
}

// LEDCチャンネル（Arduino-ESP32 v2系のみ使用）
// ch0/ch1 は同じタイマーを共有するので、同じ周波数・分解能にしておく
#if ESP_ARDUINO_VERSION_MAJOR < 3
constexpr uint8_t PUMP_VREF_CH  = 0;
constexpr uint8_t VALVE_VREF_CH = 1;
constexpr uint8_t BLDC_CH       = 2;  // VREFとは別タイマー
#endif

void vrefBegin(uint8_t pin, uint8_t ch, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcAttach(pin, VREF_PWM_FREQ, VREF_PWM_BITS);
  ledcWrite(pin, duty);
#else
  ledcSetup(ch, VREF_PWM_FREQ, VREF_PWM_BITS);
  ledcAttachPin(pin, ch);
  ledcWrite(ch, duty);
#endif
}

// ===== ポンプ電流測定 =====
#if USE_CURRENT_SENSE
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

float readSensorMv() {
  uint32_t sum = 0;
  for (int i = 0; i < ADC_AVG_SAMPLES; i++) {
    sum += analogReadMilliVolts(PIN_ISENSE);
  }
  return static_cast<float>(sum) / ADC_AVG_SAMPLES;
}

void calibrateZero() {
  // ポンプ停止中に0A時の出力電圧を測る
  float sum = 0;
  constexpr int N = 200;
  for (int i = 0; i < N; i++) {
    sum += readSensorMv();
    delay(1);
  }
  zeroOffsetMv = sum / N;
}
#endif

// ===== Nidec 24H BLDC制御 =====
int  bldcSpeedPct = 0;     // 0〜100%（0=停止）
bool bldcCw       = true;  // true=CW, false=CCW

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
    delay(200);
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

// ===== Nidec 24H エンコーダ =====
volatile int32_t encCount = 0;
volatile uint8_t encPrevAB = 0;
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
float encRpm = 0;

// 直前と今回のAB状態（各2bit）から増減を引く表。0は変化なし/不正遷移
const int8_t ENC_TABLE[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void IRAM_ATTR encIsr() {
  uint8_t ab = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  portENTER_CRITICAL_ISR(&encMux);
  encCount += ENC_TABLE[(encPrevAB << 2) | ab];
  encPrevAB = ab;
  portEXIT_CRITICAL_ISR(&encMux);
}

int32_t encRead() {
  portENTER_CRITICAL(&encMux);
  int32_t c = encCount;
  portEXIT_CRITICAL(&encMux);
  return c;
}

void encReset() {
  portENTER_CRITICAL(&encMux);
  encCount = 0;
  portEXIT_CRITICAL(&encMux);
}

void encBegin() {
  // GPIO32/33は内部プルアップ（約45kΩ）が使える
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  encPrevAB = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encIsr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encIsr, CHANGE);
}

// 一定周期ごとにカウントの差分から回転数を計算
void encUpdateRpm(uint32_t now) {
  static uint32_t lastMs = 0;
  static int32_t lastCount = 0;
  uint32_t dt = now - lastMs;
  if (dt < ENC_RPM_INTERVAL_MS) return;
  int32_t count = encRead();
  encRpm = ENC_SIGN * (count - lastCount) * 60000.0f / (ENC_COUNTS_PER_REV * dt);
  lastCount = count;
  lastMs = now;
}

void setup() {
  Serial.begin(115200);

  driverBegin(pump,  Motor::Brake);  // ポンプ停止
  driverBegin(valve, Motor::Coast);  // リークバルブOFF（NOなので開）
  bldcBegin();
  encBegin();

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  vrefBegin(PIN_PUMP_VREF,  0, PUMP_VREF_DUTY);
  vrefBegin(PIN_VALVE_VREF, 0, VALVE_VREF_DUTY);
#else
  vrefBegin(PIN_PUMP_VREF,  PUMP_VREF_CH,  PUMP_VREF_DUTY);
  vrefBegin(PIN_VALVE_VREF, VALVE_VREF_CH, VALVE_VREF_DUTY);
#endif

#if USE_CURRENT_SENSE
  analogSetPinAttenuation(PIN_ISENSE, ADC_11db);  // 0〜約3.1V
  delay(100);
  calibrateZero();
  Serial.printf("Zero offset: %.1f mV\n", zeroOffsetMv);
#endif
}

// ポンプとリークバルブ（NO: 通電で閉）を連動させる
// 運転: バルブを閉じてからポンプON / 停止: ポンプを止めてからバルブを開く
void pumpOn() {
  setMotor(valve, Motor::Forward);
  setMotor(pump, Motor::Forward);
  Serial.println("Pump ON / Valve closed");
}

void pumpOff() {
  setMotor(pump, Motor::Brake);
  setMotor(valve, Motor::Coast);
  Serial.println("Pump OFF / Valve open");
}

// シリアルからのキー入力で操作
//   ポンプ:     v 運転（バルブも通電） / l 停止（バルブも通電OFF）
//   電磁弁:     o ON（通電） / f OFF  ※ポンプと別に手動で操作したいとき
//   スピンドル: w CW / c CCW / x 停止 / 0〜9 速度0〜90% / m 最高速 / + - 速度±10%
//               z エンコーダのカウントを0に戻す
void handleSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    switch (c) {
      case 'v': case 'V':
        pumpOn();
        break;
      case 'l': case 'L':
        pumpOff();
        break;
      case 'o': case 'O':
        setMotor(valve, Motor::Forward);
        Serial.println("Valve ON");
        break;
      case 'f': case 'F':
        setMotor(valve, Motor::Coast);
        Serial.println("Valve OFF");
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
      case 'z': case 'Z':
        encReset();
        Serial.println("Encoder reset");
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
  encUpdateRpm(now);

  if (now - lastPlotMs >= PLOT_INTERVAL_MS) {
    lastPlotMs = now;

    // Teleplot形式: ">名前:値"
#if USE_CURRENT_SENSE
    float mv = readSensorMv();
    float currentA = (mv - zeroOffsetMv) / SENSITIVITY_MV_PER_A;
    float currentAvgA = movingAverage(currentA);
    //Serial.printf(">current_A:%.3f\n", currentA);
    Serial.printf(">current_avg_A:%.3f\n", currentAvgA);
    //Serial.printf(">sensor_mV:%.1f\n", mv);
#endif
    Serial.printf(">pump_state:%d\n", motorStateValue(pump.state));
    Serial.printf(">valve_state:%d\n", motorStateValue(valve.state));
    Serial.printf(">bldc_speed_pct:%d\n", bldcCw ? bldcSpeedPct : -bldcSpeedPct);
    Serial.printf(">enc_rpm:%.0f\n", encRpm);
    Serial.printf(">enc_count:%ld\n", static_cast<long>(ENC_SIGN * encRead()));
  }
}
