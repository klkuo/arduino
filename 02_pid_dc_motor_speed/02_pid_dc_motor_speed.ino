/*
 * 專案 02：DC 馬達轉速 PID 閉迴路控制 (PID Closed-Loop DC Motor Speed Control)
 *
 * 控制概念：
 * - 利用外部中斷 (Interrupt) 計算光電/霍爾編碼器脈衝數，換算實際轉速 (RPM)。
 * - 採用離散型 PID 控制器：
 *     1. P 項：比例誤差修正
 *     2. I 項：消除穩態誤差，並加入積分限幅 (Anti-Windup)
 *     3. D 項：採用 Derivative on Measurement (-d(PV)/dt)，避免目標值突變造成微分衝擊 (Derivative Kick)
 * - 支援透過 Serial Monitor 即時調參：
 *     輸入 "S120" 設定目標轉速 120 RPM
 *     輸入 "P1.5" 設定 Kp = 1.5
 *     輸入 "I0.8" 設定 Ki = 0.8
 *     輸入 "D0.05" 設定 Kd = 0.05
 *
 * 接線方式 (Arduino Uno + L298N)：
 * - D2 : 編碼器 A 相 (支援外部中斷 INT0)
 * - D5 : L298N ENA (PWM 輸出)
 * - D8 : L298N IN1 (方向控制)
 * - D9 : L298N IN2 (方向控制)
 */

const int PIN_ENCODER_A = 2;
const int PIN_MOTOR_PWM = 5;
const int PIN_MOTOR_IN1 = 8;
const int PIN_MOTOR_IN2 = 9;

// 編碼器與取樣參數
const float PULSES_PER_REV = 20.0;    // 依你的編碼器每圈脈衝數 (PPR) 修改
const unsigned long SAMPLE_MS = 50;   // 控制迴路週期 50ms (20 Hz)

// PID 參數（可於執行時透過 Serial 調整）
float kp = 1.2;
float ki = 2.0;
float kd = 0.02;
float setpointRpm = 100.0;

// PID 內部狀態
float integralTerm = 0.0;
float prevRpm = 0.0;
const float OUTPUT_MIN = 0.0;
const float OUTPUT_MAX = 255.0;

volatile long encoderTicks = 0;
unsigned long lastControlTime = 0;

void encoderISR() {
  encoderTicks++;
}

void parseSerialCommand() {
  if (!Serial.available()) {
    return;
  }
  char cmd = Serial.read();
  float val = Serial.parseFloat();

  switch (cmd) {
    case 'S':
    case 's':
      setpointRpm = constrain(val, 0.0, 500.0);
      break;
    case 'P':
    case 'p':
      kp = max(0.0f, val);
      break;
    case 'I':
    case 'i':
      ki = max(0.0f, val);
      break;
    case 'D':
    case 'd':
      kd = max(0.0f, val);
      break;
    default:
      break;
  }
  // 清除殘餘換行字元
  while (Serial.available()) {
    Serial.read();
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_ENCODER_A, INPUT_PULLUP);
  pinMode(PIN_MOTOR_PWM, OUTPUT);
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);

  // 固定正轉方向
  digitalWrite(PIN_MOTOR_IN1, HIGH);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  analogWrite(PIN_MOTOR_PWM, 0);

  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_A), encoderISR, RISING);

  Serial.println("SetpointRPM,ActualRPM,PWM");
}

void loop() {
  parseSerialCommand();

  unsigned long now = millis();
  if (now - lastControlTime < SAMPLE_MS) {
    return;
  }
  float dt = (now - lastControlTime) / 1000.0;
  lastControlTime = now;

  // 安全讀取並重設中斷計數
  noInterrupts();
  long ticks = encoderTicks;
  encoderTicks = 0;
  interrupts();

  // 計算當前轉速 (RPM)
  float actualRpm = (ticks / PULSES_PER_REV) * (60.0 / dt);

  // PID 計算
  float error = setpointRpm - actualRpm;

  float pTerm = kp * error;

  integralTerm += ki * error * dt;
  // Anti-Windup：限制積分項範圍在有效輸出內
  integralTerm = constrain(integralTerm, OUTPUT_MIN, OUTPUT_MAX);

  // Derivative on Measurement：避免更改 Setpoint 時產生脈衝尖峰
  float dTerm = -kd * (actualRpm - prevRpm) / dt;
  prevRpm = actualRpm;

  float output = constrain(pTerm + integralTerm + dTerm, OUTPUT_MIN, OUTPUT_MAX);

  analogWrite(PIN_MOTOR_PWM, (int)output);

  // 輸出至 Serial Plotter
  Serial.print(setpointRpm);
  Serial.print(",");
  Serial.print(actualRpm);
  Serial.print(",");
  Serial.println(output);
}
