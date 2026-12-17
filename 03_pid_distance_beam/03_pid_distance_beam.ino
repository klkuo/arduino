/*
 * 專案 03：球桿系統 / 位置 PID 控制 (Ball-and-Beam Position PID Control)
 *
 * 控制概念：
 * - 球桿系統 (Ball-and-Beam) 是控制工程中經典的「雙重積分 (Double Integrator)」不穩定系統：
 *     傾角 -> 球體加速度 -> 球體速度 -> 球體位置
 * - 單純使用 P 控制會導致持續震盪，必須依靠 D 項提供阻尼 (Damping) 才能穩定。
 * - 超音波感測器 (HC-SR04) 容易出現跳動雜訊，因此加入指數移動平均濾波 (EMA Low-Pass Filter)。
 *
 * 接線方式 (Arduino Uno)：
 * - D9  : 伺服馬達訊號線 (SG90 / MG996R)
 * - D10 : HC-SR04 TRIG
 * - D11 : HC-SR04 ECHO
 */

#include <Servo.h>

const int PIN_SERVO = 9;
const int PIN_TRIG = 10;
const int PIN_ECHO = 11;

// 系統幾何與控制參數
const float SETPOINT_CM = 15.0;        // 球體目標位置 (距離感測器 15 cm)
const float MIN_DIST_CM = 3.0;         // 有效量測下限
const float MAX_DIST_CM = 35.0;        // 有效量測上限
const int SERVO_LEVEL_ANGLE = 90;      // 橫桿水平時的伺服角度
const int MAX_TILT_ANGLE = 25;         // 最大允許傾斜角度 (±25°)
const unsigned long SAMPLE_MS = 40;    // 控制週期 40ms (25 Hz)

// PID 參數（球桿系統特別依賴 Kd 提供阻尼）
float kp = 2.2;
float ki = 0.15;
float kd = 0.9;

// 低通濾波係數 (0 < alpha <= 1，越小越平滑但延遲越高)
const float FILTER_ALPHA = 0.35;

Servo beamServo;

float filteredDist = SETPOINT_CM;
float integralTerm = 0.0;
float prevDist = SETPOINT_CM;
unsigned long lastControlTime = 0;

float measureDistanceCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  // 逾時 15ms 約對應 2.5m，避免阻塞控制迴路太久
  unsigned long duration = pulseIn(PIN_ECHO, HIGH, 15000UL);
  if (duration == 0) {
    return filteredDist; // 若無回波則沿用上次有效值
  }

  float dist = (duration * 0.0343) / 2.0;
  return constrain(dist, MIN_DIST_CM, MAX_DIST_CM);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);

  beamServo.attach(PIN_SERVO);
  beamServo.write(SERVO_LEVEL_ANGLE);
  delay(500);

  Serial.println("SetpointCM,FilteredDistCM,ServoAngle");
}

void loop() {
  unsigned long now = millis();
  if (now - lastControlTime < SAMPLE_MS) {
    return;
  }
  float dt = (now - lastControlTime) / 1000.0;
  lastControlTime = now;

  // 1. 量測與 EMA 低通濾波
  float rawDist = measureDistanceCm();
  filteredDist = FILTER_ALPHA * rawDist + (1.0 - FILTER_ALPHA) * filteredDist;

  // 2. PID 控制計算
  float error = SETPOINT_CM - filteredDist;

  float pTerm = kp * error;

  integralTerm += ki * error * dt;
  integralTerm = constrain(integralTerm, -10.0, 10.0);

  // 對量測位置微分（相當於球體速度負回授，提供系統阻尼）
  float velocity = (filteredDist - prevDist) / dt;
  float dTerm = -kd * velocity;
  prevDist = filteredDist;

  // 3. 轉換為伺服角度（若機構方向相反，將 + 改為 -）
  float tiltOffset = constrain(pTerm + integralTerm + dTerm, -MAX_TILT_ANGLE, MAX_TILT_ANGLE);
  int servoAngle = constrain(SERVO_LEVEL_ANGLE + (int)tiltOffset,
                             SERVO_LEVEL_ANGLE - MAX_TILT_ANGLE,
                             SERVO_LEVEL_ANGLE + MAX_TILT_ANGLE);

  beamServo.write(servoAngle);

  // 4. 輸出給 Serial Plotter
  Serial.print(SETPOINT_CM);
  Serial.print(",");
  Serial.print(filteredDist);
  Serial.print(",");
  Serial.println(servoAngle);
}
