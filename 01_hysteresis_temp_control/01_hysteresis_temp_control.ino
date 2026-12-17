/*
 * 專案 01：遲滯開關溫控系統 (On-Off / Bang-Bang Control with Hysteresis)
 *
 * 控制概念：
 * - 透過類比溫度感測器（如 TMP36 或 NTC 分壓）量測目前溫度 (PV)。
 * - 單純使用 if (temp < setpoint) 會造成輸出在臨界點高頻切換（Chattering），
 *   容易損壞繼電器或加熱器。
 * - 加入遲滯區間 (HYSTERESIS)：
 *     低於 (SETPOINT - HYSTERESIS / 2) -> 開啟加熱
 *     高於 (SETPOINT + HYSTERESIS / 2) -> 關閉加熱
 * - 使用移動平均濾波降低 ADC 雜訊。
 *
 * 接線方式 (Arduino Uno)：
 * - A0  : 溫度感測器輸出 (預設公式以 TMP36 為例)
 * - D7  : 繼電器模組 / MOSFET 閘極 (控制加熱器)
 * - D13 : 內建 LED (同步顯示加熱狀態)
 */

const int PIN_TEMP_SENSOR = A0;
const int PIN_HEATER_RELAY = 7;
const int PIN_STATUS_LED = LED_BUILTIN;

// 控制參數
const float SETPOINT_C = 35.0;      // 目標溫度 (°C)
const float HYSTERESIS_C = 2.0;     // 總遲滯寬度 (°C)，上下各 1.0°C
const unsigned long SAMPLE_MS = 200; // 取樣週期 (ms)

// 移動平均濾波緩衝區
const int FILTER_SIZE = 10;
float tempBuffer[FILTER_SIZE];
int bufferIndex = 0;
bool bufferFilled = false;

bool heaterOn = false;
unsigned long lastSampleTime = 0;

// 讀取 TMP36 溫度 (°C)：Vout = 0.5V + 0.01V/°C
float readTemperatureC() {
  int raw = analogRead(PIN_TEMP_SENSOR);
  float voltage = raw * (5.0 / 1023.0);
  return (voltage - 0.5) * 100.0;
}

float getFilteredTemperature(float newSample) {
  tempBuffer[bufferIndex] = newSample;
  bufferIndex = (bufferIndex + 1) % FILTER_SIZE;
  if (bufferIndex == 0) {
    bufferFilled = true;
  }

  int count = bufferFilled ? FILTER_SIZE : bufferIndex;
  float sum = 0.0;
  for (int i = 0; i < count; i++) {
    sum += tempBuffer[i];
  }
  return sum / count;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_HEATER_RELAY, OUTPUT);
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_HEATER_RELAY, LOW);
  digitalWrite(PIN_STATUS_LED, LOW);

  // Serial Plotter 標題
  Serial.println("Setpoint,TempC,HeaterState");
}

void loop() {
  unsigned long now = millis();
  if (now - lastSampleTime < SAMPLE_MS) {
    return;
  }
  lastSampleTime = now;

  float rawTemp = readTemperatureC();
  float currentTemp = getFilteredTemperature(rawTemp);

  float lowerThreshold = SETPOINT_C - (HYSTERESIS_C / 2.0);
  float upperThreshold = SETPOINT_C + (HYSTERESIS_C / 2.0);

  // 遲滯開關控制邏輯
  if (!heaterOn && currentTemp <= lowerThreshold) {
    heaterOn = true;
  } else if (heaterOn && currentTemp >= upperThreshold) {
    heaterOn = false;
  }

  digitalWrite(PIN_HEATER_RELAY, heaterOn ? HIGH : LOW);
  digitalWrite(PIN_STATUS_LED, heaterOn ? HIGH : LOW);

  // 輸出給 Serial Plotter（將 HeaterState 放大為 0 或 50 方便同圖觀察）
  Serial.print(SETPOINT_C);
  Serial.print(",");
  Serial.print(currentTemp);
  Serial.print(",");
  Serial.println(heaterOn ? 50 : 0);
}
