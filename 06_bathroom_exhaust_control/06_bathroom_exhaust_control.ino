/*
 * 專案 06：浴室自動抽風除濕控制器 (Bathroom Automatic Exhaust Fan Controller)
 *
 * 工程控制特色：
 * 1. 濕度遲滯控制 (Humidity Hysteresis Control)：
 *    - 相對濕度 >= HUMIDITY_ON_PCT  (預設 75%) -> 啟動抽風機
 *    - 相對濕度 <= HUMIDITY_OFF_PCT (預設 60%) -> 進入延遲關閉模式
 *    - 防止濕度在臨界值上下微幅波動時頻繁開關繼電器。
 * 2. 延遲關閉機制 (Run-On Delay Timer)：
 *    - 濕度降至 60% 以下後，額外繼續抽風 5 分鐘，將牆角與天花板殘留水氣徹底排出。
 * 3. 手動強排模式 (Manual Boost)：
 *    - 隨時短按實體按鈕 (D3)，強制抽風 15 分鐘（適合如廁除臭），再按一次可提前關閉。
 * 4. 最長連續運轉保護 (Max Continuous Run Protection)：
 *    - 台灣梅雨季／颱風天環境濕度可能長期高於 75%。若自動連續抽風超過 60 分鐘，
 *      自動休息 15 分鐘避免馬達過熱或整天不停運轉。
 * 5. 感測器異常保護 (Sensor Fault Handling)：
 *    - 連續 5 次無法讀取 DHT22 數值時，進入 FAULT 狀態安全停機並閃爍紅燈。
 * 6. 快速測試模式 (Fast Test Mode)：
 *    - 在 Serial Monitor 輸入 'T'，可將「5 分鐘延遲」縮短為「10 秒」、「15 分鐘手動」縮短為「15 秒」，
 *      方便在書桌上用吹氣測試完整流程！
 *
 * 需安裝程式庫 (Arduino IDE -> Library Manager)：
 * - "DHT sensor library" by Adafruit (以及相依的 "Adafruit Unified Sensor")
 *
 * 預設接線 (Arduino Uno / Nano)：
 * - D3  : 手動強排 / 停止 / 復歸按鈕 (另一端接 GND，採 INPUT_PULLUP)
 * - D4  : DHT22 (AM2302) 溫濕度感測器 DATA 腳
 * - D7  : 5V 繼電器模組 IN (控制 12V DC 測試風扇或抽風機)
 * - D10 : 綠燈 LED (正常待機 / 乾爽)
 * - D11 : 黃燈 LED (恆亮=抽風中，閃爍=延遲排濕倒數中)
 * - D12 : 紅燈 LED (閃爍=感測器異常或過熱休息保護)
 */

#include <DHT.h>

// ==================== 腳位與感測器設定 ====================
const int PIN_BUTTON      = 3;
const int PIN_DHT         = 4;
const int PIN_FAN_RELAY   = 7;
const int PIN_LED_GREEN   = 10;
const int PIN_LED_YELLOW  = 11;
const int PIN_LED_RED     = 12;

#define DHT_TYPE DHT22
DHT dht(PIN_DHT, DHT_TYPE);

// 多數市售 5V 單路繼電器為「低電位觸發 (LOW 啟動)」；若為高電位觸發請改為 false
const bool RELAY_ACTIVE_LOW = true;

// ==================== 控制與安全保護參數 ====================
const float HUMIDITY_ON_PCT  = 75.0;  // 濕度 >= 75% 啟動自動抽風
const float HUMIDITY_OFF_PCT = 60.0;  // 濕度 <= 60% 進入延遲關閉

const unsigned long SAMPLE_MS          = 2000;            // DHT22 建議至少 2 秒取樣一次
const unsigned long RUN_ON_DELAY_MS    = 5UL * 60000UL;   // 延遲排濕：5 分鐘
const unsigned long MANUAL_BOOST_MS    = 15UL * 60000UL;  // 手動強排：15 分鐘
const unsigned long MAX_AUTO_RUN_MS    = 60UL * 60000UL;  // 最長連續自動抽風：60 分鐘
const unsigned long COOLDOWN_REST_MS   = 15UL * 60000UL;  // 連續運轉保護休息：15 分鐘

// 快速測試模式時間（透過 Serial 輸入 'T' 切換）
const unsigned long TEST_RUN_ON_MS     = 10000UL;         // 測試用延遲：10 秒
const unsigned long TEST_BOOST_MS      = 15000UL;         // 測試用手動：15 秒

const int MAX_SENSOR_ERRORS            = 5;               // 連續讀取失敗上限
const unsigned long BLINK_MS           = 400;
const unsigned long DEBOUNCE_MS        = 50;

// ==================== 系統狀態定義 (FSM) ====================
enum SystemState {
  STATE_IDLE,          // 待機監控中
  STATE_AUTO_EXHAUST,  // 自動抽風排濕中
  STATE_RUN_ON_DELAY,  // 濕度已降，延遲排濕倒數中
  STATE_MANUAL_BOOST,  // 手動強排中（除臭）
  STATE_COOLDOWN_REST, // 連續運轉過久，暫停休息保護
  STATE_SENSOR_FAULT   // 感測器讀取異常鎖定
};

SystemState currentState = STATE_IDLE;
unsigned long stateEnterTime = 0;
unsigned long lastSampleTime = 0;
unsigned long lastBlinkTime = 0;
bool blinkFlag = false;
bool fastTestMode = false;
int sensorErrorCount = 0;

// 濕度移動平均濾波（5 筆）
const int FILTER_SIZE = 5;
float humBuffer[FILTER_SIZE];
int humIndex = 0;
bool humFilled = false;
float lastTempC = 25.0;
float lastHumidity = 55.0;

// 按鈕防彈跳
int lastBtnReading = HIGH;
int stableBtnState = HIGH;
unsigned long lastDebounceTime = 0;

// ==================== 工具函式 ====================
void setFan(bool on) {
  if (RELAY_ACTIVE_LOW) {
    digitalWrite(PIN_FAN_RELAY, on ? LOW : HIGH);
  } else {
    digitalWrite(PIN_FAN_RELAY, on ? HIGH : LOW);
  }
}

void setLeds(bool green, bool yellow, bool red) {
  digitalWrite(PIN_LED_GREEN, green ? HIGH : LOW);
  digitalWrite(PIN_LED_YELLOW, yellow ? HIGH : LOW);
  digitalWrite(PIN_LED_RED, red ? HIGH : LOW);
}

float getFilteredHumidity(float newVal) {
  humBuffer[humIndex] = newVal;
  humIndex = (humIndex + 1) % FILTER_SIZE;
  if (humIndex == 0) {
    humFilled = true;
  }
  int count = humFilled ? FILTER_SIZE : humIndex;
  float sum = 0.0;
  for (int i = 0; i < count; i++) {
    sum += humBuffer[i];
  }
  return sum / count;
}

const char* stateName(SystemState s) {
  switch (s) {
    case STATE_IDLE:          return "IDLE";
    case STATE_AUTO_EXHAUST:  return "AUTO_EXHAUST";
    case STATE_RUN_ON_DELAY:  return "RUN_ON_DELAY";
    case STATE_MANUAL_BOOST:  return "MANUAL_BOOST";
    case STATE_COOLDOWN_REST: return "COOLDOWN_REST";
    case STATE_SENSOR_FAULT:  return "SENSOR_FAULT";
    default:                  return "UNKNOWN";
  }
}

void enterState(SystemState nextState) {
  if (currentState == nextState) {
    return;
  }
  currentState = nextState;
  stateEnterTime = millis();

  Serial.print("[STATE] -> ");
  Serial.println(stateName(currentState));
}

bool checkButtonPressed() {
  int reading = digitalRead(PIN_BUTTON);
  if (reading != lastBtnReading) {
    lastDebounceTime = millis();
  }
  lastBtnReading = reading;

  if ((millis() - lastDebounceTime) > DEBOUNCE_MS) {
    if (reading != stableBtnState) {
      stableBtnState = reading;
      if (stableBtnState == LOW) {
        return true;
      }
    }
  }
  return false;
}

void handleSerialCommands() {
  if (!Serial.available()) {
    return;
  }
  char cmd = Serial.read();
  switch (cmd) {
    case 'B':
    case 'b':
      Serial.println("[CMD] Manual boost triggered.");
      enterState(STATE_MANUAL_BOOST);
      break;
    case 'R':
    case 'r':
      sensorErrorCount = 0;
      Serial.println("[CMD] System reset to IDLE.");
      enterState(STATE_IDLE);
      break;
    case 'T':
    case 't':
      fastTestMode = !fastTestMode;
      Serial.print("[CMD] Fast Test Mode: ");
      Serial.println(fastTestMode ? "ON (10s delay / 15s boost)" : "OFF (5m delay / 15m boost)");
      break;
    case 'S':
    case 's':
      Serial.print("[INFO] State=");
      Serial.print(stateName(currentState));
      Serial.print(" | Humidity=");
      Serial.print(lastHumidity, 1);
      Serial.print("% | Temp=");
      Serial.print(lastTempC, 1);
      Serial.print("C | FastTest=");
      Serial.println(fastTestMode ? "ON" : "OFF");
      break;
    default:
      break;
  }
}

// ==================== 主程式 ====================
void setup() {
  Serial.begin(115200);
  dht.begin();

  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_FAN_RELAY, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);

  setFan(false);
  setLeds(true, false, false);

  Serial.println("================================================");
  Serial.println("  浴室自動抽風除濕控制器 (Bathroom Exhaust FSM)  ");
  Serial.println("  指令: B=手動強排 R=復歸 T=快速測試模式 S=狀態   ");
  Serial.println("================================================");
  Serial.println("OnThreshold,OffThreshold,HumidityPct,FanState");
}

void loop() {
  unsigned long now = millis();

  if (now - lastBlinkTime >= BLINK_MS) {
    lastBlinkTime = now;
    blinkFlag = !blinkFlag;
  }

  handleSerialCommands();

  // 實體按鈕操作（任何時間皆即時響應）
  if (checkButtonPressed()) {
    if (currentState == STATE_SENSOR_FAULT || currentState == STATE_COOLDOWN_REST) {
      sensorErrorCount = 0;
      Serial.println("[BTN] Fault/Rest cleared by user.");
      enterState(STATE_IDLE);
    } else if (currentState == STATE_IDLE) {
      Serial.println("[BTN] Manual boost started.");
      enterState(STATE_MANUAL_BOOST);
    } else {
      // 正在自動抽風、延遲排濕或手動強排時，按一下即停止回到待機
      Serial.println("[BTN] Fan stopped by user.");
      enterState(STATE_IDLE);
    }
  }

  // 每 2 秒讀取一次 DHT22 並執行控制狀態機
  if (now - lastSampleTime < SAMPLE_MS) {
    return;
  }
  lastSampleTime = now;

  float rawH = dht.readHumidity();
  float rawT = dht.readTemperature();

  if (isnan(rawH) || isnan(rawT)) {
    sensorErrorCount++;
    Serial.print("[WARN] DHT22 read failed (");
    Serial.print(sensorErrorCount);
    Serial.println(")");
    if (sensorErrorCount >= MAX_SENSOR_ERRORS) {
      enterState(STATE_SENSOR_FAULT);
    }
  } else {
    sensorErrorCount = 0;
    lastTempC = rawT;
    lastHumidity = getFilteredHumidity(rawH);
    if (currentState == STATE_SENSOR_FAULT) {
      // 若感測器恢復正常，自動回到待機
      enterState(STATE_IDLE);
    }
  }

  unsigned long runOnLimit = fastTestMode ? TEST_RUN_ON_MS : RUN_ON_DELAY_MS;
  unsigned long boostLimit = fastTestMode ? TEST_BOOST_MS : MANUAL_BOOST_MS;

  // 有限狀態機邏輯
  switch (currentState) {
    case STATE_IDLE:
      setFan(false);
      setLeds(true, false, false);
      if (lastHumidity >= HUMIDITY_ON_PCT) {
        enterState(STATE_AUTO_EXHAUST);
      }
      break;

    case STATE_AUTO_EXHAUST:
      setFan(true);
      setLeds(false, true, false);
      if (lastHumidity <= HUMIDITY_OFF_PCT) {
        enterState(STATE_RUN_ON_DELAY);
      } else if (now - stateEnterTime >= MAX_AUTO_RUN_MS) {
        Serial.println("[PROTECT] Max continuous run reached. Resting fan.");
        enterState(STATE_COOLDOWN_REST);
      }
      break;

    case STATE_RUN_ON_DELAY:
      setFan(true);
      setLeds(false, blinkFlag, false);
      if (lastHumidity >= HUMIDITY_ON_PCT) {
        // 若又有人洗澡導致濕度飆升，切回自動抽風
        enterState(STATE_AUTO_EXHAUST);
      } else if (now - stateEnterTime >= runOnLimit) {
        enterState(STATE_IDLE);
      }
      break;

    case STATE_MANUAL_BOOST:
      setFan(true);
      setLeds(true, true, false); // 綠+黃恆亮表示手動強排
      if (now - stateEnterTime >= boostLimit) {
        enterState(STATE_IDLE);
      }
      break;

    case STATE_COOLDOWN_REST:
      setFan(false);
      setLeds(false, false, blinkFlag);
      if (now - stateEnterTime >= COOLDOWN_REST_MS) {
        enterState(STATE_IDLE);
      }
      break;

    case STATE_SENSOR_FAULT:
      setFan(false);
      setLeds(false, false, blinkFlag);
      break;
  }

  // Serial Plotter 輸出（FanState 以 0 或 90 表示方便同圖觀察）
  bool isFanOn = (currentState == STATE_AUTO_EXHAUST ||
                  currentState == STATE_RUN_ON_DELAY ||
                  currentState == STATE_MANUAL_BOOST);
  Serial.print(HUMIDITY_ON_PCT);
  Serial.print(",");
  Serial.print(HUMIDITY_OFF_PCT);
  Serial.print(",");
  Serial.print(lastHumidity, 1);
  Serial.print(",");
  Serial.println(isFanOn ? 90 : 0);
}
