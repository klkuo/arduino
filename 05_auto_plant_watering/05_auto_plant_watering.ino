/*
 * 專案 05：家庭自動澆花系統 (Automatic Plant Watering System)
 *
 * 工程控制特色：
 * 1. 遲滯閉迴路控制 (Hysteresis Closed-Loop Control)：
 *    - 土壤濕度 <= MOISTURE_LOW_PCT (預設 35%) 時啟動澆水
 *    - 土壤濕度 >= MOISTURE_HIGH_PCT (預設 65%) 時停止澆水
 *    - 避免在臨界點反覆開關水泵。
 * 2. 浸透冷卻機制 (Soak Cooldown)：
 *    - 單次抽水最多 MAX_WATERING_MS (預設 8 秒)，接著進入 30 秒浸透等待期，
 *      讓水分充分滲透到土壤與感測器周圍再重新評估，防止澆水過量。
 * 3. 防空轉異常保護 (Dry-Run Fault Protection)：
 *    - 若連續抽水 MAX_CONSECUTIVE_CYCLES (預設 3 次) 後濕度仍未上升，
 *      自動判定「水箱缺水或水管脫落」並鎖定進入 FAULT 狀態，保護馬達不燒毀。
 * 4. 移動平均濾波 (Moving Average Filter)：
 *    - 濾除感測器 ADC 雜訊，避免誤動作。
 * 5. 手動按鈕 & Serial 指令：
 *    - 按下實體按鈕：一般狀態可手動澆水 3 秒；異常狀態可解除 FAULT 鎖定。
 *    - Serial Monitor (115200 baud) 支援指令：'C' 切換校準模式、'W' 手動澆水、'R' 異常復歸、'S' 查詢狀態。
 *
 * 預設接線 (Arduino Uno / Nano)：
 * - A0  : 電容式土壤濕度感測器 (Capacitive Soil Moisture Sensor) 訊號線 (AOUT)
 * - D3  : 手動澆水 / 異常復歸按鈕 (另一端接 GND，採 INPUT_PULLUP)
 * - D6  : 主動式蜂鳴器 (+) (選配，異常時提示)
 * - D7  : 5V 繼電器模組 IN (控制迷你沉水馬達電源)
 * - D10 : 綠燈 LED (正常待機 / 濕度充足)
 * - D11 : 黃燈/藍燈 LED (恆亮=澆水中，閃爍=浸透等待中)
 * - D12 : 紅燈 LED (閃爍=缺水或異常鎖定)
 */

// ==================== 腳位定義 ====================
const int PIN_MOISTURE_SENSOR = A0;
const int PIN_BUTTON          = 3;
const int PIN_BUZZER          = 6;
const int PIN_PUMP_RELAY      = 7;
const int PIN_LED_GREEN       = 10;
const int PIN_LED_YELLOW      = 11;
const int PIN_LED_RED         = 12;

// ==================== 硬體與校準參數 ====================
// 市售單路 5V 繼電器模組多為「低電位觸發 (LOW 啟動)」。
// 若你的繼電器或 MOSFET 是高電位觸發，請改為 false。
const bool RELAY_ACTIVE_LOW = true;

// 土壤濕度兩點校準值（請依 INSTALL_GUIDE.md 實際量測後修改）：
// 電容式感測器通常「越乾數值越大、越濕數值越小」
const int RAW_DRY_VALUE = 590;  // 感測器放在乾燥空氣中的 ADC 讀數 (0%)
const int RAW_WET_VALUE = 260;  // 感測器浸入清水中（至標示線）的 ADC 讀數 (100%)

// ==================== 控制與安全保護參數 ====================
const float MOISTURE_LOW_PCT       = 35.0;   // 低於此濕度啟動澆水 (%)
const float MOISTURE_HIGH_PCT      = 65.0;   // 高於此濕度視為已濕潤 (%)
const unsigned long SAMPLE_MS      = 500;    // 感測器取樣間隔 (ms)
const unsigned long MAX_WATER_MS   = 8000;   // 單次最長抽水時間 (8 秒)
const unsigned long MANUAL_WATER_MS = 3000;  // 手動按鈕單次補水時間 (3 秒)
const unsigned long SOAK_WAIT_MS   = 30000;  // 澆水後浸透等待時間 (30 秒)
const int MAX_CONSECUTIVE_CYCLES   = 3;      // 連續抽水超過此次數仍乾 -> 判定異常鎖定
const unsigned long BLINK_MS       = 400;    // 指示燈閃爍週期 (ms)
const unsigned long DEBOUNCE_MS    = 50;     // 按鈕防彈跳時間 (ms)

// ==================== 系統狀態定義 (FSM) ====================
enum SystemState {
  STATE_IDLE,          // 待機監控中
  STATE_WATERING,      // 自動澆水中
  STATE_MANUAL_WATER,  // 手動補水中
  STATE_SOAK_WAIT,     // 浸透等待中（讓水分擴散）
  STATE_FAULT          // 異常鎖定（疑似缺水或管路脫落）
};

SystemState currentState = STATE_IDLE;
unsigned long stateEnterTime = 0;
unsigned long lastSampleTime = 0;
unsigned long lastBlinkTime = 0;
bool blinkFlag = false;

int consecutiveCycles = 0;
bool calibrationMode = false;

// 移動平均濾波緩衝區
const int FILTER_SIZE = 10;
int rawBuffer[FILTER_SIZE];
int bufferIndex = 0;
bool bufferFilled = false;

// 按鈕防彈跳狀態
int lastBtnReading = HIGH;
int stableBtnState = HIGH;
unsigned long lastDebounceTime = 0;

// ==================== 工具函式 ====================
void setPump(bool on) {
  if (RELAY_ACTIVE_LOW) {
    digitalWrite(PIN_PUMP_RELAY, on ? LOW : HIGH);
  } else {
    digitalWrite(PIN_PUMP_RELAY, on ? HIGH : LOW);
  }
}

void setLeds(bool green, bool yellow, bool red) {
  digitalWrite(PIN_LED_GREEN, green ? HIGH : LOW);
  digitalWrite(PIN_LED_YELLOW, yellow ? HIGH : LOW);
  digitalWrite(PIN_LED_RED, red ? HIGH : LOW);
}

int getFilteredRaw(int newRaw) {
  rawBuffer[bufferIndex] = newRaw;
  bufferIndex = (bufferIndex + 1) % FILTER_SIZE;
  if (bufferIndex == 0) {
    bufferFilled = true;
  }
  int count = bufferFilled ? FILTER_SIZE : bufferIndex;
  long sum = 0;
  for (int i = 0; i < count; i++) {
    sum += rawBuffer[i];
  }
  return (int)(sum / count);
}

float rawToPercent(int rawVal) {
  if (RAW_DRY_VALUE == RAW_WET_VALUE) {
    return 0.0;
  }
  float pct = 100.0 * (float)(RAW_DRY_VALUE - rawVal) / (float)(RAW_DRY_VALUE - RAW_WET_VALUE);
  return constrain(pct, 0.0, 100.0);
}

const char* stateName(SystemState s) {
  switch (s) {
    case STATE_IDLE:         return "IDLE";
    case STATE_WATERING:     return "WATERING";
    case STATE_MANUAL_WATER: return "MANUAL_WATER";
    case STATE_SOAK_WAIT:    return "SOAK_WAIT";
    case STATE_FAULT:        return "FAULT";
    default:                 return "UNKNOWN";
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
        return true; // 偵測到按下事件
      }
    }
  }
  return false;
}

void handleSerialCommands(float currentMoisture, int filteredRaw) {
  if (!Serial.available()) {
    return;
  }
  char cmd = Serial.read();
  switch (cmd) {
    case 'C':
    case 'c':
      calibrationMode = !calibrationMode;
      Serial.print("[CAL] Calibration mode: ");
      Serial.println(calibrationMode ? "ON (Pump disabled)" : "OFF");
      if (calibrationMode) {
        setPump(false);
        enterState(STATE_IDLE);
      }
      break;
    case 'W':
    case 'w':
      if (!calibrationMode && currentState != STATE_FAULT) {
        Serial.println("[CMD] Manual watering triggered.");
        enterState(STATE_MANUAL_WATER);
      }
      break;
    case 'R':
    case 'r':
      consecutiveCycles = 0;
      digitalWrite(PIN_BUZZER, LOW);
      Serial.println("[CMD] System reset to IDLE.");
      enterState(STATE_IDLE);
      break;
    case 'S':
    case 's':
      Serial.print("[INFO] State=");
      Serial.print(stateName(currentState));
      Serial.print(" | RawADC=");
      Serial.print(filteredRaw);
      Serial.print(" | Moisture=");
      Serial.print(currentMoisture, 1);
      Serial.print("% | Cycles=");
      Serial.println(consecutiveCycles);
      break;
    default:
      break;
  }
}

// ==================== 主程式 ====================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_PUMP_RELAY, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);

  setPump(false);
  digitalWrite(PIN_BUZZER, LOW);
  setLeds(true, false, false);

  // 初始化濾波器緩衝區
  int initialRaw = analogRead(PIN_MOISTURE_SENSOR);
  for (int i = 0; i < FILTER_SIZE; i++) {
    rawBuffer[i] = initialRaw;
  }
  bufferFilled = true;

  Serial.println("==========================================");
  Serial.println("  家庭自動澆花系統 (Auto Plant Watering)  ");
  Serial.println("  指令: C=校準模式 W=手動澆水 R=復歸 S=狀態");
  Serial.println("==========================================");
  Serial.println("LowThreshold,HighThreshold,MoisturePct,PumpState");
}

void loop() {
  unsigned long now = millis();

  // 更新閃爍時脈
  if (now - lastBlinkTime >= BLINK_MS) {
    lastBlinkTime = now;
    blinkFlag = !blinkFlag;
  }

  // 讀取實體按鈕
  bool btnPressed = checkButtonPressed();
  if (btnPressed) {
    if (currentState == STATE_FAULT) {
      consecutiveCycles = 0;
      digitalWrite(PIN_BUZZER, LOW);
      Serial.println("[BTN] Fault cleared by user.");
      enterState(STATE_IDLE);
    } else if (!calibrationMode && currentState == STATE_IDLE) {
      Serial.println("[BTN] Manual watering started.");
      enterState(STATE_MANUAL_WATER);
    } else if (currentState == STATE_WATERING || currentState == STATE_MANUAL_WATER) {
      Serial.println("[BTN] Watering stopped by user.");
      enterState(STATE_IDLE);
    }
  }

  // 定時取樣與控制迴路
  if (now - lastSampleTime < SAMPLE_MS) {
    return;
  }
  lastSampleTime = now;

  int rawVal = analogRead(PIN_MOISTURE_SENSOR);
  int filteredRaw = getFilteredRaw(rawVal);
  float moisturePct = rawToPercent(filteredRaw);

  handleSerialCommands(moisturePct, filteredRaw);

  // 校準模式：只印出原始 ADC，不啟動水泵
  if (calibrationMode) {
    setPump(false);
    setLeds(blinkFlag, blinkFlag, false);
    Serial.print("[CAL] RawADC=");
    Serial.print(filteredRaw);
    Serial.print(" | MappedPct=");
    Serial.print(moisturePct, 1);
    Serial.println("%");
    return;
  }

  // 有限狀態機控制邏輯
  switch (currentState) {
    case STATE_IDLE:
      setPump(false);
      digitalWrite(PIN_BUZZER, LOW);
      setLeds(true, false, false);

      if (moisturePct <= MOISTURE_LOW_PCT) {
        consecutiveCycles = 1;
        enterState(STATE_WATERING);
      } else if (moisturePct >= MOISTURE_HIGH_PCT) {
        consecutiveCycles = 0;
      }
      break;

    case STATE_WATERING:
      setPump(true);
      digitalWrite(PIN_BUZZER, LOW);
      setLeds(false, true, false);

      if (moisturePct >= MOISTURE_HIGH_PCT) {
        consecutiveCycles = 0;
        enterState(STATE_IDLE);
      } else if (now - stateEnterTime >= MAX_WATER_MS) {
        // 單次抽水達上限，先停下來等水分滲透
        enterState(STATE_SOAK_WAIT);
      }
      break;

    case STATE_MANUAL_WATER:
      setPump(true);
      digitalWrite(PIN_BUZZER, LOW);
      setLeds(false, true, false);

      if (now - stateEnterTime >= MANUAL_WATER_MS) {
        enterState(STATE_IDLE);
      }
      break;

    case STATE_SOAK_WAIT:
      setPump(false);
      digitalWrite(PIN_BUZZER, LOW);
      setLeds(false, blinkFlag, false);

      if (now - stateEnterTime >= SOAK_WAIT_MS) {
        if (moisturePct >= MOISTURE_HIGH_PCT) {
          consecutiveCycles = 0;
          enterState(STATE_IDLE);
        } else if (moisturePct <= MOISTURE_LOW_PCT) {
          if (consecutiveCycles >= MAX_CONSECUTIVE_CYCLES) {
            Serial.println("[ALARM] Water tank empty or hose disconnected! Entering FAULT.");
            enterState(STATE_FAULT);
          } else {
            consecutiveCycles++;
            enterState(STATE_WATERING);
          }
        } else {
          // 已介於 LOW 與 HIGH 之間，回到待機
          consecutiveCycles = 0;
          enterState(STATE_IDLE);
        }
      }
      break;

    case STATE_FAULT:
      setPump(false);
      setLeds(false, false, blinkFlag);
      // 蜂鳴器間歇提示（每秒短鳴一次，避免過於刺耳）
      digitalWrite(PIN_BUZZER, (blinkFlag && ((now / 1000) % 3 == 0)) ? HIGH : LOW);
      break;
  }

  // Serial Plotter 輸出（PumpState 以 0 或 80 表示方便同圖觀察）
  bool isPumpOn = (currentState == STATE_WATERING || currentState == STATE_MANUAL_WATER);
  Serial.print(MOISTURE_LOW_PCT);
  Serial.print(",");
  Serial.print(MOISTURE_HIGH_PCT);
  Serial.print(",");
  Serial.print(moisturePct, 1);
  Serial.print(",");
  Serial.println(isPumpOn ? 80 : 0);
}
