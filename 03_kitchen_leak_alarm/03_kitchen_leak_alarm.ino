/*
 * 專案 03：廚房漏水警報與自動切斷系統 (Kitchen Water Leak Alarm & Auto Shutoff)
 *
 * 工程控制與安全防呆特色：
 * 1. 防氧化脈衝供電 (Anti-Corrosion Pulsed Powering)：
 *    - 漏水感測板若 24 小時持續通電，遇潮濕極易電解氧化損壞。
 *    - 本程式改由 D5 腳位供電，每秒僅通電 20ms 讀取完即斷電，大幅延長感測器壽命！
 * 2. 3 秒防誤觸確認 (Debounce Confirmation Timer)：
 *    - 必須連續 3 秒偵測到積水才正式觸發警報，避免偶發一滴水花造成誤報。
 * 3. 安全鎖定機制 (Latched Safety Interlock)：
 *    - 一旦確認漏水進入 ALARM 狀態，即使之後水乾了也會保持鎖定，
 *      並連動繼電器 (D7) 切斷 12V 電磁水閥（選配），確保主人一定會發現。
 * 4. 人性化按鈕操作 (D3)：
 *    - 待機時短按：自我測試（三燈快閃＋蜂鳴器嗶兩聲，定期確認警報器正常）
 *    - 警報時短按：蜂鳴器靜音 (MUTED)，方便清理現場不吵雜（紅燈與切水仍保持鎖定）
 *    - 擦乾後長按 2 秒：解除鎖定並復歸回正常監控 (IDLE)
 * 5. 支援雙區擴充 (Zone 1 + Zone 2)：
 *    - 預設啟用 A0（流理台下方）；若加裝第二片感測板於洗碗機／淨水器旁，
 *      將 ENABLE_ZONE_2 改為 true 並接至 A1 即可。
 *
 * 預設接線 (Arduino Uno / Nano)：
 * - D5  : 漏水感測板電源 VCC（脈衝供電防氧化！）
 * - A0  : 漏水感測板 1 訊號線 (S / Signal)
 * - A1  : 漏水感測板 2 訊號線 (選配，預設關閉)
 * - D3  : 靜音 / 長按復歸 / 自檢按鈕 (另一端接 GND，採 INPUT_PULLUP)
 * - D6  : 5V 主動式蜂鳴器 (+)
 * - D7  : 5V 繼電器模組 IN（選配：控制 12V DC 電磁水閥切斷水源）
 * - D10 : 綠燈 LED (正常監控 / 乾燥安全)
 * - D11 : 黃燈 LED (閃爍=3秒確認中，恆亮=已靜音)
 * - D12 : 紅燈 LED (閃爍=漏水警報鎖定)
 */

// ==================== 腳位定義 ====================
const int PIN_BUTTON       = 3;
const int PIN_SENSOR_POWER = 5;   // 脈衝供電腳位（防電解氧化）
const int PIN_BUZZER       = 6;
const int PIN_VALVE_RELAY  = 7;   // 選配：控制 12V 電磁水閥
const int PIN_LED_GREEN    = 10;
const int PIN_LED_YELLOW   = 11;
const int PIN_LED_RED      = 12;
const int PIN_LEAK_ZONE_1  = A0;
const int PIN_LEAK_ZONE_2  = A1;

// ==================== 控制與保護參數 ====================
const bool RELAY_ACTIVE_LOW = true;    // 多數市售 5V 繼電器為低電位觸發
const bool ENABLE_ZONE_2    = false;   // 若有接第二片感測板 (A1) 請改為 true

const int LEAK_THRESHOLD    = 250;     // ADC >= 250 判定為接觸到積水 (0~1023)
const unsigned long SAMPLE_MS        = 1000;  // 每 1 秒脈衝偵測一次
const unsigned long CONFIRM_DELAY_MS = 3000;  // 需連續偵測 3 秒才觸發正式警報
const unsigned long LONG_PRESS_MS    = 2000;  // 長按 2 秒解除警報鎖定
const unsigned long BLINK_FAST_MS    = 250;   // 警報紅燈快閃週期

// ==================== 系統狀態定義 (FSM) ====================
enum SystemState {
  STATE_IDLE,        // 正常監控中（乾燥安全）
  STATE_CONFIRMING,  // 疑似偵測到水，3 秒防誤觸確認中
  STATE_ALARM,       // 漏水警報鎖定（蜂鳴器大響＋繼電器動作）
  STATE_MUTED        // 已靜音鎖定（停止蜂鳴，紅燈持續閃爍提醒查修）
};

SystemState currentState = STATE_IDLE;
unsigned long stateEnterTime = 0;
unsigned long lastSampleTime = 0;
unsigned long lastBlinkTime  = 0;
bool blinkFlag = false;

int lastZone1Val = 0;
int lastZone2Val = 0;

// 按鈕長短按偵測狀態
bool btnWasPressed = false;
unsigned long btnPressStart = 0;
bool longPressHandled = false;

// ==================== 工具函式 ====================
void setShutoffRelay(bool triggerShutoff) {
  if (RELAY_ACTIVE_LOW) {
    digitalWrite(PIN_VALVE_RELAY, triggerShutoff ? LOW : HIGH);
  } else {
    digitalWrite(PIN_VALVE_RELAY, triggerShutoff ? HIGH : LOW);
  }
}

void setLeds(bool green, bool yellow, bool red) {
  digitalWrite(PIN_LED_GREEN, green ? HIGH : LOW);
  digitalWrite(PIN_LED_YELLOW, yellow ? HIGH : LOW);
  digitalWrite(PIN_LED_RED, red ? HIGH : LOW);
}

const char* stateName(SystemState s) {
  switch (s) {
    case STATE_IDLE:       return "IDLE";
    case STATE_CONFIRMING: return "CONFIRMING";
    case STATE_ALARM:      return "ALARM";
    case STATE_MUTED:      return "MUTED";
    default:               return "UNKNOWN";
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

// 脈衝式讀取感測器（通電 20ms -> 讀取 -> 立即斷電，防電解氧化）
void readLeakSensors(int &z1, int &z2) {
  digitalWrite(PIN_SENSOR_POWER, HIGH);
  delay(20); // 等待感測電路穩定

  z1 = analogRead(PIN_LEAK_ZONE_1);
  z2 = ENABLE_ZONE_2 ? analogRead(PIN_LEAK_ZONE_2) : 0;

  digitalWrite(PIN_SENSOR_POWER, LOW);
}

void runSelfTest() {
  Serial.println("[TEST] Running self-test (LEDs + Buzzer)...");
  for (int i = 0; i < 2; i++) {
    setLeds(true, true, true);
    digitalWrite(PIN_BUZZER, HIGH);
    delay(150);
    setLeds(false, false, false);
    digitalWrite(PIN_BUZZER, LOW);
    delay(150);
  }
  setLeds(true, false, false);
  Serial.println("[TEST] Self-test complete.");
}

void handleButton(unsigned long now) {
  bool isDown = (digitalRead(PIN_BUTTON) == LOW);

  if (isDown && !btnWasPressed) {
    btnWasPressed = true;
    btnPressStart = now;
    longPressHandled = false;
  } else if (isDown && btnWasPressed) {
    // 偵測長按 2 秒：復歸警報鎖定
    if (!longPressHandled && (now - btnPressStart >= LONG_PRESS_MS)) {
      longPressHandled = true;
      if (currentState == STATE_ALARM || currentState == STATE_MUTED) {
        Serial.println("[BTN] Long press -> Alarm reset to IDLE.");
        digitalWrite(PIN_BUZZER, LOW);
        setShutoffRelay(false);
        enterState(STATE_IDLE);
      }
    }
  } else if (!isDown && btnWasPressed) {
    // 放開按鈕：若未觸發長按且按住超過 50ms，視為短按
    unsigned long heldMs = now - btnPressStart;
    btnWasPressed = false;

    if (!longPressHandled && heldMs >= 50) {
      if (currentState == STATE_IDLE) {
        runSelfTest();
      } else if (currentState == STATE_ALARM) {
        Serial.println("[BTN] Short press -> Buzzer muted.");
        digitalWrite(PIN_BUZZER, LOW);
        enterState(STATE_MUTED);
      }
    }
  }
}

void handleSerialCommands() {
  if (!Serial.available()) {
    return;
  }
  char cmd = Serial.read();
  switch (cmd) {
    case 'T':
    case 't':
      if (currentState == STATE_IDLE) {
        runSelfTest();
      }
      break;
    case 'M':
    case 'm':
      if (currentState == STATE_ALARM) {
        Serial.println("[CMD] Alarm muted.");
        digitalWrite(PIN_BUZZER, LOW);
        enterState(STATE_MUTED);
      }
      break;
    case 'R':
    case 'r':
      Serial.println("[CMD] System reset to IDLE.");
      digitalWrite(PIN_BUZZER, LOW);
      setShutoffRelay(false);
      enterState(STATE_IDLE);
      break;
    case 'S':
    case 's':
      Serial.print("[INFO] State=");
      Serial.print(stateName(currentState));
      Serial.print(" | Zone1_ADC=");
      Serial.print(lastZone1Val);
      if (ENABLE_ZONE_2) {
        Serial.print(" | Zone2_ADC=");
        Serial.print(lastZone2Val);
      }
      Serial.print(" | Threshold=");
      Serial.println(LEAK_THRESHOLD);
      break;
    default:
      break;
  }
}

// ==================== 主程式 ====================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_SENSOR_POWER, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_VALVE_RELAY, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);

  digitalWrite(PIN_SENSOR_POWER, LOW);
  digitalWrite(PIN_BUZZER, LOW);
  setShutoffRelay(false);
  setLeds(true, false, false);

  Serial.println("================================================");
  Serial.println("  廚房漏水警報系統 (Kitchen Water Leak Alarm)   ");
  Serial.println("  指令: T=自檢  M=靜音  R=復歸  S=查詢狀態       ");
  Serial.println("================================================");
  Serial.println("Threshold,Zone1_ADC,AlarmState");
}

void loop() {
  unsigned long now = millis();

  if (now - lastBlinkTime >= BLINK_FAST_MS) {
    lastBlinkTime = now;
    blinkFlag = !blinkFlag;
  }

  handleButton(now);
  handleSerialCommands();

  // 更新輸出狀態（確保閃爍與蜂鳴器節奏流暢）
  switch (currentState) {
    case STATE_IDLE:
      setLeds(true, false, false);
      digitalWrite(PIN_BUZZER, LOW);
      setShutoffRelay(false);
      break;

    case STATE_CONFIRMING:
      setLeds(false, blinkFlag, false);
      digitalWrite(PIN_BUZZER, LOW);
      setShutoffRelay(false);
      break;

    case STATE_ALARM:
      setLeds(false, false, blinkFlag);
      digitalWrite(PIN_BUZZER, blinkFlag ? HIGH : LOW); // 急促斷續警報音
      setShutoffRelay(true);
      break;

    case STATE_MUTED:
      setLeds(false, true, blinkFlag); // 黃燈恆亮 + 紅燈閃爍提醒
      digitalWrite(PIN_BUZZER, LOW);
      setShutoffRelay(true);
      break;
  }

  // 每秒脈衝取樣一次感測器
  if (now - lastSampleTime < SAMPLE_MS) {
    return;
  }
  lastSampleTime = now;

  readLeakSensors(lastZone1Val, lastZone2Val);
  bool waterDetected = (lastZone1Val >= LEAK_THRESHOLD) ||
                       (ENABLE_ZONE_2 && lastZone2Val >= LEAK_THRESHOLD);

  // 狀態轉換邏輯
  if (currentState == STATE_IDLE && waterDetected) {
    enterState(STATE_CONFIRMING);
  } else if (currentState == STATE_CONFIRMING) {
    if (!waterDetected) {
      // 3 秒內水消失，判定為偶發水花，回到待機
      Serial.println("[INFO] Transient splash ignored.");
      enterState(STATE_IDLE);
    } else if (now - stateEnterTime >= CONFIRM_DELAY_MS) {
      Serial.println("[ALARM] WATER LEAK CONFIRMED! Shutoff triggered.");
      enterState(STATE_ALARM);
    }
  }
  // 注意：STATE_ALARM 與 STATE_MUTED 為安全鎖定狀態，必須由使用者長按按鈕或輸入 'R' 復歸

  // Serial Plotter 輸出
  bool isAlarmActive = (currentState == STATE_ALARM || currentState == STATE_MUTED);
  Serial.print(LEAK_THRESHOLD);
  Serial.print(",");
  Serial.print(lastZone1Val);
  Serial.print(",");
  Serial.println(isAlarmActive ? 800 : 0);
}
