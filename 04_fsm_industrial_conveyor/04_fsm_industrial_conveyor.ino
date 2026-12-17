/*
 * 專案 04：工業輸送帶有限狀態機控制 (FSM Industrial Conveyor Controller)
 *
 * 控制概念：
 * - 在 PLC 與工業控制系統中，除了連續控制 (PID)，離散事件控制 (Discrete Event Control)
 *   同樣至關重要，核心架構即為有限狀態機 (Finite State Machine, FSM)。
 * - 狀態定義：
 *     1. IDLE    : 待機中，等待啟動按鈕 (綠燈閃爍)
 *     2. RUNNING : 輸送帶運轉中，等待工件抵達感測器 (綠燈恆亮)
 *     3. SORTING : 偵測到工件，啟動分揀致動器 1.5 秒後恢復運轉 (黃燈恆亮)
 *     4. FAULT   : 異常（如連續運轉逾時無工件 / 卡料），停機並等待復歸 (紅燈閃爍)
 *     5. E_STOP  : 硬體緊急停止觸發，最高優先權立即切斷所有輸出 (紅燈恆亮)
 * - 全程使用 millis() 非阻塞設計，確保按鈕與安全訊號即時響應。
 *
 * 接線方式 (Arduino Uno，所有按鈕採 INPUT_PULLUP 接地觸發)：
 * - D2 : 緊急停止按鈕 E-Stop (硬體中斷，按下為 LOW)
 * - D3 : 啟動/復歸按鈕 Start/Reset (按下為 LOW)
 * - D4 : 停止按鈕 Stop (按下為 LOW)
 * - D5 : 工件感測器 (紅外線避障或光電開關，偵測到工件為 LOW)
 * - D8 : 輸送帶馬達繼電器
 * - D9 : 分揀推桿繼電器 / 電磁閥
 * - D10: 三色燈 - 綠燈 (RUN/IDLE)
 * - D11: 三色燈 - 黃燈 (SORTING)
 * - D12: 三色燈 - 紅燈 (FAULT/E_STOP)
 */

const int PIN_ESTOP_BTN = 2;
const int PIN_START_BTN = 3;
const int PIN_STOP_BTN = 4;
const int PIN_PART_SENSOR = 5;

const int PIN_CONVEYOR_RELAY = 8;
const int PIN_SORTER_RELAY = 9;
const int PIN_LED_GREEN = 10;
const int PIN_LED_YELLOW = 11;
const int PIN_LED_RED = 12;

// 時間常數 (ms)
const unsigned long SORT_DURATION_MS = 1500;
const unsigned long JAM_TIMEOUT_MS = 15000; // 運轉 15 秒未見工件視為供料異常
const unsigned long BLINK_INTERVAL_MS = 400;

enum SystemState {
  STATE_IDLE,
  STATE_RUNNING,
  STATE_SORTING,
  STATE_FAULT,
  STATE_ESTOP
};

SystemState currentState = STATE_IDLE;
volatile bool estopTriggered = false;

unsigned long stateEnterTime = 0;
unsigned long lastBlinkTime = 0;
bool blinkFlag = false;
unsigned long sortedCount = 0;

void estopISR() {
  estopTriggered = true;
}

const char* stateToString(SystemState s) {
  switch (s) {
    case STATE_IDLE:    return "IDLE";
    case STATE_RUNNING: return "RUNNING";
    case STATE_SORTING: return "SORTING";
    case STATE_FAULT:   return "FAULT";
    case STATE_ESTOP:   return "E_STOP";
    default:            return "UNKNOWN";
  }
}

void enterState(SystemState nextState) {
  if (currentState == nextState) {
    return;
  }
  currentState = nextState;
  stateEnterTime = millis();

  Serial.print("[FSM] Transition -> ");
  Serial.print(stateToString(currentState));
  Serial.print(" | SortedCount=");
  Serial.println(sortedCount);
}

void setOutputs(bool conveyor, bool sorter, bool green, bool yellow, bool red) {
  digitalWrite(PIN_CONVEYOR_RELAY, conveyor ? HIGH : LOW);
  digitalWrite(PIN_SORTER_RELAY, sorter ? HIGH : LOW);
  digitalWrite(PIN_LED_GREEN, green ? HIGH : LOW);
  digitalWrite(PIN_LED_YELLOW, yellow ? HIGH : LOW);
  digitalWrite(PIN_LED_RED, red ? HIGH : LOW);
}

bool isPressed(int pin) {
  return digitalRead(pin) == LOW;
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_ESTOP_BTN, INPUT_PULLUP);
  pinMode(PIN_START_BTN, INPUT_PULLUP);
  pinMode(PIN_STOP_BTN, INPUT_PULLUP);
  pinMode(PIN_PART_SENSOR, INPUT_PULLUP);

  pinMode(PIN_CONVEYOR_RELAY, OUTPUT);
  pinMode(PIN_SORTER_RELAY, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);

  setOutputs(false, false, false, false, false);
  attachInterrupt(digitalPinToInterrupt(PIN_ESTOP_BTN), estopISR, FALLING);

  Serial.println("=== Industrial Conveyor FSM Controller Ready ===");
  Serial.println("[FSM] Initial State -> IDLE");
}

void loop() {
  unsigned long now = millis();

  // 更新閃爍時脈
  if (now - lastBlinkTime >= BLINK_INTERVAL_MS) {
    lastBlinkTime = now;
    blinkFlag = !blinkFlag;
  }

  // 最高優先權安全檢查：硬體 E-Stop
  if (estopTriggered || isPressed(PIN_ESTOP_BTN)) {
    enterState(STATE_ESTOP);
  }

  // 有限狀態機邏輯
  switch (currentState) {
    case STATE_IDLE:
      setOutputs(false, false, blinkFlag, false, false);
      if (isPressed(PIN_START_BTN)) {
        enterState(STATE_RUNNING);
      }
      break;

    case STATE_RUNNING:
      setOutputs(true, false, true, false, false);
      if (isPressed(PIN_STOP_BTN)) {
        enterState(STATE_IDLE);
      } else if (isPressed(PIN_PART_SENSOR)) {
        sortedCount++;
        enterState(STATE_SORTING);
      } else if (now - stateEnterTime >= JAM_TIMEOUT_MS) {
        Serial.println("[ALARM] Feed timeout detected!");
        enterState(STATE_FAULT);
      }
      break;

    case STATE_SORTING:
      setOutputs(false, true, false, true, false);
      if (isPressed(PIN_STOP_BTN)) {
        enterState(STATE_IDLE);
      } else if (now - stateEnterTime >= SORT_DURATION_MS) {
        enterState(STATE_RUNNING);
      }
      break;

    case STATE_FAULT:
      setOutputs(false, false, false, false, blinkFlag);
      // 需明確按下 Start/Reset 復歸至 IDLE
      if (isPressed(PIN_START_BTN)) {
        enterState(STATE_IDLE);
      }
      break;

    case STATE_ESTOP:
      setOutputs(false, false, false, false, true);
      // 必須放開 E-Stop 按鈕後，再按 Start/Reset 才能解除鎖定
      if (!isPressed(PIN_ESTOP_BTN) && isPressed(PIN_START_BTN)) {
        estopTriggered = false;
        Serial.println("[SAFETY] E-Stop cleared by operator.");
        enterState(STATE_IDLE);
      }
      break;
  }
}
