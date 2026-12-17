# 04 - 工業輸送帶有限狀態機控制 (FSM Industrial Conveyor)

## 專案目標
以工業自動化（PLC 思維）實作**有限狀態機 (Finite State Machine)**，整合非阻塞計時、感測器觸發分揀、供料逾時異常偵測，以及最高優先權的硬體緊急停止（E-Stop）安全連鎖。

## 狀態轉換圖

```
  [IDLE] --(Start)--> [RUNNING] --(Sensor)--> [SORTING]
    ^                    |  ^                     |
    |-----(Stop)---------|  |----(1.5s done)------|
    |                    |
    |                 (15s timeout)
    |                    v
    |<---(Reset)----- [FAULT]

  (Any State) --(E-Stop Interrupt)--> [E_STOP] --(Release E-Stop + Reset)--> [IDLE]
```

## 接線說明（皆採 `INPUT_PULLUP`，按鈕另一端接 GND）
| 功能 | Arduino 腳位 |
| :--- | :--- |
| 緊急停止 (E-Stop) | `D2` (外部中斷) |
| 啟動 / 復歸 (Start/Reset) | `D3` |
| 停止 (Stop) | `D4` |
| 工件感測器 (IR/光電) | `D5` |
| 輸送帶繼電器 | `D8` |
| 分揀推桿繼電器 | `D9` |
| 綠燈 / 黃燈 / 紅燈 | `D10` / `D11` / `D12` |

## 測試方式
即使沒有實體馬達與繼電器，只要在麵包板接上 3 顆 LED 與幾條杜邦線（輕觸 GND 模擬按鈕與感測器），即可搭配 Serial Monitor (`115200` baud) 完整測試所有狀態轉換與安全復歸流程。
