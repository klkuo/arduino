# 02 - DC 馬達轉速 PID 閉迴路控制 (PID DC Motor Speed Control)

## 專案目標
實作完整的數位 **PID 閉迴路轉速控制器**，當馬達負載改變（例如用手輕觸轉軸阻力增加）時，控制器會自動提升 PWM 佔空比以維持目標轉速。

## 硬體需求
- Arduino Uno / Nano
- 含編碼器（光電碼盤或霍爾編碼器）的 DC 馬達
- L298N 或 TB6612FNG 馬達驅動板
- 外部馬達電源（依馬達規格，通常 6V–12V，並與 Arduino 共地 GND）

## 接線說明
| 元件腳位 | Arduino 腳位 |
| :--- | :--- |
| 編碼器 A 相 | `D2` (INT0) |
| L298N ENA (PWM) | `D5` |
| L298N IN1 | `D8` |
| L298N IN2 | `D9` |

## 工程實作亮點
1. **抗積分飽和 (Anti-Windup)**：限制 `integralTerm` 上下限，避免馬達卡住或飽和後恢復過慢。
2. **量測值微分 (Derivative on Measurement)**：微分項對 `-actualRpm` 計算，而非對 `error` 計算，消除改變目標轉速時的 Derivative Kick。
3. **即時序列埠調參**：不需重新燒錄即可在 Serial Monitor（`115200` baud）輸入指令調整參數：
   - `S150` → 設定目標轉速為 `150 RPM`
   - `P1.5` → 設定 `Kp = 1.5`
   - `I2.5` → 設定 `Ki = 2.5`
   - `D0.03` → 設定 `Kd = 0.03`
