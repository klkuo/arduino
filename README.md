# Arduino 工程控制與居家自動化專案集

這個專案庫收錄由淺入深的 **Arduino 工程控制（Control Engineering）** 範例，以及結合控制理論的 **家庭實用自動化專案**。所有專案皆採標準 Arduino IDE 目錄結構，並支援 **Serial Plotter（序列埠繪圖家）** 即時觀察控制曲線。

## 🏠 家庭實用專案

| 編號 | 專案資料夾 | 主題 | 附帶文件 |
| :--- | :--- | :--- | :--- |
| 05 | [05_auto_plant_watering](./05_auto_plant_watering) | **家庭自動澆花系統**（遲滯控制＋浸透等待＋防空轉保護） | [安裝指南](./05_auto_plant_watering/INSTALL_GUIDE.md) / [操作說明書](./05_auto_plant_watering/USER_MANUAL.md) |
| 06 | [06_bathroom_exhaust_control](./06_bathroom_exhaust_control) | **浴室自動抽風除濕控制器**（濕度遲滯＋延遲排濕＋手動強排） | [安裝指南](./06_bathroom_exhaust_control/INSTALL_GUIDE.md) / [操作說明書](./06_bathroom_exhaust_control/USER_MANUAL.md) |

## ⚙️ 工程控制基礎範例

| 編號 | 專案資料夾 | 控制主題 | 核心概念 |
| :--- | :--- | :--- | :--- |
| 01 | [01_hysteresis_temp_control](./01_hysteresis_temp_control) | 遲滯溫控系統 (On-Off / Bang-Bang) | 回授控制、遲滯區間、防繼電器抖動、移動平均濾波 |
| 02 | [02_pid_dc_motor_speed](./02_pid_dc_motor_speed) | DC 馬達轉速 PID 閉迴路控制 | 編碼器中斷測速、離散 PID、抗積分飽和、Serial 即時調參 |
| 03 | [03_pid_distance_beam](./03_pid_distance_beam) | 球桿系統 / 位置 PID 控制 | 超音波測距、EMA 低通濾波、伺服馬達致動、阻尼穩定 |
| 04 | [04_fsm_industrial_conveyor](./04_fsm_industrial_conveyor) | 工業輸送帶有限狀態機 (FSM) | 非阻塞計時 (`millis`)、狀態機、緊急停止 (E-Stop)、逾時故障偵測 |

## 使用方式

1. 使用 [Arduino IDE](https://www.arduino.cc/en/software)（或 PlatformIO）開啟任一子資料夾中的 `.ino` 檔案。
2. 依照各專案內的 `README.md` / `INSTALL_GUIDE.md` 進行接線與零件安置。
3. 上傳程式後，開啟 **Tools → Serial Plotter**（鮑率 `115200`）即可觀察即時控制響應曲線。
