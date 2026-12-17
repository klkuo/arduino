# 05 - 家庭自動澆花系統 (Automatic Plant Watering System)

結合**遲滯閉迴路控制 (Hysteresis)**、**浸透冷卻機制 (Soak Cooldown)** 與**防空轉異常保護 (Dry-Run Fault Lock)** 的居家實用 Arduino 自動澆花控制器。

![零件實體安置與防虹吸示意圖](./images/physical_setup.jpg)

## 文件導覽
- 📦 **完整安裝、接線、零件擺放與校準**：[INSTALL_GUIDE.md](./INSTALL_GUIDE.md)（含完整電路接線圖與防虹吸擺放圖解）
- 📖 **日常操作、燈號說明與故障排除**：[USER_MANUAL.md](./USER_MANUAL.md)（含操作流程與燈號速查卡）
- 💻 **Arduino 完整程式碼**：[05_auto_plant_watering.ino](./05_auto_plant_watering.ino)

## 核心控制特色
- **遲滯回授控制**：預設濕度低於 `35%` 啟動澆水、高於 `65%` 停止，避免反覆開關水泵。
- **浸透等待機制**：單次抽水最長 `8 秒`，停泵 `30 秒` 讓水分滲透再評估，避免澆水過量爛根。
- **防空轉保護**：連續 3 輪澆水仍未回升則自動鎖定進入 `FAULT` 狀態（紅燈閃爍＋蜂鳴器提示），保護水泵不燒毀。
- **手動補水與復歸按鈕**：單鍵支援手動補水 3 秒、隨時中止澆水、以及異常復歸。
