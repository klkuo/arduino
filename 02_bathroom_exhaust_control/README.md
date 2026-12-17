# 02 - 浴室自動抽風除濕控制器 (Bathroom Exhaust Fan Controller)

結合**濕度遲滯控制 (Hysteresis)**、**延遲排濕倒數 (Run-On Delay)**、**一鍵手動除臭強排**與**最長連續運轉保護**的居家實用 Arduino 浴室除濕控制器。

![浴室零件實體安置示意圖](./images/physical_setup.jpg)

## 文件導覽
- 📦 **完整安裝、接線、乾濕分區擺放與快速測試**：[INSTALL_GUIDE.md](./INSTALL_GUIDE.md)（含完整電路接線圖與安全提醒）
- 📖 **日常操作、燈號速查卡與故障排除**：[USER_MANUAL.md](./USER_MANUAL.md)
- 💻 **Arduino 完整程式碼**：[02_bathroom_exhaust_control.ino](./02_bathroom_exhaust_control.ino)

## 核心控制特色
- **濕度遲滯回授**：濕度 `>= 75%` 自動開抽風、降至 `<= 60%` 切換延遲排濕，避免繼電器反覆切換。
- **延遲關閉機制**：濕度達標後額外多抽 `5 分鐘`，徹底帶走磁磚與角落殘留水氣防發霉。
- **手動強排按鈕**：短按 `D3` 立即強排 `15 分鐘`（如廁除臭），再按一次可隨時關閉。
- **防過熱保護與異常偵測**：連續運轉滿 60 分鐘自動休息 15 分鐘；DHT22 斷線異常時自動停機並閃爍紅燈。
