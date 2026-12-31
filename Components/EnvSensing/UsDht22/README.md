# UsDht22

- 負責：環境感測組（Farhad）
- 範圍：US DHT22（RMT 讀取），僅記錄
- 狀態：**v0.1 可運行**（2026-11-10 更新，原寫「骨架」已過時）
  - `Dht22Core`：時序解碼、校驗和、狀態機（host 可測）
  - `Dht22RmtEsp32`：ESP32-S3 RMT 後端
  - `Dht22SimIo`＋`UsDht22Sim`：SIL 用模擬
  - `UsDht22`：F´ 外殼
  - host 測試：`test/Dht22HostTest.cpp`
- 真 F´ 檢驗：`tools/verify/fprime_verify.sh Components/EnvSensing/UsDht22`

## ESP32-S3 腳位（2026-12-30）

- UsMcu（ESP32-S3）GPIO5，RMT TX／RX 共用同一條單線。`Dht22RmtEsp32` 建構子由原本必須傳入腳位，改為預設 GPIO5；明確傳入的腳位仍會覆蓋預設值。
- I2C 常數尚未接到實際匯流排驅動；目前兩級部署仍是 Linux SIL。尚未做實機測試。
- 依據 `docs/hardware/PINMAP.md`（main `fad283e`）。完整變更、FPP 硬體型號與驗證結果見 [環境感測 README](../README.md)。
