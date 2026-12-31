# BaroDriver

- 負責：環境感測組（Farhad）
- 範圍：BME680 baroDriver＋Sim，EnvSample 另走 Recorder
- 狀態：骨架（TODO）

## ESP32-S3 腳位（2026-12-30）

- DsMcu（ESP32-S3）I2C0，GPIO8＝SDA、GPIO9＝SCL；BME680 預設位址 `0x77`（未改）。
- 本次新增上述 I2C 常數，但尚未接到實際 I2C 驅動；目前兩級部署仍是 Linux SIL。尚未做實機測試。
- 依據 `docs/hardware/PINMAP.md`（main `fad283e`）。完整變更、FPP 硬體型號與驗證結果見 [環境感測 README](../README.md)。
