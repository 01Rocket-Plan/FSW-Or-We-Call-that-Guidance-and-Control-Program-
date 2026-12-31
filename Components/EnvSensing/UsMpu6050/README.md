# UsMpu6050（US）

- **範圍：** MPU6050；僅 SdLogger；感測器原生軸
- **Base ID：** `0x4200`；Sim `UsMpu6050Sim` = `0x4280`
- **FPP module：** `Components`
- **核心：** `mpu6050_core.c`；F´ 外殼 `UsMpu6050.cpp`／`UsMpu6050Sim.cpp`
- **單測：** `../host_test/`
- **Sim 真值：** `MpuSimDevice::setTruth(accel_raw[3], gyro_raw[3])` 餵入原生軸原始 ADC；host 測試 `test/MpuSimDeviceHostTest.cpp`

## ESP32-S3 腳位（2026-12-30）

- UsMcu（ESP32-S3）I2C0，GPIO8＝SDA、GPIO9＝SCL；MPU6050 預設位址 `0x68`（未改）。這是上級自己的匯流排，與下級分開。
- 本次新增上述 I2C 常數，但尚未接到實際 I2C 驅動；目前兩級部署仍是 Linux SIL。尚未做實機測試。
- 依據 `docs/hardware/PINMAP.md`（main `fad283e`）。完整變更、FPP 硬體型號與驗證結果見 [環境感測 README](../README.md)。
