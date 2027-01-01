# Framer

- 負責：無線組（子Bot1）
- Base ID：`0x8100`
- 範圍：§2 空中幀組幀（同步字／長度／標頭／CRC-32）
- 載體中性組幀器：供 WiFi 主鏈（`WifiDriver`／`WifiDriverSim`）與 BLE 備用（`BleDriver`）共用（原 LoRa Ra-02／SX1278 已全面棄用並移除）。
- `frameMax_B`：預設 **255 B**（沿用既有合約預設值，可透過參數調整；單幀上限為含 26 B 標頭＋酬載＋4 B CRC 之總長）。
- 幀頭 26 B＋CRC 4 B＝固定 30 B → 單幀最大酬載 **225 B**

## 幀佈局（大端）
| 偏移 | 欄位 |
|---|---|
| 0 | sync `0xDEADBEEF` (4) |
| 4 | length = payload_B (4) |
| 8 | ver+type (1) |
| 9 | source (1) |
| 10 | APID (2) |
| 12 | seq U32 (4) |
| 16 | bootCount (1) |
| 17 | t_s F64 (8) |
| 25 | valid (1) |
| 26 | payload N |
| 26+N | CRC-32（涵蓋 length..payload）|
