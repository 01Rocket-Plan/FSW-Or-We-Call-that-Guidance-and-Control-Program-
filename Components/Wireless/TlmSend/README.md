# TlmSend

- 負責：無線組（子Bot1）
- Base ID：`0x8000`
- 範圍：頻道取樣 → 邏輯封包（SampleHeader 對齊）→ `comQueue.comIn`
- `t_s` 倒退發 `EVT_TIME_NONMONOTONIC`，仍送出

## 幀與速率（Issue #64 §2.3）

| 幀 | APID | 酬載 | 空中幀 | 預設速率 | 參數 |
|---|---|---|---|---|---|
| CorePack | `0x011`（待確認） | 18 B | 48 B | 5 Hz | `APID_RATE_DIV_CORE`＝20 |
| GPS | `0x012`（待確認） | 16 B | 46 B | 1 Hz | `APID_RATE_DIV_GPS`＝100 |
| P1 佔位 | `0x010` | 4 B | — | 停用 | `APID_RATE_DIV_P1`＝0 |
| P2 佔位 | `0x020` | 4 B | — | 停用 | `APID_RATE_DIV_P2`＝0 |
| P3 診斷 | `0x030` | 4 B | — | 1 Hz | `APID_RATE_DIV_P3`＝100 |
| P4 可犧牲 | `0x040` | 4 B | — | 0.5 Hz | `APID_RATE_DIV_P4`＝200 |

- 速率單位：tick 間隔（rg100Hz，1 拍＝10 ms）。**`rateDiv=0` 表示停用**（不排程、不取樣、不佔頻寬）；`addChannel` 與 `setRateDiv` 語意一致。
- APID 數值（CorePack／GPS）待首席對照 `Components/Recorder/TELEMETRY_EVENT_DICTIONARY.md` 確認；Framer 只收 11 bit APID（`(apid & 0xF800) == 0`）。

## 酬載版面

### CorePack（18 B，大端）

| 位移 | 型別 | 欄位 |
|---|---|---|
| [0..7] | 4×U16 | 舵機脈寬 µs（`pulse1_us..pulse4_us`） |
| [8..15] | 4×I16 | 姿態四元數 w,x,y,z，縮放 ×32767（已歸一化；超範圍夾住） |
| [16] | U8 | 旗標 bit0＝估態已對準（`aligned`）、bit1＝舵機鎖定（`locked`） |
| [17] | U8 | 保留 0 |

編解碼：`CorePackCodec.hpp`，namespace `Components::CorePack`（header-only 純函式）。

### GPS（16 B，大端）

| 位移 | 型別 | 欄位 |
|---|---|---|
| [0..3] | I32 | 緯度 1e-7° |
| [4..7] | I32 | 經度 1e-7° |
| [8..11] | I32 | 高度 mm |
| [12] | U8 | fix 型態 |
| [13] | U8 | 衛星數 |
| [14..15] | U16 | hdop×100（無單位的水平精度因子 `hdop` 乘 100；**不是**水平精度 cm）。`GnssFix` 沒有水平精度欄位，所以照實際內容定義為 hdop×100。`hdop` 為 NaN 或 ≤0 時填 0；上限夾在 65535 |

編解碼：`CorePackCodec.hpp`，namespace `Components::GpsPack`。

## 路由

- `portForApid`：CorePack → `pktOut[0]`（P1）；GPS → `kGpsPktOutPort`（目前＝0，走 P1）。
- `pktOut[4]` 與 `comQueue.comIn[0]` 的拓樸線**這次不接**；之後 GPS 改走 P0 只需改 `kGpsPktOutPort` 常數＋拓樸。

## 待辦

- `gnssIn`（`RocketTypes.GnssData`）已新增為選接輸入埠：收到 `GnssFix` 後經 `GpsPack::fromRadAndMeters` 轉存快取（`lat_rad`／`lon_rad` → `1e-7°`、`altMsl_m` → `mm`；`[14..15]` 依定義填 hdop×100＝`clamp(round(hdop * 100), 0, 65535)`，`hdop` 為 NaN 或 ≤0 時填 0）。UsMcu 已接 `gnssDriver.fixOut[0] -> tlmSend.gnssIn`，收到定位後送出該定位；DsMcu 尚未接此埠。尚未收到樣本時（DsMcu 未接線，或 UsMcu 的 GNSS 還沒有輸出）仍以全 0 版面送出；Linux SIL 的 UsMcu 使用真驅動 `gnssDriver`，預設不會自行產生 GNSS 定位。
- 每部署設定：`setSource(TlmSource)` 與 `setDefaultRateDiv(apid, rateDiv)` 供不同部署調整來源與預設速率（`UsMcu` 設為 `TlmSource::US` 並預設停用 `CorePack`，若 `prmDb` 有存檔則以參數為準）。
- `CorePack` 的真值來源埠（舵機／姿態 `tlmIn`）尚未接，仍以全 0 版面送出。
- APID 數值待確認。
- 相機分塊酬載上限由相機組定。
