# LinkDriverCore（載體中性鏈路驅動共用核心）

- 定位：純 C++ 共用狀態機與收發排程核心（無 FPP 元件、無 Base ID），供 `WifiDriver`／`WifiDriverSim`（主鏈）與 `BleDriver`／`BleDriverSim`（備用）共用。
- 來源：從已全面棄用並移除的 `RfDriver`（`0x8400`）／`RfDriverSim`（`0x8480`）拆出共用部分，刪除所有 LoRa 專屬程式碼（空中時間公式與佔空比預算）。Base ID `0x8400` 與 `0x8480` 已於 `docs/conventions.md` 標記為退役且不再重用。

## 職責與介面

- **啟動握手狀態機**：`OFF → INIT → SELFTEST → READY／FAULT`，各階段逾時與連續 TX 逾時上限由 `LinkParams` 控制；不 sleep、不自行讀取系統時鐘，時間 `now_s` 由呼叫端傳入。
- **傳輸層介面**：
  - `ILinkBus`：`init()`、`selftestLoopback()`、`ready()`、`writeFrame()`、`readBytes()`。
  - `ILinkTxDoneSource`（選用）：非同步傳輸層回報完成（`takeTxDone()`）或中途放棄（`takeTxAborted()`），逾時時由核心呼叫 `abortTx()` 清掉殘留半幀。未接來源時，`writeFrame()` 成功後下一拍視為送完。
  - `ILinkSink`：狀態切換、事件（`LinkEvent`）、上行資料（`onUplink()`）與 `comStatus` 忙碌／就緒回報。
  - `ILinkTxQueue`：每拍取出待送幀（單幀緩衝上限 `kMaxFrameBytes = 512 B`，上行接收暫存同步對齊 512 B）。

## 自測

```bash
bash Components/Wireless/LinkDriverCore/run_host_tests.sh
CXXFLAGS="-fsanitize=address,undefined -g" bash Components/Wireless/LinkDriverCore/run_host_tests.sh
bash tools/verify/fprime_verify.sh --ut --run 3
```
