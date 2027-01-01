# UmbilicalLink

- 負責：無線組（Edward）— Issue #24
- 部署：`DsMcu`（臍帶在下級箭尾）
- Base ID：`0x8500`
- 範圍：有線臍帶 UART **雙向**，10 Hz
  - 箭 → 架：RocketStatus（模式、BIT、ready、電池電壓）
  - 架 → 箭：PadToRocket（架狀態、倒數、點火／推力確認／夾持已鬆、架有沒有收到箭）
- 方案 A：鬆夾持由架決定，箭用 ready 否決；架 → 箭 只是狀態回報，經 `padStatusOut` 給 FlightMode 參考
- 起飛後臍帶拔脫是預期行為：寫入失敗、收不到架狀態只計數，不報錯、不影響飛行
- 設計見 `../PadLink/README.md`

## 上級斷線點火互鎖（`usGoIn`／`setUsInterlockGo`）
- 新增輸入埠 `usGoIn: RocketTypes.UsInterlockPort` 與參數 `usGoMaxAge_s`（預設 `0.5 s`）。
- 新增參數 `requireUsInterlock`（預設 `false`）。`computeReady()` 的規則：
  - `requireUsInterlock = false` 且從未呼叫 `setUsInterlockGo()` → 沿用原本的 ready 判斷（不套互鎖門檻）。
  - 一旦呼叫過 `setUsInterlockGo()` → 檢查結論：`go == false`（上級斷電／當機／NO-GO／架上斷線／短路），或結論超過 `usGoMaxAge_s` 未更新 → `RocketStatus.ready = false`。
  - `requireUsInterlock = true` → 從未收到結論也視為 NO-GO（fail-safe）。
  - ready 為 false 時 PadMcu 拒絕 ARM 或中止倒數（PadMcu 邏輯不需修改）。
- **外殼接上 `usGoIn` 時，請把 `requireUsInterlock` 設為 `true`**；維持 `false` 時，外殼若沒送結論，互鎖不會擋住發射。
- 修改範圍只有上述埠、參數、`setUsInterlockGo()` 與 `computeReady()` 的三行門檻；BIT、模式判斷與送幀邏輯不變。
- **生效條件**：`UmbilicalLink` F´ 外殼已放進 DsMcu 拓樸，`usGoIn_handler` 會把收到的結論傳給 `setUsInterlockGo()`。目前 `dsBreakwire.usGoOut → umbilicalLink.usGoIn` 尚未接線（無線組 Viktor 負責），點火聯鎖不生效。接線時須把 `requireUsInterlock` 設為 `true`。

## F´ 外殼與 DsMcu 拓樸接入（#37-3）
- 已實作 `UmbilicalLink.hpp`／`UmbilicalLink.cpp`（零堆積配置、繼承 `UmbilicalLinkComponentBase` 與 `PadLink::IUmbilicalUart`），並在 `Deployments/DsMcu` 實例化為 `umbilicalLink`（Base ID `0x8500`）。
- **已接線（`DsMcu`）**：
  - `rg100Hz.RateGroupMemberOut[5] -> umbilicalLink.schedIn`（內部依 `period_s` 預設 `0.1 s` 節流為 10 Hz）
  - `flightMode.modeOut[4] -> umbilicalLink.modeIn`（`modeOut[3]` 已接 `dsBreakwire.modeIn`）
  - 標準時間／參數／遙測／事件／指令連線由拓樸樣板自動接入
- **刻意未接線與安全語意（fail-safe）**：
  - `umbilicalLink.padStatusOut -> flightMode.padStatusIn`（FM-03）：本 PR 只留註解 TODO。接進 FlightMode 輸入，另開 PR，須 Edward 明確同意並本人合併。目前 `flightMode.padStatusIn` 未接，FlightMode 維持原本的預設值。
  - `usGoIn`：外殼已實作 `usGoIn_handler`，並會載入 `usGoMaxAge_s` 參數；`DsMcu` 拓樸尚未接上 `dsBreakwire.usGoOut -> umbilicalLink.usGoIn`。
  - `bitIn`：BIT 彙整來源尚未接線；未收到 BIT 時 `computeReady()` 恆回傳 `false`，不會使點火條件比現況更寬鬆。
  - `uartOut`／`uartIn`：依 `docs/hardware/PINMAP.md`，DsMcu 臍帶 UART2（GPIO47／48）標為預留 TBD、延後處理；未接 UART 時寫入回傳 `0`（僅計 `WriteFailures`、不報錯），`padLinkOk` 恆為 `false`。本 PR 沒有接任何線到 FlightMode 的輸入，不改變現有飛行模式行為。
- 接上 `dsBreakwire.usGoOut -> umbilicalLink.usGoIn` 時，外殼要把 `UmbilicalLinkParams` 的 `requireUsInterlock` 設成 `true`；目前此線未接，`requireUsInterlock` 維持預設 `false`。
