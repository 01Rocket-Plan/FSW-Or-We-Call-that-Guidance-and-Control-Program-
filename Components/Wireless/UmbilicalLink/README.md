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
- `UmbilicalLinkCore::computeReady()` 採 **fail-safe**：未收到上級結論、`go == false`（上級斷電／當機／NO-GO／架上斷線／短路），或結論超過 `usGoMaxAge_s` 未更新時，一律回報 `RocketStatus.ready = false`，使 PadMcu 拒絕 ARM 或中止倒數（PadMcu 邏輯不需修改）。
- 修改範圍只有上述埠、參數、`setUsInterlockGo()` 與 `computeReady()` 的三行門檻；BIT、模式判斷與送幀邏輯不變。
- **生效條件**：`UmbilicalLink` F´ 外殼尚未完成。外殼放進 DsMcu 拓樸並把 `dsBreakwire.usGoOut → umbilicalLink.usGoIn` 接上（無線組 Viktor 負責）之前，點火聯鎖不生效。外殼須每拍呼叫 `setUsInterlockGo()`；因為從未收到結論時 ready 一律 false，外殼沒送結論時會擋住發射（fail-safe）。
