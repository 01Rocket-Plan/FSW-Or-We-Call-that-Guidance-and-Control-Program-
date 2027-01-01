# UplinkAuth — WhitelistGate（查表閘）

對齊：`wireless-link-v0.1.md` §8／§12.5，以及 **勘誤 v0.1a**。目前政策取代舊勘誤中的雲台豁免：雲台已取消，預設全部指令一律需要 HMAC。

## 目的
以可設定表執行 `opcode × mode × vehicle` 查表與參數範圍檢查，輸出
`ALLOW / DENY / AUTH_REQUIRED`。表內容屬 MCU／FlightMode；本模組不發明政策、
不修改 FlightMode 狀態機。

- **不實作 HMAC**、不讀金鑰（HMAC／防重放見組內另案＋勘誤 §6）。
- **Deny-by-default**：未知 opcode → DENY。
- 參數長度與（可選）範圍檢查；失敗 → DENY。
- 雲台已取消：`0x0200` 已從預設 HMAC 豁免表與 `WhitelistSimTable` 移除。
  `WhitelistSimTable` 剩下 4 列（參數、測試、認證示範、中止），全部需要 HMAC，
  沒有任何 `hmacExempt` 列。`0x0200` 無論是否已驗證，都會以未知 opcode 拒絕。
- 整合時由 HMAC 管線對驗證通過的指令設 `authVerified=true`。
- 預設所有列需 `authVerified` 才 ALLOW；否則 `AUTH_REQUIRED` 且不轉發。
  通用介面仍保留 `hmacExempt` 欄位，供另外設定的白名單表使用；預設表不使用它。

## 飛行模式（2026-11-10，issue #37-2）
`CmdView.mode` 直接用 `RocketTypes.FlightModeId`（FPP 自動碼，18 個值，對齊 SSS）。白名單列的 `modeMask` 只分兩類：
`ModeClass::PAD`（PAD_IDLE／ARMED／HANGFIRE）與 `ModeClass::AFTER_LIFTOFF`（其他），由 `modeClassOf()` 映射。
`US_WAIT`（上級分離前等待）涵蓋墊上與 DS 推進／滑翔，上級無法自行分辨，故歸 `AFTER_LIFTOFF`（fail-safe）。

## 路徑
`Components/Wireless/UplinkAuth/whitelist/`

## 測試
```bash
tools/verify/fprime_verify.sh --ut Components/Wireless/UplinkAuth   # 需要 RocketTypes 自動碼，改用真 F´ UT
```
