# UplinkAuth 組內實作說明（HMAC＋防重放）

> 本檔不含任何金鑰、salt 或真實測試向量。  
> 飛行 PSK **只**經外部設定／NVS 介面（`IAuthNvStore::readPsk`）載入，程式內無真實金鑰。  
> Host 測試 PSK 為**明顯假值**（`FAKE_TEST_PSK_DO_NOT_USE_IN_FLIGHT!!`），經假 NVS 注入。

## 待 Edward 定（provisional）

1. **`kProvisionalAbortOpcode`**（目前 `0x0001`）：具名常數；**非** HMAC 豁免，預設仍要 HMAC。**待 Edward 定**。
2. 通用豁免表介面仍保留，可用 `setHmacExemptTable`／`addExempt` 調整；預設為空，UplinkAuth 元件不會設定任何豁免。未知 opcode **永遠**要 HMAC（deny-by-default）。

## HMAC 政策（deny-by-default）

- 預設：**所有** opcode 都要 HMAC。雲台已取消，原本的 `0x0200` 已從預設豁免表與 `WhitelistSimTable` 白名單移除。
- 預設豁免表為空。只有透過 C++ 介面另外設定的豁免表，才可能讓其中的 opcode 跳過 HMAC。
- **HMAC 豁免 ≠ 白名單放行**：即使另外設定了豁免，仍必須通過下游 **§8 白名單**與**參數範圍檢查**；本層只決定是否驗 tag。

## 處理順序

1. 幀 CRC、來源／目標 — 上游負責。
2. `cmdCounter == 0xFFFFFFFF` → `CounterInvalid`（兩條路徑都適用）。
3. 依 opcode 分兩條路徑，**兩個計數器互不影響**（PR #13 Edward 審查意見）：
   - **需簽名（預設全部）**：`cmdCounter` 嚴格大於 `lastCmdCounter` → 驗 HMAC → Persist 至 NVS **之後**才 `onForward`；NVS 失敗 → `StoreFail`、不 forward。只有驗過簽名的指令會推進這個計數器。
   - **HMAC 豁免（預設無；僅在另外設定豁免表時使用）**：用**獨立**的 `lastExemptCounter`，只擋重送／亂序；只放 RAM、不寫 NVS、開機歸 0。免簽名封包任何人都能偽造，所以它不能碰簽名計數器，否則一包帶超大計數的未簽名封包就能讓之後的中止指令全部被當成重放（鎖死）。
4. §8 白名單／參數範圍在本 Core 之外（下游）。

## MAC 輸入（大端）

```
authTag = HMAC-SHA256(
  psk,
  domainTag || vehicleId_u8 || cmdCounter_be32 || opcode_be16 || argLen_be16 || args
)
```

`domainTag` = `"01RP-UPL-v1"`。標籤 32 bytes；常數時間比較。

## 測試金鑰政策

- 僅假常數經 NVS 假實作載入；不得提交 `*.key`／`secrets*`／真實向量。
