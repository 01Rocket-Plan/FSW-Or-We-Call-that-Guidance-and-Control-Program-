# UplinkAuth

- 負責：無線組（上行解幀、認證與地面 ACK 重送）
- Base ID：`0x8300`（`docs/conventions.md` §5）
- 狀態：完整 F´ 外殼（`UplinkAuth.fpp`／`.hpp`／`.cpp`）＋解幀／驗證／冪等中止／ACK 管線（`UplinkPipelineCore`）＋HMAC-SHA256／防重放（`UplinkAuthCore`）＋白名單查表（`whitelist/`）
- DsMcu 接線：
  - `linkDriver.dataOut -> uplinkAuth.dataIn`（載體中性，預設 `LINK_PHY=WIFI`）
  - `flightMode.modeOut[2] -> uplinkAuth.modeIn`
  - `uplinkAuth.ackOut -> comQueue.comIn[1]`（`type = 0x05` ACK 走 P1 保證送達 FIFO，先於所有 P1 遙測；不動 Issue #87 凍結的 `comQueue.comIn[0]`）
- HMAC：**deny-by-default**。雲台已取消，原本的雲台 opcode `0x0200` 已從預設 HMAC 豁免表與 `WhitelistSimTable` 白名單移除。預設豁免表為空，**全部上行指令一律需要 HMAC**；沒有 HMAC 或 HMAC 錯誤的指令會被拒絕，不執行、不回 ACK。`0x0200` 即使帶正確 HMAC，也會被白名單當成未知 opcode 拒絕。通用的豁免表機制（C++ 介面）仍保留，但 UplinkAuth 元件不會加入任何豁免。
- Abort opcode：具名暫定常數 `kProvisionalAbortOpcode = 0x0001`（**待 Edward 定**），仍要 HMAC；首次執行後閂鎖，若 ACK 遺失由地面遞增 `cmdCounter` 重送，箭上冪等處理並回傳 `OK_ALREADY_ABORTED` ACK，同時維持嚴格單調防重放。
- 暫定 APID：上行 CMD `0x004`、下行 ACK `0x005`（待首席對照遙測字典確認）。
- 金鑰只經 `IAuthNvStore`（NVS／外部設定）載入、不入庫（見 `.gitignore` 的 `*.key`）；無金鑰時 fail-closed 並發 `MissingPsk` 事件。

```bash
./Components/Wireless/UplinkAuth/run_host_tests.sh            # HMAC + anti-replay + pipeline/ACK
# F´ UT（含白名單與管線 gtest）：
# tools/verify/fprime_verify.sh --ut Components/Wireless/UplinkAuth
```
