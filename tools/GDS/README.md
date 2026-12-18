# tools/GDS — LinkLossView（地面缺口／LOS 顯示）

對齊：`wireless-link-v0.1.md` §10／§12.6（**勘誤 v0.1a 未改 §10**）。

純觀察地面工具核心：依解幀後下行事件流統計每 APID 的 `seq` 缺口與來源 LOS。
**不發送上行、不處理金鑰、不寫回飛控。**

## 行為
1. 以 `seq` + `bootCount` 偵測缺口；U32 無號前進（含 wrap）計入 `gap_count`。
2. 超過可配置 `lossOfSignal_s`（預設 3 s，嚴格 `>`）未收合法幀 → `los=true`。
3. `bootCount` 變化 → 重置該來源 seq 追蹤，避免跨重啟誤報。
4. 亂序／明顯回退不計缺口。

## 測試
```bash
./tools/GDS/run_host_tests.sh
```

落地形式（F´ GDS 外掛 vs 獨立小工具）與首席確認；不挡箭上 PR。

---

## uplink_abort_client.py（地面端簽章上行＋中止 ACK 重送）

與箭上 `FramerCore`／`UplinkAuthCore`／`UplinkPacketCodec` 逐位元組相容的 UDP 上行客戶端：

- 以注入或本機十六進位金鑰檔（`docs/key-handling.md`，不入庫）計算 HMAC-SHA256 並組 `type = 0x04` 空中幀。
- 每次重送遞增單調 `cmdCounter`，維持箭上防重放安全；收到匹配的 `type = 0x05` ACK（`OK` 或冪等重送後的 `OK_ALREADY_ABORTED`）即完成，逾時達 `max_attempts` 則回報失敗。

```bash
python3 -m pytest -v tools/GDS/test/test_uplink_abort_client.py
```
