# WifiDriverSim（WiFi 傳輸 Sim）

- Base ID：`0x8980`（＝`WifiDriver` `0x8900` + 0x80）
- 埠集合與 `WifiDriver`／`RfDriverSim` 相同，作為 `DsMcu` 預設（`LINK_PHY=WIFI`）的 `linkDriver` 實例。
- 內含 `RfDriverCore`＋`WifiLinkCore`＋`WifiHalSim`；不得讀取任何 truth／飛行狀態。
- SIM 憑證僅使用明顯假值（`SIM-WIFI-SSID`／`sim-wifi-pass-fake`）。
- 上行暫存對齊 512 B；支援靜態 IP、UDP 埠與非阻塞重連退避參數。
