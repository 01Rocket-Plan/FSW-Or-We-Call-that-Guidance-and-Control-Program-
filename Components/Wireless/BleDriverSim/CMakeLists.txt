# BleDriverSim — 藍牙備用傳輸（BLE）Sim，Base ID 0x8880（＝0x8800+0x80）。
# 埠集合與 BleDriver／WifiDriver 相同，不宣告硬體型號／角色。
# 目前先提供 FPP 元件與可測的 BleHalSim（IBleHal 模擬）；F´ 外殼（繼承 BleDriverSimComponentBase、
# 內含 LinkDriverCore＋BleLinkCore＋BleHalSim）尚未實作，待決定上 SIL 拓樸時再補。
set(SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/BleDriverSim.fpp"
  "${CMAKE_CURRENT_LIST_DIR}/BleHalSim.cpp"
)
set(MOD_DEPS RocketTypes Components_Wireless_Ports Components_Wireless_BleDriver)
register_fprime_module()
