# WifiDriverSim — WiFi 傳輸 Sim，Base ID 0x8980（＝0x8900+0x80）。
# 埠集合與 WifiDriver／RfDriverSim 相同，供 DsMcu（LINK_PHY=WIFI，預設）與主機測試使用。
set(SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/WifiDriverSim.fpp"
  "${CMAKE_CURRENT_LIST_DIR}/WifiHalSim.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/WifiDriverSim.cpp"
)
set(MOD_DEPS RocketTypes Components_Wireless_Ports Components_Wireless_WifiDriver)
register_fprime_module()
