# WifiDriver — WiFi 近距離備用傳輸，Base ID 0x8900。Sim 為 WifiDriverSim 0x8980。
# 埠集合與 BleDriver（0x8800）相同，共用 LinkDriverCore。
# 硬體型號：ESP32_INTERNAL_WIFI（預設，初代 ESP32）或 UNSUPPORTED（無 WiFi 的 MCU，init 失敗）。
# IWifiHal 後端由平台實作：ESP-IDF esp_wifi + lwIP UDP。
# DsMcu SIL 使用 WifiDriverSim（LINK_PHY=WIFI，預設）；真機部署選用本元件。
set(SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/WifiDriver.fpp"
  "${CMAKE_CURRENT_LIST_DIR}/WifiLinkCore.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/WifiDriver.cpp"
)
set(MOD_DEPS RocketTypes Components_Wireless_Ports Components_Wireless_LinkDriverCore)
register_fprime_module()

# 單元測試（真 F´ UT＋gtest）；-DHOST_TEST_MAIN 版本見 run_host_tests.sh
set(UT_SOURCE_FILES "${CMAKE_CURRENT_LIST_DIR}/test/WifiDriverHostTest.cpp")
set(UT_MOD_DEPS Components_Wireless_WifiDriverSim Components_Wireless_Framer)
register_fprime_ut()
