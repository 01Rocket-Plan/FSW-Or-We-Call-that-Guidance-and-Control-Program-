# BleDriver — 藍牙備用傳輸（BLE），Base ID 0x8800。Sim 為 BleDriverSim 0x8880。
# 埠集合與 WifiDriver（0x8900，WiFi 主鏈）相同，共用 LinkDriverCore。
# 硬體型號：ESP32_INTERNAL_BLE（預設，初代 ESP32／BLE 4.2）或 STM32WB55CGU6_INTERNAL_BLE（BLE 5.4）。
# IBleHal 後端由平台實作：ESP-IDF NimBLE／Bluedroid，或 STM32_WPAN。
# 目前不放進任何部署拓樸（主鏈為 WiFi）；選用時透過 LINK_PHY=BLE（待補 BleDriverSim 外殼）或部署實例切換。
set(SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/BleDriver.fpp"
  "${CMAKE_CURRENT_LIST_DIR}/BleLinkCore.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/BleDriver.cpp"
)
set(MOD_DEPS RocketTypes Components_Wireless_Ports Components_Wireless_LinkDriverCore)
register_fprime_module()

# 單元測試（真 F´ UT＋gtest）；-DHOST_TEST_MAIN 版本見 run_host_tests.sh
set(UT_SOURCE_FILES "${CMAKE_CURRENT_LIST_DIR}/test/BleDriverHostTest.cpp")
set(UT_MOD_DEPS Components_Wireless_BleDriverSim Components_Wireless_Framer)
register_fprime_ut()
