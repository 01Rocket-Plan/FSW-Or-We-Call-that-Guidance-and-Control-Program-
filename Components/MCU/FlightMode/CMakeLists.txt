# FlightMode — 飛行模式狀態機（邏輯照 SSS flight_mode.py）
set(SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/FlightMode.fpp"
  "${CMAKE_CURRENT_LIST_DIR}/FlightMode.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/FlightModeCore.cpp"
)
set(MOD_DEPS RocketTypes Components_Power_NvFlags Components_Wireless_UmbilicalLink Components_MCU_Platform)
register_fprime_module()

# 上級分離斷線偵測驅動（GPIO21／SIL 模擬來源）
add_fprime_subdirectory("${CMAKE_CURRENT_LIST_DIR}/BreakwireDriver")
add_fprime_subdirectory("${CMAKE_CURRENT_LIST_DIR}/DsBreakwireDriver")
