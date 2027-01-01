# DsBreakwireDriver — 下級單線開汲極斷線互鎖驅動（DsMcu GPIO21；SIL 用 SimDsBreakwireHal）
set(SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/DsBreakwireDriver.fpp"
  "${CMAKE_CURRENT_LIST_DIR}/DsBreakwireDriver.cpp"
)
set(MOD_DEPS RocketTypes Components_MCU_FlightMode_BreakwireDriver Components_Power_NvFlags Components_MCU_Platform)
register_fprime_module()
