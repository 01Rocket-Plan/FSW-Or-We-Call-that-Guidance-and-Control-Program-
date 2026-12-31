# BreakwireDriver — 上級單線開汲極斷線互鎖驅動與協議核心（UsMcu GPIO21；SIL 用 SimBreakwireHal）
set(SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/BreakwireDriver.fpp"
  "${CMAKE_CURRENT_LIST_DIR}/BreakwireDriver.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/BreakwireInterlockCore.cpp"
)
set(MOD_DEPS RocketTypes)
register_fprime_module()
