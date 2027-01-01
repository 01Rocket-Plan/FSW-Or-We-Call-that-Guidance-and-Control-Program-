# BreakwireDriver — 上級分離斷線偵測驅動（UsMcu GPIO21；SIL 用 SimBreakwireHal）
set(SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/BreakwireDriver.fpp"
  "${CMAKE_CURRENT_LIST_DIR}/BreakwireDriver.cpp"
)
set(MOD_DEPS RocketTypes)
register_fprime_module()
