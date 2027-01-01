# LinkDriverCore — 載體中性無線鏈路驅動共用核心（純 C++ 程式庫，無 FPP 元件與 Base ID）
# 供 WifiDriver／WifiDriverSim（主鏈）與 BleDriver／BleDriverSim（備用）共用。
set(SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/LinkDriverCore.cpp"
)
register_fprime_module()

# 單元測試（真 F´ UT＋gtest）
set(UT_SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/test/LinkDriverCoreHostTest.cpp"
)
register_fprime_ut()
