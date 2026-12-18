# UplinkAuth — Base ID 0x8300。解幀＋HMAC-SHA256＋防重放（UplinkAuthCore）＋白名單閘（whitelist/）＋冪等中止＋ACK（type=0x05）。
set(SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/UplinkAuth.fpp"
  "${CMAKE_CURRENT_LIST_DIR}/UplinkAuth.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/HmacSha256.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/UplinkAuthCore.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/UplinkPipelineCore.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/whitelist/WhitelistGate.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/whitelist/WhitelistSimTable.cpp"
)
set(MOD_DEPS
  RocketTypes
  Components_Wireless_Framer
  Components_Wireless_Ports
)
register_fprime_module()

# 單元測試（真 F´ UT＋gtest）
set(UT_SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/test/UplinkAuthHostTest.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/test/UplinkPipelineHostTest.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/whitelist/test/WhitelistHostTest.cpp"
)
register_fprime_ut()
