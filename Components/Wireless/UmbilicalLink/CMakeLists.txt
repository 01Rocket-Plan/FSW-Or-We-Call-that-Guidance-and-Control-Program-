# UmbilicalLink — Base ID 0x8500（DsMcu，#37-3）。Core host-testable，外殼零堆積配置。
set(SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/UmbilicalLink.fpp"
  "${CMAKE_CURRENT_LIST_DIR}/UmbilicalLinkCore.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/UmbilicalLink.cpp"
)
set(MOD_DEPS Fw_Logger RocketTypes Components_Wireless_PadLink)
register_fprime_module()

set(UT_SOURCE_FILES "${CMAKE_CURRENT_LIST_DIR}/test/UmbilicalLinkShellTest.cpp")
set(UT_MOD_DEPS Components_Wireless_UmbilicalLink)
register_fprime_ut()
