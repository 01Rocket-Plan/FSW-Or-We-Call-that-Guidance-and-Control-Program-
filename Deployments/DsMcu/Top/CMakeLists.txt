# DsMcu Top — 鏈路驅動由 LINK_PHY=WIFI|BLE 在建置時選擇（預設 WIFI；LoRa 已全面棄用並移除）
# 備用 MCU（STM32WB55 等無 WiFi 目標）預設 TARGET_SUPPORTS_WIFI=OFF，選 WIFI 時明確建置失敗。
if(NOT DEFINED TARGET_SUPPORTS_WIFI)
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "stm32|STM32|cortex-m|Cortex-M"
       OR (DEFINED TARGET_MCU AND TARGET_MCU MATCHES "STM32|stm32"))
        set(TARGET_SUPPORTS_WIFI OFF CACHE BOOL "Whether target hardware supports WiFi")
    else()
        set(TARGET_SUPPORTS_WIFI ON CACHE BOOL "Whether target hardware supports WiFi")
    endif()
endif()

set(LINK_PHY "WIFI" CACHE STRING "Wireless link PHY: WIFI|BLE (default: WIFI)")
set_property(CACHE LINK_PHY PROPERTY STRINGS WIFI BLE)

if(LINK_PHY STREQUAL "WIFI")
    if(NOT TARGET_SUPPORTS_WIFI)
        message(FATAL_ERROR
            "LINK_PHY=WIFI 不支援此目標（TARGET_SUPPORTS_WIFI=OFF，例如無 WiFi 之備用 MCU）。"
            "請在支援 WiFi 的目標上建置（LoRa 已全面棄用並移除）。")
    endif()
    set(LINK_DRIVER_TYPE "WifiDriverSim")
    set(LINK_DRIVER_BASE_ID "0x8980")
    set(LINK_DRIVER_DEP "Components_Wireless_WifiDriverSim")
elseif(LINK_PHY STREQUAL "LORA")
    message(FATAL_ERROR
        "LINK_PHY=LORA 已全面棄用並移除（LoRa 驅動已刪除）。"
        "請改用 -DLINK_PHY=WIFI（預設）；日後長距離鏈路將評估 BLE 或 nRF。")
elseif(LINK_PHY STREQUAL "BLE")
    message(FATAL_ERROR
        "LINK_PHY=BLE 尚未支援：BleDriverSim 尚無 F´ 外殼。"
        "請改用 -DLINK_PHY=WIFI（預設）。")
else()
    message(FATAL_ERROR "未知的 LINK_PHY=${LINK_PHY}，請使用 WIFI（預設）或 BLE。")
endif()

configure_file(
    "${CMAKE_CURRENT_LIST_DIR}/link_driver_instance.fpp.in"
    "${CMAKE_CURRENT_BINARY_DIR}/link_driver_instance.fpp"
    @ONLY
)

register_fprime_module(
    AUTOCODER_INPUTS
        "${CMAKE_CURRENT_LIST_DIR}/instances.fpp"
        "${CMAKE_CURRENT_BINARY_DIR}/link_driver_instance.fpp"
        "${CMAKE_CURRENT_LIST_DIR}/system.fpp"
        "${CMAKE_CURRENT_LIST_DIR}/topology.fpp"
    SOURCES
        "${CMAKE_CURRENT_LIST_DIR}/DsMcuTopology.cpp"
    DEPENDS
        Fw_Logger
        ${LINK_DRIVER_DEP}
        Components_Wireless_UplinkAuth
        Components_Gnss_GnssDriver
        Components_Wireless_UmbilicalLink
)

# M1：ESP32-S3 腳位表編譯期選 DsMcu（Components/MCU/Platform/Esp32S3Pins.hpp 的 Board 別名）
target_compile_definitions(${FPRIME_CURRENT_MODULE} PUBLIC MCU_ESP32S3_STAGE_DS=1)
