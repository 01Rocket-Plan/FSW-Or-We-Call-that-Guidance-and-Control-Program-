register_fprime_module(
    AUTOCODER_INPUTS
        "${CMAKE_CURRENT_LIST_DIR}/instances.fpp"
        "${CMAKE_CURRENT_LIST_DIR}/system.fpp"
        "${CMAKE_CURRENT_LIST_DIR}/topology.fpp"
    SOURCES
        "${CMAKE_CURRENT_LIST_DIR}/UsMcuTopology.cpp"
    DEPENDS
        Fw_Logger
        Components_Gnss_GnssDriver
)

# M1：ESP32-S3 腳位表編譯期選 UsMcu（Components/MCU/Platform/Esp32S3Pins.hpp 的 Board 別名）
target_compile_definitions(${FPRIME_CURRENT_MODULE} PUBLIC MCU_ESP32S3_STAGE_US=1)
