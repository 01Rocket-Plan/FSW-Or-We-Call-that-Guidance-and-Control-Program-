struct CamI2cConfig {
  uint32_t clockHz = 400000;  // 預設 400 kHz，可調
  // 相機側（XIAO ESP32S3）腳位
  static constexpr uint8_t kXiaoPinSda = 5;  // D4
  static constexpr uint8_t kXiaoPinScl = 6;  // D5
  // 飛控側（DsMcu／UsMcu）腳位，僅記錄；本結構的 pinSda／pinScl 預設是相機側
  static constexpr uint8_t kFcPinSda = 8;
  static constexpr uint8_t kFcPinScl = 9;
  // 相機（從機）7-bit 位址
  static constexpr uint8_t kAddr7 = 0x2A;
  uint8_t pinSda = kXiaoPinSda;
  uint8_t pinScl = kXiaoPinScl;
  uint8_t addr7 = kAddr7;
};
