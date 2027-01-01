// CamLinkI2cPinsTest：驗證 CamLink I2C 腳位與位址常數（docs/hardware/PINMAP.md）。
// 這些是依規格書／公開腳位表選定的值，未經硬體實測（實測待 HIL）。
#include "Components/Camera/DsCam/ICamLink.hpp"
#include <gtest/gtest.h>

using Components::CamI2cConfig;

TEST(CamLinkI2cPins, XiaoSidePins) {
  EXPECT_EQ(+CamI2cConfig::kXiaoPinSda, 5);  // XIAO D4
  EXPECT_EQ(+CamI2cConfig::kXiaoPinScl, 6);  // XIAO D5
  EXPECT_NE(+CamI2cConfig::kXiaoPinSda, +CamI2cConfig::kXiaoPinScl);
}

TEST(CamLinkI2cPins, XiaoSideAvoidsSenseCameraSdMic) {
  // Sense 相機：GPIO10～18、38、39、40、47、48；SD：GPIO21、7、8、9；麥克風：GPIO41、42
  const int used[] = {7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 21, 38, 39, 40, 41, 42, 47, 48};
  for (int p : used) {
    EXPECT_NE(+CamI2cConfig::kXiaoPinSda, p);
    EXPECT_NE(+CamI2cConfig::kXiaoPinScl, p);
  }
  // ESP32-S3 strapping（0、3、45、46）、USB（19、20）、UART0（43、44）
  const int reserved[] = {0, 3, 19, 20, 43, 44, 45, 46};
  for (int p : reserved) {
    EXPECT_NE(+CamI2cConfig::kXiaoPinSda, p);
    EXPECT_NE(+CamI2cConfig::kXiaoPinScl, p);
  }
}

TEST(CamLinkI2cPins, FlightControllerSidePins) {
  EXPECT_EQ(+CamI2cConfig::kFcPinSda, 8);
  EXPECT_EQ(+CamI2cConfig::kFcPinScl, 9);
}

TEST(CamLinkI2cPins, AddressNotReservedOrUsedOnBus) {
  const int a = CamI2cConfig::kAddr7;
  EXPECT_EQ(a, 0x2A);
  EXPECT_GT(a, 0x07);  // UM10204 Table 4：0x00～0x07 保留
  EXPECT_LT(a, 0x78);  // UM10204 Table 4：0x78～0x7F 保留
  // 同一條匯流排上的裝置與可選位址：MPU6050／ICM-20948 0x68、0x69；BME680 0x76、0x77
  for (int other : {0x68, 0x69, 0x76, 0x77}) {
    EXPECT_NE(a, other);
  }
}

TEST(CamLinkI2cPins, ConfigDefaults) {
  CamI2cConfig c;
  EXPECT_EQ(c.pinSda, +CamI2cConfig::kXiaoPinSda);
  EXPECT_EQ(c.pinScl, +CamI2cConfig::kXiaoPinScl);
  EXPECT_EQ(c.addr7, +CamI2cConfig::kAddr7);
  EXPECT_EQ(c.clockHz, 400000u);
}
