// ICamLink：相機板（XIAO ESP32S3）與該級飛控之間的抽象位元組鏈路（實體層為 I2C）
// 規則：純介面、無實體層實作。腳位與位址依 docs/hardware/PINMAP.md（main fad283e）與公開腳位表選定。
// 本鏈路只傳小型中繼資料（指令、狀態與幀數）或縮圖；完整 JPEG 錄在相機板本機 microSD。縮圖訊息尚未定義。
#ifndef COMPONENTS_CAMERA_DSCAM_ICAMLINK_HPP
#define COMPONENTS_CAMERA_DSCAM_ICAMLINK_HPP

#include <cstdint>

namespace Components {

class ICamLink {
 public:
  virtual ~ICamLink() = default;
  // 非阻塞送出；回傳真實送出的位元組數（可能 < len）。
  virtual uint32_t send(const uint8_t* buf, uint32_t len) = 0;
  // 非阻塞接收；回傳實際讀到的位元組數（0 表示目前無資料）。
  virtual uint32_t recv(uint8_t* buf, uint32_t cap) = 0;
};

// CamLink I2C 連線參數。
// 腳位與位址是依規格書／公開腳位表選定的值，未經硬體實測（實測待 HIL）。
//
// 相機側（XIAO ESP32S3 Sense，上下級相同）：
//   SDA = D4 = GPIO5，SCL = D5 = GPIO6（Seeed 預設 I2C 腳；PINMAP §7 建議考慮的腳）。
//   不衝突的依據（Seeed Studio Wiki，XIAO ESP32S3 腳位表與 Sense 相機／SD 說明）：
//   - Sense 相機佔用 GPIO10～18、38、39、40、47、48（SCCB 為 GPIO39／40，不佔 D4／D5）
//   - Sense SD 卡槽佔用 GPIO21（CS）、GPIO7（SCK）、GPIO8（MISO）、GPIO9（MOSI）
//   - Sense 數位麥克風佔用 GPIO41、GPIO42
//   - GPIO5、GPIO6 不是 ESP32-S3 strapping 腳（GPIO0、3、45、46），也不是 USB（19、20）或 UART0（43、44）
// 飛控側（DsMcu 與 UsMcu 相同）：SDA = GPIO8，SCL = GPIO9（PINMAP §3、§4、§7）。
//
// 7-bit 位址 0x2A：相機是 I2C 從機。上下級相機各自在該級 MCU 的 I2C0 上，是兩條分開的匯流排，
// 所以兩台可以用同一個位址。0x2A 避開：
//   - 同一條匯流排上的裝置：DsMcu 的 ICM-20948 0x69、BME680 0x77；UsMcu 的 MPU6050 0x68（PINMAP §3、§4）
//   - 這些感測器的另一個可選位址：0x68／0x69、0x76／0x77
//   - NXP UM10204 Table 4 的保留位址：0x00～0x07、0x78～0x7F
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

}  // namespace Components
#endif
