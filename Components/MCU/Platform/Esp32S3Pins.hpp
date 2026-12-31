// ======================================================================
// \title  Esp32S3Pins.hpp
// \author MCU 組（唐德遠）
// \brief  ESP32-S3-WROOM-1-N8R8 平台腳位表（M1）：DsMcu／UsMcu 的腳位集中在這一個檔。
//         各組驅動引用這裡的具名常數，不要自己寫 GPIO 數字。
//
//   依據：docs/hardware/PINMAP.md（main fad283e，PR #93）§2～§4。數值照抄，不在這裡改。
//   純 C++14、header-only、不含 ESP-IDF／F´，主機也能編。
//
//   用法：
//     - 指定某一級：Mcu::Esp32S3::Ds::kI2cSda、Mcu::Esp32S3::Us::kSdCs …
//     - 編譯期選級：在 include 之前 #define MCU_ESP32S3_STAGE_DS 或 MCU_ESP32S3_STAGE_US
//       （DsMcu／UsMcu 部署的 CMakeLists 已各自定義），之後用 Mcu::Esp32S3::Board::kI2cSda。
//       兩個都沒定義時 Board 不存在（共用元件庫只用不分級的名稱或明確寫 Ds::／Us::）。
//     - 表上沒有的功能（例如上級沒有尾翼）常數值為 kNoPin（-1），hasPin() 可查。
//
//   編譯期檢查（static_assert）：同一級內腳位不重複、不用禁用腳
//   （strapping 0／3／45／46、flash／PSRAM 26～37、USB 19／20、UART0 主控台 43／44、
//   ESP32-S3 沒有的 22～25）、電池 ADC 只用 ADC1。
// ======================================================================
#ifndef COMPONENTS_MCU_PLATFORM_ESP32S3PINS_HPP
#define COMPONENTS_MCU_PLATFORM_ESP32S3PINS_HPP

#include <cstdint>

#if defined(MCU_ESP32S3_STAGE_DS) && defined(MCU_ESP32S3_STAGE_US)
#error "Esp32S3Pins：MCU_ESP32S3_STAGE_DS 與 MCU_ESP32S3_STAGE_US 只能定義一個"
#endif

namespace Mcu {
namespace Esp32S3 {

//! 這一級沒有這個功能
constexpr int8_t kNoPin = -1;
constexpr bool hasPin(int8_t gpio) { return gpio != kNoPin; }

enum class Stage : uint8_t { DS = 0, US = 1 };

// ----------------------------------------------------------------------
// ESP32-S3-WROOM-1-N8R8 腳位限制（PINMAP §2）
// ----------------------------------------------------------------------
namespace Limits {

constexpr bool isStrapping(int8_t g) { return g == 0 || g == 3 || g == 45 || g == 46; }
//! 模組內建 flash／PSRAM（26～32）、八線 PSRAM（33、34 未引出；35～37 N8R8 八線 PSRAM）
constexpr bool isFlashOrPsram(int8_t g) { return g >= 26 && g <= 37; }
constexpr bool isUsb(int8_t g) { return g == 19 || g == 20; }
constexpr bool isConsoleUart0(int8_t g) { return g == 43 || g == 44; }
//! ESP32-S3 存在的 GPIO：0～21、26～48（沒有 22～25）
constexpr bool exists(int8_t g) { return (g >= 0 && g <= 21) || (g >= 26 && g <= 48); }
//! JTAG（39～42）：可用，但 PINMAP 優先保留給除錯；本表只列為備用
constexpr bool isJtag(int8_t g) { return g >= 39 && g <= 42; }
//! ADC1：GPIO1～10
constexpr bool isAdc1(int8_t g) { return g >= 1 && g <= 10; }

//! 不可用於飛行 I/O 的腳
constexpr bool isForbidden(int8_t g) {
  return !exists(g) || isStrapping(g) || isFlashOrPsram(g) || isUsb(g) || isConsoleUart0(g);
}

}  // namespace Limits

// ----------------------------------------------------------------------
// 保留腳（兩級相同，PINMAP §3、§4）
// ----------------------------------------------------------------------
constexpr int8_t kConsoleUart0Tx = 43;
constexpr int8_t kConsoleUart0Rx = 44;
constexpr int8_t kUsbDm = 19;
constexpr int8_t kUsbDp = 20;

// ----------------------------------------------------------------------
// DsMcu（下級）PINMAP §3
// ----------------------------------------------------------------------
namespace Ds {

constexpr Stage kStage = Stage::DS;

// 尾翼 SG90 #1～#4：LEDC ch 0～3，timer 0，50 Hz
constexpr int8_t kTail1 = 4;
constexpr int8_t kTail2 = 5;
constexpr int8_t kTail3 = 6;
constexpr int8_t kTail4 = 7;
constexpr int8_t kTail[4] = {kTail1, kTail2, kTail3, kTail4};
constexpr uint8_t kTailLedcCh[4] = {0, 1, 2, 3};

// 分離 MG92B 左／右：LEDC ch 4／5
constexpr int8_t kSepLeft = 15;
constexpr int8_t kSepRight = 16;
constexpr int8_t kSep[2] = {kSepLeft, kSepRight};
constexpr uint8_t kSepLedcCh[2] = {4, 5};

constexpr uint8_t kServoLedcTimer = 0;
constexpr uint16_t kServoPwmHz = 50;

// I2C0：ICM-20948（0x69）、BME680（0x77）、CamLink（DsCam XIAO ESP32S3，位址 TBD）
constexpr int8_t kI2cSda = 8;
constexpr int8_t kI2cScl = 9;
constexpr uint8_t kI2cPort = 0;

// GNSS UART1
constexpr int8_t kGnssUartTx = 17;
constexpr int8_t kGnssUartRx = 18;
constexpr uint8_t kGnssUartPort = 1;

// 電池電壓 ADC1_CH9（分壓比 TBD，電源組）
constexpr int8_t kBattAdc = 10;
constexpr uint8_t kBattAdcUnit = 1;
constexpr uint8_t kBattAdcChannel = 9;

// 臍帶 UART2（預留，TBD，延後處理）
constexpr int8_t kUmbilicalUartTx = 47;
constexpr int8_t kUmbilicalUartRx = 48;
constexpr uint8_t kUmbilicalUartPort = 2;

// SD SPI2
constexpr int8_t kSdMosi = 11;
constexpr int8_t kSdSck = 12;
constexpr int8_t kSdMiso = 13;
constexpr int8_t kSdCs = 14;
constexpr uint8_t kSdSpiHost = 2;

// 這一級沒有的功能
constexpr int8_t kUsChute = kNoPin;  //!< 上級開傘 SG90（只在 UsMcu）
constexpr int8_t kDht22 = kNoPin;    //!< DHT22（只在 UsMcu）
constexpr int8_t kUsBreakwire = kNoPin;  //!< 上級分離斷線偵測（只在 UsMcu）

// 上下級斷線點火聯鎖：DsMcu GPIO21 ↔ UsMcu GPIO21 開汲極＋兩級共地，外部 10 kΩ 上拉到 3.3 V
constexpr int8_t kDsBreakwire = 21;

//! 已分配（含預留的臍帶）：重複與禁用腳檢查用
constexpr int8_t kAssigned[] = {kTail1,  kTail2,   kTail3,   kTail4,  kSepLeft, kSepRight,
                                kI2cSda, kI2cScl,  kGnssUartTx, kGnssUartRx, kBattAdc,
                                kUmbilicalUartTx, kUmbilicalUartRx, kSdMosi, kSdSck, kSdMiso, kSdCs,
                                kDsBreakwire};
//! 備用（未分配）
constexpr int8_t kSpare[] = {1, 2, 38, 39, 40, 41, 42};

}  // namespace Ds

// ----------------------------------------------------------------------
// UsMcu（上級）PINMAP §4
// ----------------------------------------------------------------------
namespace Us {

constexpr Stage kStage = Stage::US;

// 上級開傘 SG90：LEDC ch 0，timer 0，50 Hz（驅動元件尚未有）
constexpr int8_t kUsChute = 4;
constexpr uint8_t kUsChuteLedcCh = 0;
constexpr uint8_t kServoLedcTimer = 0;
constexpr uint16_t kServoPwmHz = 50;

// DHT22 資料線（RMT，單線）
constexpr int8_t kDht22 = 5;

// I2C0：MPU6050（0x68）、CamLink（UsCam XIAO ESP32S3，位址 TBD）
constexpr int8_t kI2cSda = 8;
constexpr int8_t kI2cScl = 9;
constexpr uint8_t kI2cPort = 0;

// SD SPI2（CS 與下級不同：下級 GPIO14，上級 GPIO10）
constexpr int8_t kSdMosi = 11;
constexpr int8_t kSdSck = 12;
constexpr int8_t kSdMiso = 13;
constexpr int8_t kSdCs = 10;
constexpr uint8_t kSdSpiHost = 2;

// 電池電壓 ADC1_CH0（分壓比 TBD）
constexpr int8_t kBattAdc = 1;
constexpr uint8_t kBattAdcUnit = 1;
constexpr uint8_t kBattAdcChannel = 0;

// GNSS UART1
constexpr int8_t kGnssUartTx = 17;
constexpr int8_t kGnssUartRx = 18;
constexpr uint8_t kGnssUartPort = 1;

// 上級分離斷線偵測輸入：GPIO21，外部 10 kΩ 上拉到 3.3 V，斷線環路接 GND（連著 LOW、斷開 HIGH）
constexpr int8_t kUsBreakwire = 21;

// 這一級沒有的功能（上級雲台已取消；上級沒有尾翼與分離舵機；臍帶只預留在下級）
constexpr int8_t kTail1 = kNoPin;
constexpr int8_t kTail2 = kNoPin;
constexpr int8_t kTail3 = kNoPin;
constexpr int8_t kTail4 = kNoPin;
constexpr int8_t kSepLeft = kNoPin;
constexpr int8_t kSepRight = kNoPin;
constexpr int8_t kUmbilicalUartTx = kNoPin;
constexpr int8_t kUmbilicalUartRx = kNoPin;
constexpr int8_t kDsBreakwire = kNoPin;  //!< 下級斷線點火聯鎖（只在 DsMcu；上級那一端是 kUsBreakwire）

constexpr int8_t kAssigned[] = {kUsChute, kDht22, kI2cSda, kI2cScl, kSdMosi, kSdSck,
                                kSdMiso,  kSdCs,  kBattAdc, kGnssUartTx, kGnssUartRx, kUsBreakwire};
constexpr int8_t kSpare[] = {2, 6, 7, 14, 15, 16, 38, 39, 40, 41, 42, 47, 48};

}  // namespace Us

// ----------------------------------------------------------------------
// 編譯期檢查
// ----------------------------------------------------------------------
namespace Check {


constexpr bool contains(const int8_t* a, int n, int8_t g) {
  for (int i = 0; i < n; ++i)
    if (a[i] == g) return true;
  return false;
}

//! 同一級內已分配腳位不重複
template <typename Pins>
constexpr bool noDuplicates() {
  const int n = Pins::kAssignedCount;
  for (int i = 0; i < n; ++i)
    for (int j = i + 1; j < n; ++j)
      if (Pins::kAssigned[i] == Pins::kAssigned[j]) return false;
  return true;
}

//! 已分配腳位不用禁用腳
template <typename Pins>
constexpr bool noForbidden() {
  const int n = Pins::kAssignedCount;
  for (int i = 0; i < n; ++i)
    if (Limits::isForbidden(Pins::kAssigned[i])) return false;
  return true;
}

//! 備用腳也不與已分配、保留腳重疊，且本身可用
template <typename Pins>
constexpr bool spareConsistent() {
  const int n = Pins::kSpareCount;
  for (int i = 0; i < n; ++i) {
    const int8_t g = Pins::kSpare[i];
    if (Limits::isForbidden(g)) return false;
    if (contains(Pins::kAssigned, Pins::kAssignedCount, g)) return false;
    for (int j = i + 1; j < n; ++j)
      if (Pins::kSpare[j] == g) return false;
  }
  return true;
}

//! 電池 ADC 只用 ADC1（ADC2 不能和 WiFi 同時用）
template <typename Pins>
constexpr bool battAdcOnAdc1() {
  return Pins::kBattAdcUnit == 1 && Limits::isAdc1(Pins::kBattAdc);
}

}  // namespace Check

// 讓檢查可以用 template 取成員：把命名空間包成型別
struct DsPins {
  static constexpr Stage kStage = Ds::kStage;
  static constexpr const int8_t* kAssigned = Ds::kAssigned;
  static constexpr const int8_t* kSpare = Ds::kSpare;
  static constexpr int kAssignedCount = sizeof(Ds::kAssigned) / sizeof(Ds::kAssigned[0]);
  static constexpr int kSpareCount = sizeof(Ds::kSpare) / sizeof(Ds::kSpare[0]);
  static constexpr int8_t kBattAdc = Ds::kBattAdc;
  static constexpr uint8_t kBattAdcUnit = Ds::kBattAdcUnit;
};
struct UsPins {
  static constexpr Stage kStage = Us::kStage;
  static constexpr const int8_t* kAssigned = Us::kAssigned;
  static constexpr const int8_t* kSpare = Us::kSpare;
  static constexpr int kAssignedCount = sizeof(Us::kAssigned) / sizeof(Us::kAssigned[0]);
  static constexpr int kSpareCount = sizeof(Us::kSpare) / sizeof(Us::kSpare[0]);
  static constexpr int8_t kBattAdc = Us::kBattAdc;
  static constexpr uint8_t kBattAdcUnit = Us::kBattAdcUnit;
};

static_assert(Check::noDuplicates<DsPins>(), "Esp32S3Pins：DsMcu 同一腳分配兩次");
static_assert(Check::noDuplicates<UsPins>(), "Esp32S3Pins：UsMcu 同一腳分配兩次");
static_assert(Check::noForbidden<DsPins>(), "Esp32S3Pins：DsMcu 用到禁用腳");
static_assert(Check::noForbidden<UsPins>(), "Esp32S3Pins：UsMcu 用到禁用腳");
static_assert(Check::spareConsistent<DsPins>(), "Esp32S3Pins：DsMcu 備用腳與分配／保留腳衝突");
static_assert(Check::spareConsistent<UsPins>(), "Esp32S3Pins：UsMcu 備用腳與分配／保留腳衝突");
static_assert(Check::battAdcOnAdc1<DsPins>(), "Esp32S3Pins：DsMcu 電池 ADC 不在 ADC1");
static_assert(Check::battAdcOnAdc1<UsPins>(), "Esp32S3Pins：UsMcu 電池 ADC 不在 ADC1");

// ----------------------------------------------------------------------
// 編譯期選級
// ----------------------------------------------------------------------
#if defined(MCU_ESP32S3_STAGE_DS)
namespace Board = Ds;
constexpr Stage kBoardStage = Stage::DS;
#elif defined(MCU_ESP32S3_STAGE_US)
namespace Board = Us;
constexpr Stage kBoardStage = Stage::US;
#endif

}  // namespace Esp32S3
}  // namespace Mcu

#endif
