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
constexpr int8_t kDsBreakwire = kNoPin;  //!< 下級斷線點火聯鎖（只在 DsMcu）

//! 已分配（含預留的臍帶）：重複與禁用腳檢查用
constexpr int8_t kAssigned[] = {kTail1,  kTail2,   kTail3,   kTail4,  kSepLeft, kSepRight,
                                kI2cSda, kI2cScl,  kGnssUartTx, kGnssUartRx, kBattAdc,
                                kUmbilicalUartTx, kUmbilicalUartRx, kSdMosi, kSdSck, kSdMiso, kSdCs};
//! 備用（未分配）
constexpr int8_t kSpare[] = {1, 2, 21, 38, 39, 40, 41, 42};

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

// 這一級沒有的功能（上級雲台已取消；上級沒有尾翼與分離舵機；臍帶只預留在下級）
constexpr int8_t kTail1 = kNoPin;
constexpr int8_t kTail2 = kNoPin;
constexpr int8_t kTail3 = kNoPin;
constexpr int8_t kTail4 = kNoPin;
constexpr int8_t kSepLeft = kNoPin;
constexpr int8_t kSepRight = kNoPin;
constexpr int8_t kUmbilicalUartTx = kNoPin;
constexpr int8_t kUmbilicalUartRx = kNoPin;

// 上級分離斷線偵測（fixture 維持舊表：未分配）
constexpr int8_t kUsBreakwire = kNoPin;
constexpr int8_t kDsBreakwire = kNoPin;

constexpr int8_t kAssigned[] = {kUsChute, kDht22, kI2cSda, kI2cScl, kSdMosi, kSdSck,
                                kSdMiso,  kSdCs,  kBattAdc, kGnssUartTx, kGnssUartRx};
constexpr int8_t kSpare[] = {2, 6, 7, 14, 15, 16, 21, 38, 39, 40, 41, 42, 47, 48};

}  // namespace Us

// ----------------------------------------------------------------------
// 編譯期檢查
// ----------------------------------------------------------------------
}  // namespace Esp32S3
