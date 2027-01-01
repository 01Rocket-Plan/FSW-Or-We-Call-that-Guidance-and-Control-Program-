// Esp32S3Pins 主機測試（M1）：逐項對照 docs/hardware/PINMAP.md §2～§4，並檢查重複、禁用腳、選級。
// 編譯三次：不選級、MCU_ESP32S3_STAGE_DS、MCU_ESP32S3_STAGE_US（見 run_host_tests.sh）。
#include "Components/MCU/Platform/Esp32S3Pins.hpp"

#include <cstdio>

using namespace Mcu::Esp32S3;

static int g_fail = 0;
#define CHECK(c, msg)                                      \
  do {                                                     \
    if (!(c)) {                                            \
      std::printf("  FAIL %s (line %d)\n", msg, __LINE__); \
      ++g_fail;                                            \
    }                                                      \
  } while (0)

static bool inList(const int8_t* a, int n, int8_t g) {
  for (int i = 0; i < n; ++i)
    if (a[i] == g) return true;
  return false;
}

int main() {
  std::printf("ST-PINS-DS（PINMAP §3 DsMcu）\n");
  CHECK(Ds::kTail1 == 4 && Ds::kTail2 == 5 && Ds::kTail3 == 6 && Ds::kTail4 == 7, "DS 尾翼 GPIO4～7");
  CHECK(Ds::kTail[0] == 4 && Ds::kTail[1] == 5 && Ds::kTail[2] == 6 && Ds::kTail[3] == 7, "DS kTail 陣列");
  CHECK(Ds::kTailLedcCh[0] == 0 && Ds::kTailLedcCh[1] == 1 && Ds::kTailLedcCh[2] == 2 && Ds::kTailLedcCh[3] == 3,
        "DS 尾翼 LEDC ch 0～3");
  CHECK(Ds::kSepLeft == 15 && Ds::kSepRight == 16, "DS 分離左 15／右 16");
  CHECK(Ds::kSep[0] == 15 && Ds::kSep[1] == 16 && Ds::kSepLedcCh[0] == 4 && Ds::kSepLedcCh[1] == 5,
        "DS 分離 LEDC ch 4／5");
  CHECK(Ds::kServoLedcTimer == 0 && Ds::kServoPwmHz == 50, "DS 舵機 timer 0、50 Hz");
  CHECK(Ds::kI2cSda == 8 && Ds::kI2cScl == 9 && Ds::kI2cPort == 0, "DS I2C0 SDA 8／SCL 9");
  CHECK(Ds::kGnssUartTx == 17 && Ds::kGnssUartRx == 18 && Ds::kGnssUartPort == 1, "DS GNSS UART1 17／18");
  CHECK(Ds::kBattAdc == 10 && Ds::kBattAdcUnit == 1 && Ds::kBattAdcChannel == 9, "DS 電池 ADC GPIO10 ADC1_CH9");
  CHECK(Ds::kUmbilicalUartTx == 47 && Ds::kUmbilicalUartRx == 48 && Ds::kUmbilicalUartPort == 2,
        "DS 臍帶 UART2 47／48（預留）");
  CHECK(Ds::kSdMosi == 11 && Ds::kSdSck == 12 && Ds::kSdMiso == 13 && Ds::kSdCs == 14 && Ds::kSdSpiHost == 2,
        "DS SD SPI2 11／12／13／CS 14");
  CHECK(!hasPin(Ds::kUsChute) && !hasPin(Ds::kDht22), "DS 沒有上級開傘、DHT22");
  CHECK(Ds::kDsBreakwire == 21, "DS 上下級斷線點火聯鎖 GPIO21");
  CHECK(!hasPin(Us::kDsBreakwire), "US 的下級聯鎖端不用 kDsBreakwire（上級端是 kUsBreakwire）");
  {
    const int8_t spare[] = {1, 2, 38, 39, 40, 41, 42};
    CHECK(DsPins::kSpareCount == 7, "DS 備用腳 7 支");
    for (int i = 0; i < 7; ++i) CHECK(inList(Ds::kSpare, DsPins::kSpareCount, spare[i]), "DS 備用腳清單");
    CHECK(DsPins::kAssignedCount == 18, "DS 已分配 18 支（含預留臍帶 2 支）");
    CHECK(inList(Ds::kAssigned, DsPins::kAssignedCount, 21), "DS GPIO21 已分配");
    CHECK(!inList(Ds::kSpare, DsPins::kSpareCount, 21), "DS GPIO21 不再是備用");
  }

  std::printf("ST-PINS-US（PINMAP §4 UsMcu）\n");
  CHECK(Us::kUsChute == 4 && Us::kUsChuteLedcCh == 0, "US 上級開傘 GPIO4 LEDC ch 0");
  CHECK(Us::kServoLedcTimer == 0 && Us::kServoPwmHz == 50, "US 舵機 timer 0、50 Hz");
  CHECK(Us::kDht22 == 5, "US DHT22 GPIO5");
  CHECK(Us::kI2cSda == 8 && Us::kI2cScl == 9 && Us::kI2cPort == 0, "US I2C0 SDA 8／SCL 9");
  CHECK(Us::kSdMosi == 11 && Us::kSdSck == 12 && Us::kSdMiso == 13 && Us::kSdCs == 10 && Us::kSdSpiHost == 2,
        "US SD SPI2 11／12／13／CS 10");
  CHECK(Us::kBattAdc == 1 && Us::kBattAdcUnit == 1 && Us::kBattAdcChannel == 0, "US 電池 ADC GPIO1 ADC1_CH0");
  CHECK(Us::kGnssUartTx == 17 && Us::kGnssUartRx == 18 && Us::kGnssUartPort == 1, "US GNSS UART1 17／18");
  CHECK(!hasPin(Us::kTail1) && !hasPin(Us::kTail2) && !hasPin(Us::kTail3) && !hasPin(Us::kTail4), "US 沒有尾翼");
  CHECK(!hasPin(Us::kSepLeft) && !hasPin(Us::kSepRight), "US 沒有分離舵機");
  CHECK(!hasPin(Us::kUmbilicalUartTx) && !hasPin(Us::kUmbilicalUartRx), "US 沒有臍帶");
  CHECK(Us::kUsBreakwire == 21, "US 上級分離斷線偵測 GPIO21");
  CHECK(!hasPin(Ds::kUsBreakwire), "DS 沒有上級分離斷線偵測");
  {
    const int8_t spare[] = {2, 6, 7, 14, 15, 16, 38, 39, 40, 41, 42, 47, 48};
    CHECK(UsPins::kSpareCount == 13, "US 備用腳 13 支");
    for (int i = 0; i < 13; ++i) CHECK(inList(Us::kSpare, UsPins::kSpareCount, spare[i]), "US 備用腳清單");
    CHECK(UsPins::kAssignedCount == 12, "US 已分配 12 支");
    CHECK(inList(Us::kAssigned, UsPins::kAssignedCount, 21), "US GPIO21 已分配");
    CHECK(!inList(Us::kSpare, UsPins::kSpareCount, 21), "US GPIO21 不再是備用");
  }

  std::printf("ST-PINS-RESERVED（兩級相同的保留腳）\n");
  CHECK(kConsoleUart0Tx == 43 && kConsoleUart0Rx == 44 && kUsbDm == 19 && kUsbDp == 20, "保留腳 43／44／19／20");

  std::printf("ST-PINS-RULES（同一級不重複、不用禁用腳、每支 GPIO 不是分配就是備用或保留）\n");
  CHECK(Check::noDuplicates<DsPins>() && Check::noDuplicates<UsPins>(), "同一級內不重複");
  CHECK(Check::noForbidden<DsPins>() && Check::noForbidden<UsPins>(), "不用禁用腳");
  CHECK(Check::spareConsistent<DsPins>() && Check::spareConsistent<UsPins>(), "備用腳不衝突");
  CHECK(Check::battAdcOnAdc1<DsPins>() && Check::battAdcOnAdc1<UsPins>(), "電池 ADC 在 ADC1");
  for (int g = 0; g <= 48; ++g) {
    const int8_t p = static_cast<int8_t>(g);
    const bool reserved = Limits::isUsb(p) || Limits::isConsoleUart0(p);
    if (!Limits::exists(p)) continue;
    const bool dsA = inList(Ds::kAssigned, DsPins::kAssignedCount, p);
    const bool dsS = inList(Ds::kSpare, DsPins::kSpareCount, p);
    const bool usA = inList(Us::kAssigned, UsPins::kAssignedCount, p);
    const bool usS = inList(Us::kSpare, UsPins::kSpareCount, p);
    if (Limits::isForbidden(p)) {
      (void)reserved;
      CHECK(!dsA && !dsS && !usA && !usS, "禁用腳沒被分配或列為備用");
      continue;
    }
    CHECK(dsA != dsS, "DS 每支可用腳恰好是分配或備用");
    CHECK(usA != usS, "US 每支可用腳恰好是分配或備用");
  }
  // 禁用腳分類本身（PINMAP §2）
  CHECK(Limits::isForbidden(0) && Limits::isForbidden(3) && Limits::isForbidden(45) && Limits::isForbidden(46),
        "strapping 禁用");
  for (int g = 26; g <= 37; ++g) CHECK(Limits::isForbidden(static_cast<int8_t>(g)), "flash／PSRAM 26～37 禁用");
  for (int g = 22; g <= 25; ++g) CHECK(!Limits::exists(static_cast<int8_t>(g)), "ESP32-S3 沒有 22～25");
  CHECK(Limits::isForbidden(19) && Limits::isForbidden(20) && Limits::isForbidden(43) && Limits::isForbidden(44),
        "USB、UART0 保留");
  CHECK(!Limits::isForbidden(15) && !Limits::isForbidden(16) && !Limits::isForbidden(39), "一般腳可用");

  std::printf("ST-PINS-STAGE（編譯期選級）\n");
#if defined(MCU_ESP32S3_STAGE_DS)
  CHECK(kBoardStage == Stage::DS && Board::kSdCs == Ds::kSdCs && Board::kBattAdc == Ds::kBattAdc, "Board = DsMcu");
  std::printf("  選級：DS\n");
#elif defined(MCU_ESP32S3_STAGE_US)
  CHECK(kBoardStage == Stage::US && Board::kSdCs == Us::kSdCs && Board::kBattAdc == Us::kBattAdc, "Board = UsMcu");
  std::printf("  選級：US\n");
#else
  std::printf("  選級：無（只用 Ds::／Us::）\n");
#endif

  if (g_fail) {
    std::printf("Esp32S3Pins: FAIL (%d)\n", g_fail);
    return 1;
  }
  std::printf("Esp32S3Pins: PASS\n");
  return 0;
}
