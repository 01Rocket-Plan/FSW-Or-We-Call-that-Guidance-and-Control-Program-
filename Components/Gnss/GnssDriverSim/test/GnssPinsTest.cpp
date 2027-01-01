// GNSS 硬體設定主機測試：兩級各自符合 docs/hardware/PINMAP.md 的 ESP32-S3 接線。
#include "Components/Gnss/GnssDriver/GnssPins.hpp"
#include <cstdio>
#include <cstring>

// 檢查單一部署的設定；TX／RX 都以 MCU 為基準。
static int check(const char* name, const Gnss::UartConfig& c) {
  int fail = 0;
  const auto expect = [&](bool ok, const char* what) {
    if (!ok) {
      std::printf("FAIL %s: %s\n", name, what);
      ++fail;
    }
  };
  expect(c.uartNum == 1, "UART1");
  expect(c.txGpio == 17, "GPIO17 = MCU TX -> GNSS RX");
  expect(c.rxGpio == 18, "GPIO18 = MCU RX <- GNSS TX");
  // PINMAP 未定鮑率；目前沿用既有 9600。
  expect(c.baudRate == 9600, "current baud 9600");
  // 型號仍為 TBD；此處只確認尚未擅自更改現行設定。
  expect(std::strcmp(c.currentModel, "TEL0157") == 0, "current model TEL0157");
  return fail;
}

int main() {
  const int fail = check("DsMcu", Gnss::kDsMcuUart) + check("UsMcu", Gnss::kUsMcuUart);
  std::printf(fail ? "GnssPinsTest: FAIL\n" : "GnssPinsTest: ALL PASS\n");
  return fail ? 1 : 0;
}
