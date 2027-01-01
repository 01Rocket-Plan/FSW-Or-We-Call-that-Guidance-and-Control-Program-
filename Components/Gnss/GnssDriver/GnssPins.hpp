// GnssPins.hpp — ESP32-S3 上下級 GNSS 接線設定
// 唯一依據：docs/hardware/PINMAP.md §1、§3、§4（main fad283e）。
// 兩級分開保存：各級最終 GNSS 型號尚未決定，之後可只修改其中一級的設定。
#pragma once

namespace Gnss {

struct UartConfig {
  int uartNum;              // ESP32-S3 的 UART 控制器編號
  int txGpio;               // MCU 輸出 → GNSS RX（交叉接線）
  int rxGpio;               // MCU 輸入 ← GNSS TX（交叉接線）
  int baudRate;             // UART 鮑率
  const char* currentModel; // 目前沿用的型號，僅供記錄，不代表最終定案
};

// PINMAP.md 未指定鮑率與資料格式：沿用本驅動既有的 9600、8N1。
// 更換接收機型號時，需重新確認此設定與緩衝區大小。
constexpr int kCurrentBaud = 9600;

// 下級 DsMcu：UART1，GPIO17（TX）／GPIO18（RX）。
constexpr UartConfig kDsMcuUart = {1, 17, 18, kCurrentBaud, "TEL0157"};
// 上級 UsMcu：獨立的一顆 MCU，使用相同的 UART 編號與腳位，不會與下級共用週邊。
constexpr UartConfig kUsMcuUart = {1, 17, 18, kCurrentBaud, "TEL0157"};

}  // namespace Gnss
