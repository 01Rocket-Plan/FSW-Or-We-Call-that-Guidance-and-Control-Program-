// ======================================================================
// \title  BreakwireHal.hpp
// \author 唐德遠 MCU組
// \brief  上級分離斷線偵測 HAL（外部 10 kΩ 上拉到 3.3 V、環路接 GND；LOW＝連著、HIGH＝斷開）。
//         ESP32（ESP_PLATFORM）直接讀 GPIO；Linux SIL 用預設連著的 SimBreakwireHal。
// ======================================================================
#ifndef COMPONENTS_MCU_FLIGHTMODE_BREAKWIREDRIVER_BREAKWIREHAL_HPP
#define COMPONENTS_MCU_FLIGHTMODE_BREAKWIREDRIVER_BREAKWIREHAL_HPP

#include <cstdint>

#if defined(ESP_PLATFORM)
#include "driver/gpio.h"
#endif

namespace Mcu {

//! 斷線偵測硬體抽象層：回傳 true＝HIGH（已斷開）、false＝LOW（連著）
class IBreakwireHal {
 public:
  virtual ~IBreakwireHal() = default;
  virtual void configure(uint8_t gpio) = 0;
  virtual bool readBroken(uint8_t gpio) = 0;
};

//! Linux SIL／主機測試用模擬來源：預設連著（LOW → false）
class SimBreakwireHal final : public IBreakwireHal {
 public:
  void configure(uint8_t gpio) override {
    m_configured = true;
    m_gpio = gpio;
  }
  bool readBroken(uint8_t gpio) override {
    m_lastReadGpio = gpio;
    ++m_readCount;
    return m_broken;
  }

  void setBroken(bool broken) { m_broken = broken; }
  bool isBroken() const { return m_broken; }
  bool configured() const { return m_configured; }
  uint8_t configuredGpio() const { return m_gpio; }
  uint8_t lastReadGpio() const { return m_lastReadGpio; }
  uint32_t readCount() const { return m_readCount; }

 private:
  bool m_broken = false;
  bool m_configured = false;
  uint8_t m_gpio = 21;
  uint8_t m_lastReadGpio = 0;
  uint32_t m_readCount = 0;
};

#if defined(ESP_PLATFORM)
//! ESP32-S3 硬體路徑：GPIO 輸入，關閉內部上下拉（外部 10 kΩ 上拉到 3.3 V）；LOW＝連著、HIGH＝斷開
class Esp32BreakwireHal final : public IBreakwireHal {
 public:
  void configure(uint8_t gpio) override {
    gpio_config_t cfg{};
    cfg.pin_bit_mask = (1ULL << static_cast<uint32_t>(gpio));
    cfg.mode = GPIO_MODE_INPUT;
    cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    (void)gpio_config(&cfg);
    m_configured = true;
    m_gpio = gpio;
  }
  bool readBroken(uint8_t gpio) override {
    if (!m_configured || m_gpio != gpio) {
      this->configure(gpio);
    }
    return gpio_get_level(static_cast<gpio_num_t>(gpio)) != 0;
  }

 private:
  bool m_configured = false;
  uint8_t m_gpio = 21;
};
#endif

}  // namespace Mcu

#endif
