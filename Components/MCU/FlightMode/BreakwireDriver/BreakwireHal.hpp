// ======================================================================
// \title  BreakwireHal.hpp
// \author 唐德遠 MCU組
// \brief  上下級單線開汲極斷線互鎖 HAL（UsMcu GPIO21 ↔ DsMcu GPIO21 ＋ 兩級共地）。
//         兩端皆為開汲極（GPIO_MODE_INPUT_OUTPUT_OD，禁推挽互打），各掛外部 10 kΩ 上拉到 3.3 V。
//         ESP32（ESP_PLATFORM）直接操作開汲極 GPIO；Linux SIL 使用模擬 HAL。
// ======================================================================
#ifndef COMPONENTS_MCU_FLIGHTMODE_BREAKWIREDRIVER_BREAKWIREHAL_HPP
#define COMPONENTS_MCU_FLIGHTMODE_BREAKWIREDRIVER_BREAKWIREHAL_HPP

#include <cstdint>

#if defined(ESP_PLATFORM)
#include "driver/gpio.h"
#endif

namespace Mcu {

//! 開汲極雙向斷線 HAL：
//!   setDriveLow(true)＝拉低（LOW）；setDriveLow(false)＝釋放（高阻，由外部 10 kΩ 上拉到 3.3 V）。
//!   readPinHigh() 回傳 true＝HIGH、false＝LOW。
class IBreakwireHal {
 public:
  virtual ~IBreakwireHal() = default;
  virtual void configure(uint8_t gpio) = 0;
  virtual void setDriveLow(uint8_t gpio, bool driveLow) = 0;
  virtual bool readPinHigh(uint8_t gpio) = 0;
};

//! UsMcu Linux SIL／主機測試用模擬 HAL：模擬單線開汲極實體（預設架上 DS 未拉低、線路未斷）
class SimBreakwireHal final : public IBreakwireHal {
 public:
  void configure(uint8_t gpio) override {
    m_configured = true;
    m_gpio = gpio;
    m_driveLow = false;
  }
  void setDriveLow(uint8_t gpio, bool driveLow) override {
    m_lastWriteGpio = gpio;
    m_driveLow = driveLow;
    if (driveLow) ++m_driveLowCount;
  }
  bool readPinHigh(uint8_t gpio) override {
    m_lastReadGpio = gpio;
    const uint32_t t = m_readCount++;
    // 線與（wired-AND）開汲極：己方拉低或（未斷線且對端拉低）→ LOW；否則上拉 HIGH
    if (m_driveLow) return false;
    if (!m_wireCut && m_peerDriveLow) return false;
    // SIL 預設模擬健康下級每 50 ms 發 5 ms 在線脈衝（只在己方釋放時看得到）
    if (!m_wireCut && m_simDsPulse) {
      const uint32_t period = (m_dsPulsePeriodMs > 0) ? m_dsPulsePeriodMs : 50u;
      if ((t % period) < m_dsPulseWidthMs) return false;
    }
    return true;
  }

  void setPeerDriveLow(bool low) { m_peerDriveLow = low; }
  void setWireCut(bool cut) { m_wireCut = cut; }
  void setSimDsPulse(bool en) { m_simDsPulse = en; }
  bool driveLow() const { return m_driveLow; }
  bool configured() const { return m_configured; }
  uint8_t configuredGpio() const { return m_gpio; }
  uint8_t lastReadGpio() const { return m_lastReadGpio; }
  uint8_t lastWriteGpio() const { return m_lastWriteGpio; }
  uint32_t readCount() const { return m_readCount; }
  uint32_t driveLowCount() const { return m_driveLowCount; }

 private:
  bool m_driveLow = false;
  bool m_peerDriveLow = false;
  bool m_wireCut = false;
  bool m_simDsPulse = true;
  uint32_t m_dsPulsePeriodMs = 50;
  uint32_t m_dsPulseWidthMs = 5;
  bool m_configured = false;
  uint8_t m_gpio = 21;
  uint8_t m_lastReadGpio = 0;
  uint8_t m_lastWriteGpio = 0;
  uint32_t m_readCount = 0;
  uint32_t m_driveLowCount = 0;
};

//! DsMcu Linux SIL 用模擬 HAL：預設模擬健康上級送出 50 ms／50 ms 開汲極心跳方波（10 Hz）
class SimDsBreakwireHal final : public IBreakwireHal {
 public:
  void configure(uint8_t gpio) override {
    m_configured = true;
    m_gpio = gpio;
    m_driveLow = false;
  }
  void setDriveLow(uint8_t gpio, bool driveLow) override {
    m_lastWriteGpio = gpio;
    m_driveLow = driveLow;
    if (driveLow) ++m_driveLowCount;
  }
  bool readPinHigh(uint8_t gpio) override {
    m_lastReadGpio = gpio;
    const uint32_t t = m_readCount++;
    if (m_driveLow) return false;
    if (m_wireCut || !m_simUsHeartbeat) return true;
    // 模擬上級 50 ms 釋放（HIGH）／50 ms 拉低（LOW）
    const uint32_t half = (m_halfPeriodMs > 0) ? m_halfPeriodMs : 50u;
    return ((t / half) % 2u) == 0u;
  }

  void setSimUsHeartbeat(bool en) { m_simUsHeartbeat = en; }
  void setWireCut(bool cut) { m_wireCut = cut; }
  void setHalfPeriodMs(uint32_t ms) { m_halfPeriodMs = ms; }
  bool driveLow() const { return m_driveLow; }
  bool configured() const { return m_configured; }
  uint8_t configuredGpio() const { return m_gpio; }
  uint32_t readCount() const { return m_readCount; }
  uint32_t driveLowCount() const { return m_driveLowCount; }

 private:
  bool m_driveLow = false;
  bool m_simUsHeartbeat = true;
  bool m_wireCut = false;
  uint32_t m_halfPeriodMs = 50;
  bool m_configured = false;
  uint8_t m_gpio = 21;
  uint8_t m_lastReadGpio = 0;
  uint8_t m_lastWriteGpio = 0;
  uint32_t m_readCount = 0;
  uint32_t m_driveLowCount = 0;
};

#if defined(ESP_PLATFORM)
//! ESP32-S3 硬體路徑：開汲極雙向（GPIO_MODE_INPUT_OUTPUT_OD），關閉內部上下拉（外部 10 kΩ 上拉到 3.3 V）。
//! 先設輸出電位 1（釋放）再設方向，避免開機瞬間誤拉低。
class Esp32BreakwireHal final : public IBreakwireHal {
 public:
  void configure(uint8_t gpio) override {
    const gpio_num_t pin = static_cast<gpio_num_t>(gpio);
    (void)gpio_set_level(pin, 1);  // 開汲極釋放（高阻），避免設定當下拉低
    gpio_config_t cfg{};
    cfg.pin_bit_mask = (1ULL << static_cast<uint32_t>(gpio));
    cfg.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    (void)gpio_config(&cfg);
    m_configured = true;
    m_gpio = gpio;
  }
  void setDriveLow(uint8_t gpio, bool driveLow) override {
    if (!m_configured || m_gpio != gpio) {
      this->configure(gpio);
    }
    (void)gpio_set_level(static_cast<gpio_num_t>(gpio), driveLow ? 0 : 1);
  }
  bool readPinHigh(uint8_t gpio) override {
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
