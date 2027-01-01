// Esp32CamCore 實作：非阻塞、有界工作、每 tick 固定量。
#include "Components/Camera/DsCam/Esp32CamCore.hpp"

namespace Components {

namespace {
constexpr uint8_t kCmdPing = 0xA1;
constexpr uint8_t kRspPong = 0xA2;
constexpr uint8_t kCmdCapStart = 0xB1;
constexpr uint8_t kCmdCapStop = 0xB2;
constexpr uint8_t kRspFrame = 0xC0;  // 幀通知（僅 12-byte header，無像素）
constexpr uint8_t kRspInfo = 0xD0;   // model(1) role(1)
}  // namespace

Esp32CamCore::Esp32CamCore() {
  m_i2c.clockHz = kDefaultI2cClockHz;
}

void Esp32CamCore::applyRecoverAuto() {
  if (m_recoverAuto) {
    m_recoverEnabled = (m_role == CamRole::US_CAM);
  }
}

void Esp32CamCore::setFaultRecover(bool enabled, uint32_t k, uint32_t r) {
  m_recoverAuto = false;
  m_recoverEnabled = enabled;
  m_recoverK = k;
  m_recoverR = r;
}

void Esp32CamCore::setFaultRecoverAuto(uint32_t k, uint32_t r) {
  m_recoverAuto = true;
  m_recoverK = k;
  m_recoverR = r;
  applyRecoverAuto();
}

void Esp32CamCore::stepFaultRecover() {
  // 同舊 Ov7670Core::stepFault：只在 1 Hz tick 計算
  if (m_recoverLatched) {
    return;
  }
  const uint32_t K = (m_recoverK == 0u) ? 1u : m_recoverK;
  const uint32_t R = m_recoverR;
  ++m_faultTicks;
  if (m_faultTicks < K) {
    return;
  }
  m_faultTicks = 0;
  if (m_recoverAttempts >= R) {
    m_recoverLatched = true;
    return;
  }
  ++m_recoverAttempts;
  if (m_sink != nullptr) {
    m_sink->onRecoverAttempt(m_recoverAttempts, R);
  }
  // 同舊 beginInitHandshake：清 fault、停止擷取、回 INIT（下一個 1 Hz tick 進 SELFTEST）
  m_fault = CamFault::NONE;
  m_captureOn = false;
  m_missCount = 0;
  m_noFrameTicks = 0;
  m_selftestMsgSeen = false;
  m_selftestFrameSeen = false;
  enter(CamState::INIT);
  // 同舊 OV7670：每次 INIT 都重新讀晶片 ID。重試回到 INIT 時再偵測一次感測器；
  // PID 不認得 → FAULT／ID_MISMATCH（不會帶著 detectedSensorValid=0 進 READY）。
  detectSensor();
}

void Esp32CamCore::configure(CamModel model, CamRole role, uint8_t missLimit, uint32_t frameLimit) {
  m_model = model;
  m_role = role;
  applyRecoverAuto();
  m_missLimit = (missLimit == 0) ? kDefaultMissLimit : missLimit;
  m_frameLimit = (frameLimit == 0) ? kDefaultFrameLimit : frameLimit;
}

void Esp32CamCore::setI2cClockHz(uint32_t hz) {
  m_i2c.clockHz = (hz == 0) ? kDefaultI2cClockHz : hz;
}

void Esp32CamCore::enter(CamState s) {
  if (s == m_state) {
    return;
  }
  CamState from = m_state;
  m_state = s;
  if (s == CamState::READY) {
    // 同舊 Ov7670Core：自檢通過進 READY 時，重試次數與鎖定歸零
    m_recoverAttempts = 0;
    m_recoverLatched = false;
    m_faultTicks = 0;
  }
  if (m_sink != nullptr) {
    m_sink->onStateChange(from, s);
  }
}

void Esp32CamCore::enterFault(CamFault f, uint32_t detail) {
  // FRAME_TRUNCATED：僅事件／紀錄，不進 FAULT、不停擷取（對齊 Bot2 PR#12／Edward）
  if (f == CamFault::FRAME_TRUNCATED) {
    if (m_sink != nullptr) {
      m_sink->onFault(f, detail);
    }
    return;
  }
  if (m_state == CamState::FAULT) {
    return;
  }
  m_fault = f;
  m_captureOn = false;
  m_faultTicks = 0;
  enter(CamState::FAULT);
  if (m_sink != nullptr) {
    m_sink->onFault(f, detail);
  }
}

CamStatus Esp32CamCore::status() const {
  return CamStatus(m_state, m_fault, m_recFrameCount, m_model, m_role);
}

void Esp32CamCore::detectSensor() {
  // 開機感測器偵測：讀 PID → 對照 OV2640／OV3660。成功發一次事件；失敗走既有 fault 路徑（ID_MISMATCH）。
  m_sensorValid = false;
  if (m_probe == nullptr) {
    return;
  }
  const uint16_t pid = m_probe->readSensorPid();
  m_sensorPid = pid;
  CamSensor s = CamSensor::OV2640;
  if (!CamSensorDetect::sensorFromPid(pid, s)) {
    enterFault(CamFault::ID_MISMATCH, pid);
    return;
  }
  m_sensor = s;
  m_sensorValid = true;
  if (m_sink != nullptr) {
    m_sink->onSensorDetected(s, pid);
  }
}

void Esp32CamCore::stop() {
  m_captureOn = false;
  m_missCount = 0;
  m_noFrameTicks = 0;
  m_selftestMsgSeen = false;
  m_selftestFrameSeen = false;
  enter(CamState::OFF);
}

bool Esp32CamCore::powerOn() {
  if (m_state != CamState::OFF) {
    return false;
  }
  m_fault = CamFault::NONE;
  m_missCount = 0;
  m_noFrameTicks = 0;
  m_selftestMsgSeen = false;
  m_selftestFrameSeen = false;
  m_captureOn = false;
  enter(CamState::INIT);
  detectSensor();
  return true;
}

bool Esp32CamCore::reset() {
  m_recFrameCount = 0;
  m_photoCount = 0;
  m_lastPhotoRecFrameRef = 0;
  m_fault = CamFault::NONE;
  m_missCount = 0;
  m_noFrameTicks = 0;
  m_selftestMsgSeen = false;
  m_selftestFrameSeen = false;
  m_captureOn = false;
  m_faultTicks = 0;
  m_recoverAttempts = 0;
  m_recoverLatched = false;
  enter(CamState::OFF);
  return true;
}

bool Esp32CamCore::captureStart() {
  if (m_state != CamState::READY) {
    return false;
  }
  m_captureOn = true;
  m_noFrameTicks = 0;
  if (m_link != nullptr) {
    uint8_t cmd = kCmdCapStart;
    m_link->send(&cmd, 1);
  }
  return true;
}

bool Esp32CamCore::captureStop() {
  if (m_state != CamState::READY) {
    return false;
  }
  m_captureOn = false;
  m_noFrameTicks = 0;
  if (m_link != nullptr) {
    uint8_t cmd = kCmdCapStop;
    m_link->send(&cmd, 1);
  }
  return true;
}

void Esp32CamCore::notifyFrameTruncated(uint32_t length) {
  enterFault(CamFault::FRAME_TRUNCATED, length);
}

bool Esp32CamCore::ingestCapturedFrame(const uint8_t* data, uint32_t length) {
  if (m_state != CamState::READY || !m_captureOn) {
    return false;
  }
  if (data == nullptr || length == 0) {
    return false;
  }
  // 照片用自己的連續編號；錄影通知不佔號碼（issue #75）
  const uint32_t photoNumber = m_photoCount + 1u;
  const uint32_t recFrameRef = m_recFrameCount;
  const bool accepted = m_streamer.streamFrame(data, length, photoNumber);
  if (!accepted) {
    // 截斷：事件 only，維持 READY／擷取中，不計 photoCount、不更新 recFrameRef
    notifyFrameTruncated(length);
    return false;
  }
  m_photoCount = photoNumber;
  m_lastPhotoRecFrameRef = recFrameRef;
  m_noFrameTicks = 0;
  if (m_sink != nullptr) {
    m_sink->onPhotoEmitted(photoNumber, recFrameRef);
  }
  return true;
}

void Esp32CamCore::sendHandshake() {
  if (m_link == nullptr) {
    return;
  }
  uint8_t cmd = kCmdPing;
  m_link->send(&cmd, 1);
}

bool Esp32CamCore::pullByte(uint8_t* out) {
  if (m_link == nullptr || out == nullptr) {
    return false;
  }
  return m_link->recv(out, 1) == 1;
}

bool Esp32CamCore::consumeFrameNotify() {
  uint8_t hdr[12];
  if (m_link == nullptr || m_link->recv(hdr, 12) != 12) {
    return false;
  }
  return true;
}

void Esp32CamCore::checkSelftest() {
  uint8_t b = 0;
  if (!pullByte(&b)) {
    if (m_missCount < 255) {
      m_missCount++;
    }
    if (m_missCount >= m_missLimit) {
      enterFault(CamFault::BUS_TIMEOUT, m_missCount);
      return;
    }
    sendHandshake();
    return;
  }
  m_missCount = 0;

  if (b == kRspInfo) {
    uint8_t info[2] = {0, 0};
    uint32_t got = (m_link == nullptr) ? 0 : m_link->recv(info, 2);
    if (got == 2) {
      const CamModel repModel = static_cast<CamModel::T>(info[0]);
      const CamRole repRole = static_cast<CamRole::T>(info[1]);
      if (repModel != m_model || repRole != m_role) {
        enterFault(CamFault::TYPE_ROLE_MISMATCH, 0);
        return;
      }
      m_selftestMsgSeen = true;
    }
  } else if (b == kRspFrame) {
    if (consumeFrameNotify()) {
      m_selftestFrameSeen = true;
      m_noFrameTicks = 0;
    }
  } else if (b == kRspPong) {
    // ok
  }

  if (m_selftestMsgSeen && m_selftestFrameSeen) {
    enter(CamState::READY);
    return;
  }
  sendHandshake();
}

void Esp32CamCore::tick1Hz() {
  switch (m_state) {
    case CamState::OFF:
      break;
    case CamState::INIT:
      m_missCount = 0;
      m_selftestMsgSeen = false;
      m_selftestFrameSeen = false;
      m_noFrameTicks = 0;
      enter(CamState::SELFTEST);
      sendHandshake();
      break;
    case CamState::SELFTEST:
      checkSelftest();
      break;
    case CamState::READY:
      break;
    case CamState::FAULT:
      // ID_MISMATCH 不自動重試：感測器不認得，重試也不會變好；停在 FAULT，等 RESET 或 STOP 再 POWER_ON。
      if (m_recoverEnabled && m_fault != CamFault::ID_MISMATCH) {
        stepFaultRecover();
      }
      break;
  }
}

void Esp32CamCore::tick100Hz() {
  if (m_state == CamState::SELFTEST) {
    if (!m_selftestFrameSeen) {
      if (++m_noFrameTicks >= m_frameLimit) {
        enterFault(CamFault::FRAME_TIMEOUT, m_noFrameTicks);
        return;
      }
    }
    // 有界：順便消化一則回應，加快自檢
    uint8_t b = 0;
    if (!pullByte(&b)) {
      return;
    }
    m_missCount = 0;
    if (b == kRspFrame) {
      if (consumeFrameNotify()) {
        m_selftestFrameSeen = true;
        m_noFrameTicks = 0;
      }
    } else if (b == kRspInfo) {
      uint8_t info[2];
      if (m_link != nullptr && m_link->recv(info, 2) == 2) {
        const CamModel repModel = static_cast<CamModel::T>(info[0]);
        const CamRole repRole = static_cast<CamRole::T>(info[1]);
        if (repModel != m_model || repRole != m_role) {
          enterFault(CamFault::TYPE_ROLE_MISMATCH, 0);
          return;
        }
        m_selftestMsgSeen = true;
      }
    }
    if (m_selftestMsgSeen && m_selftestFrameSeen) {
      enter(CamState::READY);
    }
    return;
  }

  if (m_state != CamState::READY || !m_captureOn) {
    return;
  }

  uint8_t b = 0;
  bool gotFrame = false;
  if (pullByte(&b) && b == kRspFrame) {
    if (consumeFrameNotify()) {
      m_recFrameCount++;
      gotFrame = true;
    }
  }

  if (gotFrame) {
    m_noFrameTicks = 0;
  } else if (++m_noFrameTicks >= m_frameLimit) {
    enterFault(CamFault::FRAME_TIMEOUT, m_noFrameTicks);
  }
}

}  // namespace Components
