// XiaoCameraTest：C1（上下級相機改 XIAO ESP32S3）新增行為的單元測試。
//   - CamModel 新增 XIAO_ESP32S3 = 2，舊值 OV7670 = 0、ESP32_CAM = 1 不變
//   - 感測器 PID 對照（esp32-camera v2.1.9 sensor.h：OV2640_PID = 0x26、OV3660_PID = 0x3660）
//   - 開機 POWER_ON 偵測：成功通知一次；不認得的 PID → 既有 ID_MISMATCH；沒有 PID 來源 → 不偵測
//   - STOP（自舊 OV7670 驅動移入）：回 OFF、停止擷取、不清計數；之後可再 POWER_ON
//   - 角色可設定：US_CAM 與 DS_CAM 都能完成自檢
//   - SIM_SET_FRAME：關掉後模擬器件不再推幀
#include "Components/Camera/CamTypes/CamModelEnumAc.hpp"
#include "Components/Camera/DsCam/CamSensorDetect.hpp"
#include "Components/Camera/DsCam/Esp32CamCore.hpp"
#include "Components/Camera/DsCam/Esp32CamSimDevice.hpp"
#include <gtest/gtest.h>

using namespace Components;

namespace {

struct Sink : public ICamSink {
  uint32_t detected = 0;
  CamSensor lastSensor = CamSensor::OV2640;
  uint16_t lastPid = 0;
  uint32_t faults = 0;
  CamFault lastFault = CamFault::NONE;
  uint32_t lastDetail = 0;
  void onStateChange(CamState, CamState) override {}
  void onFault(CamFault code, uint32_t detail) override {
    faults++;
    lastFault = code;
    lastDetail = detail;
  }
  void onSensorDetected(CamSensor sensor, uint16_t pid) override {
    detected++;
    lastSensor = sensor;
    lastPid = pid;
  }
};

struct Rig {
  Esp32CamSimDevice dev;
  Esp32CamCore core;
  Sink sink;
  Rig(CamRole role = CamRole::DS_CAM) {
    core.configure(CamModel::XIAO_ESP32S3, role, 3, 20);
    dev.configure(CamModel::XIAO_ESP32S3, role);
    core.setLink(&dev);
    core.setSink(&sink);
    core.setSensorProbe(&dev);
  }
  bool driveToReady(int maxLoops = 200) {
    for (int i = 0; i < maxLoops; ++i) {
      core.tick1Hz();
      for (int k = 0; k < 5; ++k) {
        dev.advance();
        core.tick100Hz();
      }
      if (core.state() == CamState::READY || core.state() == CamState::FAULT) {
        break;
      }
    }
    return core.state() == CamState::READY;
  }
};

}  // namespace

TEST(XiaoCamera, CamModelValuesUnchangedAndNewValue) {
  EXPECT_EQ(static_cast<int>(CamModel::OV7670), 0);
  EXPECT_EQ(static_cast<int>(CamModel::ESP32_CAM), 1);
  EXPECT_EQ(static_cast<int>(CamModel::XIAO_ESP32S3), 2);
  EXPECT_EQ(static_cast<int>(CamSensor::OV2640), 0);
  EXPECT_EQ(static_cast<int>(CamSensor::OV3660), 1);
  // CamStatus 仍可用同樣 5 個欄位建構；model 可放新值 XIAO_ESP32S3
  CamStatus a(CamState::READY, CamFault::NONE, 7u, CamModel::XIAO_ESP32S3, CamRole::US_CAM);
  EXPECT_EQ(a.get_model(), CamModel::XIAO_ESP32S3);
  EXPECT_EQ(a.get_role(), CamRole::US_CAM);
  EXPECT_EQ(a.SERIALIZED_SIZE, CamStatus(CamState::READY, CamFault::NONE, 7u, CamModel::ESP32_CAM, CamRole::DS_CAM).SERIALIZED_SIZE);
}

TEST(XiaoCamera, PidMapping) {
  EXPECT_EQ(CamSensorDetect::kOv2640Pid, 0x26);
  EXPECT_EQ(CamSensorDetect::kOv3660Pid, 0x3660);
  CamSensor s = CamSensor::OV3660;
  EXPECT_TRUE(CamSensorDetect::sensorFromPid(0x26, s));
  EXPECT_EQ(s, CamSensor::OV2640);
  EXPECT_TRUE(CamSensorDetect::sensorFromPid(0x3660, s));
  EXPECT_EQ(s, CamSensor::OV3660);
  s = CamSensor::OV2640;
  EXPECT_FALSE(CamSensorDetect::sensorFromPid(0x76, s));  // OV7670 PID，不是 Sense 板上的感測器
  EXPECT_EQ(s, CamSensor::OV2640);
  EXPECT_FALSE(CamSensorDetect::sensorFromPid(0x00, s));
}

TEST(XiaoCamera, DetectOv2640OnPowerOn) {
  Rig r;
  EXPECT_TRUE(r.core.powerOn());
  EXPECT_EQ(r.sink.detected, 1u);
  EXPECT_EQ(r.sink.lastSensor, CamSensor::OV2640);
  EXPECT_EQ(r.sink.lastPid, 0x26);
  EXPECT_TRUE(r.core.detectedSensorValid());
  EXPECT_EQ(r.core.detectedSensor(), CamSensor::OV2640);
  EXPECT_TRUE(r.driveToReady());
  EXPECT_EQ(r.sink.detected, 1u);  // 之後的 tick 不再發
  EXPECT_EQ(r.core.status().get_model(), CamModel::XIAO_ESP32S3);
}

TEST(XiaoCamera, DetectOv3660OnPowerOn) {
  Rig r(CamRole::US_CAM);
  r.dev.setSensorPid(CamSensorDetect::kOv3660Pid);
  EXPECT_TRUE(r.core.powerOn());
  EXPECT_EQ(r.sink.detected, 1u);
  EXPECT_EQ(r.sink.lastSensor, CamSensor::OV3660);
  EXPECT_EQ(r.sink.lastPid, 0x3660);
  EXPECT_TRUE(r.driveToReady());
  EXPECT_EQ(r.core.status().get_role(), CamRole::US_CAM);
}

TEST(XiaoCamera, UnknownPidUsesExistingIdMismatchFault) {
  Rig r;
  r.dev.setSensorPid(0x1234);
  EXPECT_TRUE(r.core.powerOn());
  EXPECT_EQ(r.sink.detected, 0u);
  EXPECT_EQ(r.core.state(), CamState::FAULT);
  EXPECT_EQ(r.core.fault(), CamFault::ID_MISMATCH);
  EXPECT_EQ(r.sink.lastFault, CamFault::ID_MISMATCH);
  EXPECT_EQ(r.sink.lastDetail, 0x1234u);
  EXPECT_FALSE(r.core.detectedSensorValid());
}

TEST(XiaoCamera, NoProbeMeansNoDetection) {
  Rig r;
  r.core.setSensorProbe(nullptr);
  EXPECT_TRUE(r.core.powerOn());
  EXPECT_EQ(r.sink.detected, 0u);
  EXPECT_TRUE(r.driveToReady());
  EXPECT_FALSE(r.core.detectedSensorValid());
}

TEST(XiaoCamera, DetectAgainAfterStopAndPowerOn) {
  Rig r;
  EXPECT_TRUE(r.core.powerOn());
  EXPECT_TRUE(r.driveToReady());
  r.core.stop();
  EXPECT_EQ(r.core.state(), CamState::OFF);
  r.dev.setSensorPid(CamSensorDetect::kOv3660Pid);
  EXPECT_TRUE(r.core.powerOn());
  EXPECT_EQ(r.sink.detected, 2u);
  EXPECT_EQ(r.sink.lastSensor, CamSensor::OV3660);
}

TEST(XiaoCamera, StopReturnsOffKeepsCountsAndAllowsPowerOn) {
  Rig r;
  EXPECT_TRUE(r.core.powerOn());
  EXPECT_TRUE(r.driveToReady());
  EXPECT_TRUE(r.core.captureStart());
  for (int i = 0; i < 50; ++i) {
    r.dev.advance();
    r.core.tick100Hz();
  }
  const uint32_t rec = r.core.recFrameCount();
  EXPECT_GT(rec, 0u);
  EXPECT_TRUE(r.core.captureOn());

  r.core.stop();
  EXPECT_EQ(r.core.state(), CamState::OFF);
  EXPECT_FALSE(r.core.captureOn());
  EXPECT_EQ(r.core.recFrameCount(), rec);  // STOP 不清計數（RESET 會清）

  // OFF 時擷取指令不接受
  EXPECT_FALSE(r.core.captureStart());
  // STOP 之後可以再 POWER_ON
  EXPECT_TRUE(r.core.powerOn());
  EXPECT_TRUE(r.driveToReady());

  // RESET 清計數
  r.core.reset();
  EXPECT_EQ(r.core.state(), CamState::OFF);
  EXPECT_EQ(r.core.recFrameCount(), 0u);
}

TEST(XiaoCamera, StopFromFaultGoesOff) {
  Rig r;
  r.dev.setFault(Esp32CamSimFault::SILENT);
  EXPECT_TRUE(r.core.powerOn());
  EXPECT_FALSE(r.driveToReady());
  EXPECT_EQ(r.core.state(), CamState::FAULT);
  r.core.stop();
  EXPECT_EQ(r.core.state(), CamState::OFF);
}

TEST(XiaoCamera, BothRolesReachReady) {
  Rig ds(CamRole::DS_CAM);
  EXPECT_TRUE(ds.core.powerOn());
  EXPECT_TRUE(ds.driveToReady());
  EXPECT_EQ(ds.core.status().get_role(), CamRole::DS_CAM);
  Rig us(CamRole::US_CAM);
  EXPECT_TRUE(us.core.powerOn());
  EXPECT_TRUE(us.driveToReady());
  EXPECT_EQ(us.core.status().get_role(), CamRole::US_CAM);
  EXPECT_EQ(us.core.status().get_model(), CamModel::XIAO_ESP32S3);
}

TEST(XiaoCamera, SimSetFrameDisablesFrameNotifies) {
  Esp32CamSimDevice dev;
  dev.configure(CamModel::XIAO_ESP32S3, CamRole::US_CAM);
  const uint8_t start = 0xB1;
  dev.send(&start, 1);
  for (uint32_t i = 0; i < 50; ++i) dev.advance();
  const uint32_t before = dev.framesPushed();
  EXPECT_GT(before, 0u);
  dev.setFramesEnabled(false);
  for (uint32_t i = 0; i < 50; ++i) dev.advance();
  EXPECT_EQ(dev.framesPushed(), before);
  dev.setFramesEnabled(true);
  for (uint32_t i = 0; i < 50; ++i) dev.advance();
  EXPECT_GT(dev.framesPushed(), before);
}

// ---- FAULT 自動重試（K／R），自舊 OV7670 驅動移入 ----
namespace {
struct RecoverSink : public ICamSink {
  uint32_t recoverEvents = 0;
  uint32_t lastAttempt = 0;
  uint32_t lastLimit = 0;
  void onStateChange(CamState, CamState) override {}
  void onFault(CamFault, uint32_t) override {}
  void onRecoverAttempt(uint32_t attempt, uint32_t limit) override {
    recoverEvents++;
    lastAttempt = attempt;
    lastLimit = limit;
  }
};

struct RecoverRig {
  Esp32CamSimDevice dev;
  Esp32CamCore core;
  RecoverSink sink;
  explicit RecoverRig(CamRole role) {
    core.configure(CamModel::XIAO_ESP32S3, role, 3, 20);
    dev.configure(CamModel::XIAO_ESP32S3, role);
    core.setLink(&dev);
    core.setSink(&sink);
    core.setSensorProbe(&dev);
  }
  // 一秒：1 個 1 Hz tick＋100 個 100 Hz tick
  void second() {
    core.tick1Hz();
    for (int k = 0; k < 100; ++k) {
      dev.advance();
      core.tick100Hz();
    }
  }
  void seconds(int n) {
    for (int i = 0; i < n; ++i) second();
  }
  bool waitState(CamState s, int maxSeconds = 20) {
    for (int i = 0; i < maxSeconds; ++i) {
      if (core.state() == s) return true;
      second();
    }
    return core.state() == s;
  }
  void faultByBusDown() {
    dev.setFault(Esp32CamSimFault::SILENT);
    EXPECT_TRUE(core.powerOn());
    EXPECT_TRUE(waitState(CamState::FAULT));
  }
};
}  // namespace

TEST(XiaoRecover, DefaultsByRole) {
  RecoverRig us(CamRole::US_CAM);
  EXPECT_TRUE(us.core.faultRecoverEnabled());
  RecoverRig ds(CamRole::DS_CAM);
  EXPECT_FALSE(ds.core.faultRecoverEnabled());
  EXPECT_EQ(+Esp32CamCore::kDefaultFaultRecoverK, 5u);  // 舊 OV7670 預設
  EXPECT_EQ(+Esp32CamCore::kDefaultFaultRecoverR, 3u);
}

TEST(XiaoRecover, UsCamRetriesEveryKTicksAndLatchesAfterR) {
  RecoverRig f(CamRole::US_CAM);
  f.faultByBusDown();
  // 保持斷線，每次重試都會再回到 FAULT
  for (uint32_t attempt = 1; attempt <= 3; ++attempt) {
    const uint32_t before = f.sink.recoverEvents;
    // 前 4 個 1 Hz tick 不重試
    for (int i = 0; i < 4; ++i) {
      f.core.tick1Hz();
      EXPECT_EQ(f.sink.recoverEvents, before);
      EXPECT_EQ(f.core.state(), CamState::FAULT);
    }
    f.core.tick1Hz();  // 第 K＝5 個 tick：重試
    EXPECT_EQ(f.sink.recoverEvents, before + 1);
    EXPECT_EQ(f.sink.lastAttempt, attempt);
    EXPECT_EQ(f.sink.lastLimit, 3u);
    EXPECT_EQ(f.core.state(), CamState::INIT);
    EXPECT_TRUE(f.waitState(CamState::FAULT));
  }
  // 再過 K 個 tick：鎖住，不再重試
  const uint32_t locked = f.sink.recoverEvents;
  for (int i = 0; i < 10; ++i) f.core.tick1Hz();
  EXPECT_EQ(f.sink.recoverEvents, locked);
  EXPECT_TRUE(f.core.recoverLatched());
  EXPECT_EQ(f.core.state(), CamState::FAULT);

  // 只有 RESET 清鎖
  f.dev.setFault(Esp32CamSimFault::NONE);
  f.core.reset();
  EXPECT_FALSE(f.core.recoverLatched());
  EXPECT_EQ(f.core.recoverAttempts(), 0u);
  EXPECT_TRUE(f.core.powerOn());
  EXPECT_TRUE(f.waitState(CamState::READY));
}

TEST(XiaoRecover, UsCamRecoversWhenFaultClears) {
  RecoverRig f(CamRole::US_CAM);
  f.faultByBusDown();
  f.dev.setFault(Esp32CamSimFault::NONE);
  for (int i = 0; i < 5; ++i) f.core.tick1Hz();
  EXPECT_EQ(f.sink.recoverEvents, 1u);
  EXPECT_TRUE(f.waitState(CamState::READY));
  EXPECT_EQ(f.core.fault(), CamFault::NONE);
  EXPECT_EQ(f.core.recoverAttempts(), 0u);  // 進 READY 後重試次數歸零
}

TEST(XiaoRecover, DsCamDoesNotRetryByDefault) {
  RecoverRig f(CamRole::DS_CAM);
  f.faultByBusDown();
  f.dev.setFault(Esp32CamSimFault::NONE);  // 就算恢復連線，也不自動重試
  for (int i = 0; i < 60; ++i) f.core.tick1Hz();
  EXPECT_EQ(f.sink.recoverEvents, 0u);
  EXPECT_EQ(f.core.state(), CamState::FAULT);
}

TEST(XiaoRecover, ExplicitSettingOverridesRole) {
  RecoverRig ds(CamRole::DS_CAM);
  ds.core.setFaultRecover(true, 5, 3);
  EXPECT_TRUE(ds.core.faultRecoverEnabled());
  RecoverRig us(CamRole::US_CAM);
  us.core.setFaultRecover(false, 5, 3);
  EXPECT_FALSE(us.core.faultRecoverEnabled());
  us.faultByBusDown();
  for (int i = 0; i < 30; ++i) us.core.tick1Hz();
  EXPECT_EQ(us.sink.recoverEvents, 0u);
  EXPECT_EQ(us.core.state(), CamState::FAULT);
  // 角色重新設定時，明確設定不被蓋掉
  us.core.configure(CamModel::XIAO_ESP32S3, CamRole::US_CAM, 3, 20);
  EXPECT_FALSE(us.core.faultRecoverEnabled());
}

TEST(XiaoRecover, CustomK) {
  RecoverRig f(CamRole::US_CAM);
  f.core.setFaultRecover(true, 2, 3);
  f.faultByBusDown();
  f.core.tick1Hz();
  EXPECT_EQ(f.sink.recoverEvents, 0u);
  f.core.tick1Hz();
  EXPECT_EQ(f.sink.recoverEvents, 1u);
}

// 回歸：未知 PID 在 US_CAM 預設（自動重試開）下，不可經由重試回到 INIT 而進 READY
TEST(XiaoRecover, UsCamUnknownPidStaysFaultAndNeverReady) {
  RecoverRig f(CamRole::US_CAM);
  EXPECT_TRUE(f.core.faultRecoverEnabled());
  f.dev.setSensorPid(0x1234);
  EXPECT_TRUE(f.core.powerOn());
  EXPECT_EQ(f.core.state(), CamState::FAULT);
  EXPECT_EQ(f.core.fault(), CamFault::ID_MISMATCH);
  for (int i = 0; i < 300; ++i) {
    f.second();
    ASSERT_NE(f.core.state(), CamState::READY) << "second " << i;
    ASSERT_EQ(f.core.state(), CamState::FAULT) << "second " << i;
  }
  EXPECT_EQ(f.core.fault(), CamFault::ID_MISMATCH);
  EXPECT_EQ(f.sink.recoverEvents, 0u);
  EXPECT_EQ(f.core.recoverAttempts(), 0u);
  EXPECT_FALSE(f.core.detectedSensorValid());
}

// 可重試的 fault：重試回到 INIT 時重新偵測感測器；PID 變成不認得 → FAULT／ID_MISMATCH，之後不再重試
TEST(XiaoRecover, RetryRedetectsSensorAndUnknownPidGoesIdMismatch) {
  RecoverRig f(CamRole::US_CAM);
  f.faultByBusDown();
  EXPECT_TRUE(f.core.detectedSensorValid());
  f.dev.setFault(Esp32CamSimFault::NONE);
  f.dev.setSensorPid(0x1234);  // 重試前感測器變成不認得
  for (int i = 0; i < 5; ++i) f.core.tick1Hz();
  EXPECT_EQ(f.sink.recoverEvents, 1u);
  EXPECT_EQ(f.core.state(), CamState::FAULT);
  EXPECT_EQ(f.core.fault(), CamFault::ID_MISMATCH);
  EXPECT_FALSE(f.core.detectedSensorValid());
  EXPECT_EQ(f.core.lastSensorPid(), 0x1234u);
  const uint32_t ev = f.sink.recoverEvents;
  for (int i = 0; i < 300; ++i) {
    f.second();
    ASSERT_NE(f.core.state(), CamState::READY) << "second " << i;
  }
  EXPECT_EQ(f.core.state(), CamState::FAULT);
  EXPECT_EQ(f.core.fault(), CamFault::ID_MISMATCH);
  EXPECT_EQ(f.sink.recoverEvents, ev);
}

// 可重試的 fault：重試時重新偵測，PID 認得 → 正常進 READY，偵測結果更新
TEST(XiaoRecover, RetryRedetectsSensorAndKnownPidReachesReady) {
  RecoverRig f(CamRole::US_CAM);
  f.faultByBusDown();
  f.dev.setFault(Esp32CamSimFault::NONE);
  f.dev.setSensorPid(CamSensorDetect::kOv3660Pid);
  for (int i = 0; i < 5; ++i) f.core.tick1Hz();
  EXPECT_EQ(f.sink.recoverEvents, 1u);
  EXPECT_TRUE(f.waitState(CamState::READY));
  EXPECT_TRUE(f.core.detectedSensorValid());
  EXPECT_EQ(f.core.detectedSensor(), CamSensor::OV3660);
}
