// ======================================================================
// \title  DsMcuTopology.cpp
// \brief  拓樸建立：F´ v4.4.1 部署範本＋1 kHz／100 Hz／1 Hz 速率群組
// ======================================================================
#include "Deployments/DsMcu/Top/DsMcuTopologyAc.hpp"
#include "Components/MCU/Platform/Esp32S3Pins.hpp"  // M1：ESP32-S3 腳位表（本部署選 DsMcu）
#include <Components/Gnss/GnssDriver/GnssPins.hpp>
#include <Fw/Logger/Logger.hpp>

namespace DsMcu {

// M1：確認本部署選到的是 DsMcu 腳位表（編譯期）
static_assert(Mcu::Esp32S3::kBoardStage == Mcu::Esp32S3::Stage::DS, "DsMcu 應選 DsMcu 腳位表");

// 基準時鐘 1 ms；除數：1 kHz、100 Hz、1 Hz（順序＝Ports_RateGroups）
const Fw::TimeInterval rateGroupInterval(0, 1000);
Svc::RateGroupDriver::DividerSet rateGroupDivisorsSet{{{1, 0}, {10, 0}, {1000, 0}}};

Svc::ActiveRateGroup::ContextArray rg1kHzContext(0);
Svc::ActiveRateGroup::ContextArray rg100HzContext(0);
Svc::ActiveRateGroup::ContextArray rg1HzContext(0);

enum TopologyConstants {
  COMM_PRIORITY = 34,
};

// [FM-20] 重啟恢復的管線端動作（Issue #81）：只做「舵機回中、清過期佇列、積分歸零」。
// 不碰 FlightMode 狀態、分離／開傘脈衝與計時、NvFlags 閂鎖（見 FlightModeCore.hpp）。
// 這裡不是新連線：只是拓樸建立時把幾個元件的公開函式綁給 FlightMode。
class DsRecoveryHooks final : public Mcu::IRecoveryHooks {
 public:
  void centerServos() override {
    controller.recoveryCenter();     // 控制端：丟掉過期 StateOut，下一拍鎖中位
    actuatorMgr.flushServoStale();   // 作動端：丟掉過期舵機命令與速率限制狀態（分離路不動）
  }
  void flushQueues() override {
    estimator.flushStale();          // 中位數視窗、過期 IMU／氣壓樣本
    controller.flushStale();
  }
  void clearIntegrators() override { estimator.clearAccumulators(); }
};
DsRecoveryHooks recoveryHooks;

void configureTopology() {
  // ESP32-S3：DsMcu GNSS 使用 UART1，GPIO17 TX、GPIO18 RX（docs/hardware/PINMAP.md）。
  // Linux SIL 不開硬體。初始化失敗時 GNSS 驅動會進 FAULT，其餘系統照常啟動。
  if (!gnssDriver.configureHardware(Gnss::kDsMcuUart)) {
    Fw::Logger::log("DsMcu gnssDriver UART1 init failed\n");
  }
  rateGroupDriver.configure(rateGroupDivisorsSet);
  rg1kHz.configure(rg1kHzContext);
  rg100Hz.configure(rg100HzContext);
  rg1Hz.configure(rg1HzContext);
  FileHandling::prmDb.configure("DsMcuPrmDb.dat");
  flightMode.setDeploymentRole(Mcu::FmRole::DS);
  // [FM-20] 上次重開原因交給 FlightMode（異常重開 → 管線清空後重算）。要在 platform.setHal（ESP32）之後。
  flightMode.setResetCause(platform.resetCause());
  flightMode.setRecoveryHooks(&recoveryHooks);
}

void setupTopology(const TopologyState& state) {
  initComponents(state);
  setBaseIds();
  connectComponents();
  regCommands();
  configComponents(state);
  if (state.hostname != nullptr && state.port != 0) {
    comDriver.configure(state.hostname, state.port);
  }
  configureTopology();
  readParameters();
  loadParameters();
  dsBreakwire.configureGpio(flightMode.dsBreakwireGpio());
  // 異常重開且 NvFlags 已記錄離台 → 斷線直接持續拉低（Phase 2）；正常上電清除離台紀錄
  dsBreakwire.configureBoot(platform.resetCause());
  startTasks(state);
  if (state.hostname != nullptr && state.port != 0) {
    Os::TaskString name("ReceiveTask");
    comDriver.start(name, COMM_PRIORITY, Default::STACK_SIZE);
  }
}

void startRateGroups() { timer.startTimer(rateGroupInterval); }

void stopRateGroups() { timer.quit(); }

void teardownTopology(const TopologyState& state) {
  stopTasks(state);
  freeThreads(state);
  comDriver.stop();
  (void)comDriver.join();
  Fw::Logger::log("DsMcu dsBreakwire gpio=%u samples=%u usGo=%u phase=%u validHalves=%u\n",
                  static_cast<unsigned>(dsBreakwire.gpio()),
                  static_cast<unsigned>(dsBreakwire.sampleCount()),
                  static_cast<unsigned>(dsBreakwire.usGo() ? 1 : 0),
                  static_cast<unsigned>(dsBreakwire.phase()),
                  static_cast<unsigned>(dsBreakwire.totalValidHalves()));
  tearDownComponents(state);
  deinitComponents(state);
}

}  // namespace DsMcu
