// ======================================================================
// \title  UsMcuTopology.cpp
// \brief  拓樸建立：F´ v4.4.1 部署範本＋1 kHz／100 Hz／1 Hz 速率群組
// ======================================================================
#include "Deployments/UsMcu/Top/UsMcuTopologyAc.hpp"
#include "Components/MCU/Platform/Esp32S3Pins.hpp"  // M1：ESP32-S3 腳位表（本部署選 UsMcu）
#include <Fw/Logger/Logger.hpp>

namespace UsMcu {

// M1：確認本部署選到的是 UsMcu 腳位表（編譯期）
static_assert(Mcu::Esp32S3::kBoardStage == Mcu::Esp32S3::Stage::US, "UsMcu 應選 UsMcu 腳位表");

// 基準時鐘 1 ms；除數：1 kHz、100 Hz、1 Hz（順序＝Ports_RateGroups）
const Fw::TimeInterval rateGroupInterval(0, 1000);
Svc::RateGroupDriver::DividerSet rateGroupDivisorsSet{{{1, 0}, {10, 0}, {1000, 0}}};

Svc::ActiveRateGroup::ContextArray rg1kHzContext(0);
Svc::ActiveRateGroup::ContextArray rg100HzContext(0);
Svc::ActiveRateGroup::ContextArray rg1HzContext(0);

enum TopologyConstants {
  COMM_PRIORITY = 34,
};

void configureTopology() {
  rateGroupDriver.configure(rateGroupDivisorsSet);
  rg1kHz.configure(rg1kHzContext);
  rg100Hz.configure(rg100HzContext);
  rg1Hz.configure(rg1HzContext);
  FileHandling::prmDb.configure("UsMcuPrmDb.dat");
  flightMode.setDeploymentRole(Mcu::FmRole::US);
  // [FM-20] 上次重開原因交給 FlightMode（異常重開 → 重啟恢復；UsMcu 沒有估態／控制／作動，沒有管線端動作）。要在 platform.setHal（ESP32）之後。
  flightMode.setResetCause(platform.resetCause());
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
  // [FM-18b] 以 FlightMode FPP 參數 usBreakwireGpio（預設 GPIO21）設定斷線輸入腳位（ESP32 讀硬體、SIL 用預設連著模擬）
  usBreakwire.configureGpio(flightMode.usBreakwireGpio());
  startTasks(state);
  // 飛行紀錄器開機即開始收／寫（不靠 GDS START）。CARD_ROLE 設為 US_LOG。
  // 放在 startTasks 之後，EnterReady 事件才進 logger 任務。
  if (!sdLogger.startLogging(Components::SdCardRole::US_LOG)) {
    Fw::Logger::log("UsMcu sdLogger.startLogging failed\n");
  }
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
  Fw::Logger::log("UsMcu sdLogger writeCount=%u dropCount=%u sdBusyCount=%u mediaBytes=%lu\n",
                  sdLogger.writeCount(), sdLogger.dropCount(), sdLogger.sdBusyCount(),
                  static_cast<unsigned long>(sdLogger.media().image().size()));
  Fw::Logger::log("UsMcu usBreakwire gpio=%u samples=%u phase=%u driveLowCount=%u flightMode discreteCount=%u\n",
                  static_cast<unsigned>(usBreakwire.gpio()),
                  static_cast<unsigned>(usBreakwire.sampleCount()),
                  static_cast<unsigned>(usBreakwire.phase()),
                  static_cast<unsigned>(usBreakwire.driveLowCount()),
                  static_cast<unsigned>(flightMode.discreteCount()));
  tearDownComponents(state);
  deinitComponents(state);
}

}  // namespace UsMcu
