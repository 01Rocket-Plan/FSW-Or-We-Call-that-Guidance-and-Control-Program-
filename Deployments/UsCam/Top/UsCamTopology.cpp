// ======================================================================
// \title  UsCamTopology.cpp
// \brief  拓樸建立：F´ v4.4.1 部署範本＋100 Hz／1 Hz 速率群組
// ======================================================================
#include "Deployments/UsCam/Top/UsCamTopologyAc.hpp"

namespace UsCam {

// 基準時鐘 1 ms；除數：100 Hz、1 Hz（順序＝Ports_RateGroups）
const Fw::TimeInterval rateGroupInterval(0, 1000);
Svc::RateGroupDriver::DividerSet rateGroupDivisorsSet{{{10, 0}, {1000, 0}}};

Svc::ActiveRateGroup::ContextArray rg100HzContext(0);
Svc::ActiveRateGroup::ContextArray rg1HzContext(0);

enum TopologyConstants {
  COMM_PRIORITY = 34,
};

void configureTopology() {
  rateGroupDriver.configure(rateGroupDivisorsSet);
  rg100Hz.configure(rg100HzContext);
  rg1Hz.configure(rg1HzContext);
  FileHandling::prmDb.configure("UsCamPrmDb.dat");
  // 上級相機：XIAO ESP32S3，角色 US_CAM（與下級共用 Esp32CamSim）
  usCam.configureIdentity(Components::CamModel::XIAO_ESP32S3, Components::CamRole::US_CAM);
  // SIL 沒有 UsMcu 送 CamLink 指令：開機自動上電一次、READY 後自動開始擷取一次（同 DsCam）
  usCam.configureSil(true, true);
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
  tearDownComponents(state);
  deinitComponents(state);
}

}  // namespace UsCam
