// ChuteCore host 測試（不需 F´）
#include "../ChuteCore.hpp"
#include <cstdio>
#include <vector>
using namespace ChuteServo;
static int g_fail = 0, g_cases = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

struct Hw : IChuteHw {
  int passAfter = 2; bool failNow = false; int n = 0;
  bool selfTestDone(bool& fail) override { fail = failNow; return !failNow && ++n >= passAfter; }
};
struct Sink : IChuteSink {
  uint16_t pwm = 0; int ready = 0, fault = 0, deployed = 0, already = 0, uv = 0, mismatch = 0;
  std::vector<DropReason> drops; FaultReason lastFault{};
  void pwmOut(uint16_t us) override { pwm = us; }
  void evEnterReady() override { ready++; }
  void evEnterFault(FaultReason r) override { fault++; lastFault = r; }
  void evCmdDropped(uint32_t, DropReason r) override { drops.push_back(r); }
  void evChuteDeployed(uint16_t) override { deployed++; }
  void evChuteAlreadyDeployed() override { already++; }
  void evUvSeen(UvState) override { uv++; }
  void evModelRoleMismatch(ServoModel, ServoRole) override { mismatch++; }
};
struct Rig {
  ChuteParams p; Hw hw; Sink sink; ChuteCore core{p, hw, sink};
  void run(int n) { for (int i = 0; i < n; i++) core.tick(); }
  void boot() { core.start(); run(5); }
  void cmd(uint32_t seq, uint8_t stage = kStageUs, bool valid = true) { ChuteCmd c; c.seq = seq; c.stage = stage; c.valid = valid; core.cmdIn(c); }
};

static void tHandshakeArming() {
  g_cases++; Rig r;
  CHECK(r.core.drvState() == DrvState::OFF);
  r.cmd(1); CHECK(r.sink.drops.size() == 1 && r.sink.drops.back() == DropReason::NOT_READY);  // 未啟動不開
  r.core.start(); CHECK(r.core.drvState() == DrvState::INIT);
  r.core.tick(); CHECK(r.core.drvState() == DrvState::SELFTEST);
  r.cmd(2); CHECK(r.sink.drops.back() == DropReason::NOT_READY && !r.core.deployed());  // 自測中不開
  r.run(3); CHECK(r.core.drvState() == DrvState::READY && r.sink.ready == 1);
  CHECK(r.sink.pwm == 1500 && r.core.pulse_us() == 1500);  // READY 後保持關閉位置
}
static void tTimerFire() {
  g_cases++; Rig r; r.boot();
  r.cmd(1);  // FlightMode 計時到了送來的 US 開傘命令
  CHECK(r.core.deployed() && r.sink.deployed == 1 && r.sink.pwm == 2000 && r.core.pulse_us() == 2000);
  r.run(5000); CHECK(r.sink.pwm == 2000 && r.core.deployed());  // 開了就保持，不回關
}
static void tOnceOnly() {
  g_cases++; Rig r; r.boot();
  r.cmd(1);
  r.cmd(2); r.cmd(3); r.cmd(4);
  CHECK(r.sink.deployed == 1 && r.sink.already == 1);  // 重複命令只記第一筆
  r.cmd(3); CHECK(r.sink.drops.back() == DropReason::SEQ);  // 舊 seq 丟棄
  CHECK(r.sink.pwm == 2000);
}
static void tRejects() {
  g_cases++; Rig r; r.boot();
  r.cmd(1, kStageUs, false); CHECK(r.sink.drops.back() == DropReason::INVALID && !r.core.deployed());
  r.cmd(2, kStageDs, true); CHECK(r.sink.drops.back() == DropReason::WRONG_STAGE && !r.core.deployed());
  r.cmd(3); CHECK(r.core.deployed());
}
static void tFaults() {
  g_cases++; { Rig r; r.p.model = ServoModel::MG92B; r.core.configure(r.p); r.boot();
    CHECK(r.core.drvState() == DrvState::FAULT && r.sink.mismatch == 1 && r.sink.lastFault == FaultReason::MODEL_ROLE_MISMATCH);
    r.cmd(1); CHECK(!r.core.deployed() && r.sink.drops.back() == DropReason::FAULT_HOLD && r.sink.pwm == 1500); }
  g_cases++; { Rig r; r.p.role = ServoRole::GIMBAL; r.core.configure(r.p); r.boot();
    CHECK(r.core.drvState() == DrvState::FAULT && r.sink.mismatch == 1); }
  g_cases++; { Rig r; r.p.role = ServoRole::TAIL; r.core.configure(r.p); r.boot();
    CHECK(r.core.drvState() == DrvState::FAULT && r.sink.mismatch == 1); }
  g_cases++; { Rig r; r.hw.failNow = true; r.boot(); CHECK(r.core.drvState() == DrvState::FAULT && r.sink.lastFault == FaultReason::SELFTEST_FAIL); }
  g_cases++; { Rig r; r.hw.passAfter = 100000; r.core.start(); r.run(1100);
    CHECK(r.core.drvState() == DrvState::FAULT && r.sink.lastFault == FaultReason::SELFTEST_TIMEOUT); }
  g_cases++; { Rig r; r.p.open_us = r.p.closed_us; r.core.configure(r.p); r.boot();  // 開關同一個脈寬 → 設定錯
    CHECK(r.core.drvState() == DrvState::FAULT && r.sink.lastFault == FaultReason::SELFTEST_FAIL); }
  g_cases++; { Rig r; r.p.open_us = 2300; r.core.configure(r.p); r.boot();  // 超出 1000–2000
    CHECK(r.core.drvState() == DrvState::FAULT); }
}
static void tParamsAndUv() {
  g_cases++; Rig r; r.p.open_us = 1000; r.core.configure(r.p); r.boot();  // 反方向：開 = 1000
  CHECK(r.sink.pwm == 1500);
  r.core.uvIn(UvState::UV_CRITICAL); r.core.uvIn(UvState::UV_CRITICAL);
  CHECK(r.sink.uv == 1);  // 只在改變時記
  r.cmd(1); CHECK(r.core.deployed() && r.sink.pwm == 1000);  // 欠壓不擋開傘
}

int main() {
  tHandshakeArming(); tTimerFire(); tOnceOnly(); tRejects(); tFaults(); tParamsAndUv();
  std::printf("%s: ChuteCore %d cases, %d failures\n", g_fail ? "FAILED" : "PASSED", g_cases, g_fail);
  return g_fail ? 1 : 0;
}
