// FlightModeCore 主機測試：SSS sss/selftest/test_flight_mode.py 的檢查站（CP-*）移植，
// 加上 repo 差異（發射架安檢 FM-03、架點火證據 FM-08、臍帶拔脫）的案例。
// 分離開關、著地接觸用模擬值餵（SIL 不需要硬體）。
#include "Components/MCU/FlightMode/FlightModeCore.hpp"
#include "Components/MCU/FlightMode/BreakwireDriver/BreakwireHal.hpp"

#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <limits>

using namespace Mcu;

static int g_fail = 0;
#define CHECK(c, msg)                                      \
  do {                                                     \
    if (!(c)) {                                            \
      std::printf("  FAIL %s (line %d)\n", msg, __LINE__); \
      ++g_fail;                                            \
    }                                                      \
  } while (0)

namespace {

struct Sim {
  FlightModeCore c;
  FmInputs in;
  FmGroundCmd cmd;
  FmOutputs o;
  double t = 0.0;
  int nSep = 0, nChuteDs = 0, nChuteUs = 0, nSide = 0;
  int ev[32] = {};
  uint8_t lastMask = 0;
  double tSep = -1, tChuteDs = -1, tChuteUs = -1;

  explicit Sim(FmRole r = FmRole::DS) {
    c.setRole(r);
    in.imu_fresh = in.haveState = true;
  }
  void step(int n = 1) {
    for (int k = 0; k < n; ++k) {
      in.t_s = t;
      c.tick(in, cmd, o);
      cmd = FmGroundCmd();  // 地面指令單拍
      for (int i = 0; i < o.nEvents; ++i) ++ev[static_cast<int>(o.events[i])];
      if (o.sepFire) { ++nSep; lastMask = o.sepMask; if (tSep < 0) tSep = t; }
      if (o.chuteDs) { ++nChuteDs; if (tChuteDs < 0) tChuteDs = t; }
      if (o.chuteDsSide) ++nSide;
      if (o.chuteUs) { ++nChuteUs; if (tChuteUs < 0) tChuteUs = t; }
      t = std::round((t + 1e-3) * 1e6) / 1e6;  // 不累積浮點誤差
    }
  }
  // 臍帶插著、架有收到箭、架在某狀態
  void pad(uint8_t st, uint8_t extraFlags = 0, float cd = 0.0f) {
    in.padLinkOk = true;
    in.padState = st;
    in.padFlags = static_cast<uint8_t>(FmPad::FLAG_ROCKET_LINK_OK | extraFlags);
    in.padCountdown_s = cd;
  }
  void umbilicalGone() { in.padLinkOk = false; }  // 臍帶拔脫 → UmbilicalLink 標 linkOk=false
  FmMode ds() const { return c.state().ds; }
  int n(FmEvent e) const { return ev[static_cast<int>(e)]; }
};

const float kDeg = 3.14159265f / 180.0f;

// 推到 ARMED
void toArmed(Sim& s) {
  s.pad(FmPad::ARMED);
  s.step();
}

}  // namespace

// ---------------------------------------------------------------- FM-03／07
static void cpInterlock() {
  std::printf("CP-INTERLOCK（架安檢）\n");
  {
    Sim s;
    s.pad(FmPad::SAFE);
    s.step(20);
    CHECK(s.ds() == FmMode::PAD_IDLE, "架 SAFE 不得 ARMED");
  }
  {
    Sim s;
    s.pad(FmPad::ARMED);
    s.in.padLinkOk = false;
    s.step(20);
    CHECK(s.ds() == FmMode::PAD_IDLE, "架狀態過期不得 ARMED");
  }
  {
    Sim s;
    s.pad(FmPad::ARMED);
    s.in.padFlags = 0;  // 架沒收到箭
    s.step(20);
    CHECK(s.ds() == FmMode::PAD_IDLE, "架沒收到箭（ROCKET_LINK_OK=0）不得 ARMED");
  }
  {
    Sim s;
    s.pad(FmPad::IGNITION, FmPad::FLAG_IGNITER_ON);
    s.in.padFlags = FmPad::FLAG_IGNITER_ON;  // 架點火但箭不在流程（不該發生）
    s.in.accel_u_mps2 = 30.0f;
    s.step(100);
    CHECK(s.ds() == FmMode::PAD_IDLE, "PAD_IDLE 看到點火不得 LIFTOFF");
    CHECK(s.n(FmEvent::DROP_FIRE) > 0, "PAD_IDLE 看到點火要記 DROP_FIRE");
  }
  {
    Sim s;
    toArmed(s);
    CHECK(s.ds() == FmMode::ARMED, "架 ARMED＋鏈路新 → ARMED");
    s.pad(FmPad::COUNTDOWN, 0, 20.0f);
    s.step(100);
    CHECK(s.ds() == FmMode::ARMED, "倒數中維持 ARMED");
    s.pad(FmPad::SAFE);  // 架任一紅燈／ABORT／DISARM
    s.step();
    CHECK(s.ds() == FmMode::PAD_IDLE, "架退 SAFE → PAD_IDLE");
  }
  {
    Sim s;
    toArmed(s);
    s.pad(FmPad::COUNTDOWN, 0, 0.5f);  // 還沒到最後一幀
    s.step(10);
    s.umbilicalGone();
    s.step();
    CHECK(s.ds() == FmMode::PAD_IDLE, "點火前臍帶斷 → PAD_IDLE");
  }
}

// ---------------------------------------------------------------- FM-08／08b
static void cpHangfire() {
  std::printf("CP-HANGFIRE\n");
  {
    Sim s;
    toArmed(s);
    s.pad(FmPad::IGNITION, FmPad::FLAG_IGNITER_ON);
    s.in.accel_u_mps2 = 0.0f;
    s.step(1100);
    CHECK(s.ds() == FmMode::HANGFIRE, "點火 1 s 沒離台 → HANGFIRE");
    CHECK(!s.c.state().motor_on, "HANGFIRE motor_on=false");
    s.step(10);
    CHECK(s.ds() == FmMode::HANGFIRE && s.n(FmEvent::DROP_FIRE) > 0, "HANGFIRE 不重試、記 DROP_FIRE");
    CHECK(s.nSep == 0 && s.nChuteDs == 0, "HANGFIRE 不分離不開傘");
  }
  {
    Sim s;
    toArmed(s);
    s.pad(FmPad::IGNITION, FmPad::FLAG_IGNITER_ON);
    s.step(30);
    s.pad(FmPad::HANG_FIRE);  // 架判定沒推力
    s.step();
    CHECK(s.ds() == FmMode::HANGFIRE, "架回報 HANG_FIRE → 立刻 HANGFIRE");
  }
  {
    Sim s;
    toArmed(s);
    s.pad(FmPad::IGNITION, FmPad::FLAG_IGNITER_ON);
    s.step(30);
    s.pad(FmPad::HOLD_ABORT);  // 有推力但沒鬆（LATE_RELEASE）
    s.step();
    CHECK(s.ds() == FmMode::HANGFIRE, "架回報 HOLD_ABORT → HANGFIRE");
  }
}

// ---------------------------------------------------------------- FM-08：倒數最後一幀＋臍帶拔脫
static void cpFinalCountdown() {
  std::printf("CP-FINAL-COUNT（臍帶 10 Hz，點火幀可能收不到）\n");
  {
    Sim s;
    toArmed(s);
    s.pad(FmPad::COUNTDOWN, 0, 0.1f);  // 最後一幀
    s.step();
    CHECK(s.c.state().fire_latched, "倒數剩 0.1 s → 先閂 FIRE");
    CHECK(std::fabs(s.c.state().t_fire_s - (s.t - 1e-3 + 0.1)) < 1e-6, "t_fire＝推回的 T=0");
    s.step(99);    // T=0 前沒有新幀
    s.umbilicalGone();  // 點火幀沒到就被拔掉
    s.in.accel_u_mps2 = 30.0f;
    s.step(40);
    CHECK(s.ds() == FmMode::BOOST_PASSIVE || s.ds() == FmMode::LIFTOFF, "臍帶拔脫照樣偵測離台");
  }
  {
    Sim s;
    toArmed(s);
    s.pad(FmPad::COUNTDOWN, 0, 0.1f);
    s.step();
    s.pad(FmPad::SAFE);  // 最後一刻中止
    s.step();
    CHECK(s.ds() == FmMode::PAD_IDLE && !s.c.state().fire_latched, "最後一幀後架 SAFE → PAD_IDLE、解閂");
  }
  {
    Sim s;
    toArmed(s);
    s.pad(FmPad::COUNTDOWN, 0, 0.1f);
    s.step();
    s.umbilicalGone();
    s.in.accel_u_mps2 = 0.0f;  // 根本沒點
    s.step(1200);
    CHECK(s.ds() == FmMode::HANGFIRE, "閂了但沒離台、臍帶也斷 → T+1 s HANGFIRE");
  }
}

// ---------------------------------------------------------------- 預設計時常數（Edward 授權改值：#73 下級、#79 上級）
static void cpParamDefaults() {
  std::printf("CP-PARAM-DEFAULTS（t_sep_backup_s／t_chute_ds_s／t_chute_us_s）\n");
  const FmParams p;
  CHECK(std::fabs(p.t_sep_backup_s - 3.0f) < 1e-6f, "t_sep_backup_s 預設 3.0");
  CHECK(std::fabs(p.t_chute_ds_s - 1.1f) < 1e-6f, "t_chute_ds_s 預設 1.1");
  CHECK(std::fabs(p.t_chute_us_s - 1.5f) < 1e-6f, "t_chute_us_s 預設 1.5");
  CHECK(std::fabs(p.t_us_sep_lock_s - 1.20f) < 1e-6f, "t_us_sep_lock_s 預設 1.20");
  CHECK(std::fabs(p.t_us_sep_lock1_s - 3.40f) < 1e-6f, "t_us_sep_lock1_s 預設 3.40");
  CHECK(std::fabs(p.t_us_backup_s - 12.5f) < 1e-6f, "t_us_backup_s 預設 12.5");
  CHECK(std::fabs(p.a_us_sep_spike_mps2 - 15.0f) < 1e-6f, "a_us_sep_spike_mps2 預設 15.0");
  CHECK(std::fabs(p.t_us_sep_window_s - 0.150f) < 1e-6f, "t_us_sep_window_s 預設 0.150");
  CHECK(std::fabs(p.t_us_bw_debounce_s - 0.020f) < 1e-6f, "t_us_bw_debounce_s 預設 0.020");
  CHECK(p.t_us_sep_lock_s < p.t_us_sep_lock1_s && p.t_us_sep_lock1_s < p.t_us_backup_s,
        "T_lock < T_Lock1 < T_Lock2");
}

// ---------------------------------------------------------------- 標稱剖面 FM-07→12
static void cpNominal() {
  std::printf("CP-NOMINAL（ARMED → 點火 → 助推 → 滑翔 → 3 s 分離 → 開傘 → 落地）\n");
  Sim s;
  toArmed(s);
  s.pad(FmPad::COUNTDOWN, 0, 1.0f);
  s.step(900);
  s.pad(FmPad::IGNITION, FmPad::FLAG_IGNITER_ON);
  s.step(21);  // 架 T+21 ms 鬆夾持
  s.pad(FmPad::RELEASED, FmPad::FLAG_IGNITER_ON | FmPad::FLAG_THRUST_CONFIRMED | FmPad::FLAG_CLAMP_RELEASED);
  float v = 0.0f;
  double tLift = -1, tActive = -1, tCoast = -1, tDescent = -1, tLanded = -1;
  for (int k = 0; k < 20000; ++k) {
    const bool burning = k < 1200;
    s.in.accel_u_mps2 = burning ? 30.0f : -9.8f;
    v += s.in.accel_u_mps2 * 1e-3f;
    s.in.v_est_mps = std::fabs(v);
    if (k == 60) s.umbilicalGone();  // 離軌拔臍帶
    if (s.tSep > 0 && s.t >= s.tSep + 0.030) s.in.sep_switch_open = true;  // 模擬：舵機放開 30 ms 後開關斷
    if (s.ds() == FmMode::LS_CHUTE && s.t >= s.tChuteDs + 5.0) s.in.contact_ds = true;  // 模擬：開傘 5 s 後著地
    const FmMode before = s.ds();
    s.step();
    if (before != s.ds()) {
      if (s.ds() == FmMode::LIFTOFF) tLift = s.t;
      if (s.ds() == FmMode::BOOST_ACTIVE) tActive = s.t;
      if (s.ds() == FmMode::COAST) tCoast = s.t;
      if (s.ds() == FmMode::LS_DESCENT) tDescent = s.t;
      if (s.ds() == FmMode::LS_LANDED) tLanded = s.t;
    }
  }
  CHECK(tLift > 0, "有 LIFTOFF");
  CHECK(tActive > 0 && tActive - tLift >= 0.1 - 2e-3, "BOOST_ACTIVE 不早於 t_passive_min");
  CHECK(tCoast > 0, "有 COAST");
  CHECK(s.nSep == 1, "分離恰一次");
  CHECK(s.lastMask == kFmSepMaskAll, "mask＝三顆 0x07");
  CHECK(std::fabs((s.tSep) - (tCoast - 1e-3) - 3.0) <= 2e-3, "進 COAST 後 3 s 分離");
  CHECK(tDescent > s.tSep, "開關斷 → LS_DESCENT");
  CHECK(s.nChuteDs == 1 && std::fabs(s.tChuteDs - s.tSep - 1.1) <= 2e-3, "分離下令後 1.1 s 開傘、只一次");
  CHECK(s.nSide == 0, "標稱不是側傘");
  CHECK(tLanded > 0 && s.ds() == FmMode::LS_LANDED, "著地 → LS_LANDED");
  CHECK(!s.c.state().us_chute_inhibit, "標稱不禁上級傘");
  CHECK(s.c.state().abort_done == false, "標稱不中止");
}

// ---------------------------------------------------------------- FM-12
static void cpInhibitSep() {
  std::printf("CP-INHIBIT-SEP\n");
  Sim s;
  FmState st;
  st.ds = FmMode::COAST;
  st.t_coast_s = 0.0;
  st.t_liftoff_s = -1.0;
  s.c.setStateForTest(st);
  s.in.sep_ok = true;
  s.in.accel_u_mps2 = -9.8f;
  s.step(800);  // t = 0 .. 0.799
  CHECK(s.nSep == 0 && s.ds() == FmMode::COAST, "抑制窗內不分離");
  s.step(2);
  CHECK(s.nSep == 1 && std::fabs(s.tSep - 0.8) <= 1.5e-3, "抑制窗滿（sep_ok）→ 分離（±1 拍）");
}

static void cpBackupSep() {
  std::printf("CP-BACKUP-SEP（3 s）\n");
  Sim s;
  FmState st;
  st.ds = FmMode::COAST;
  st.t_coast_s = 0.0;
  s.c.setStateForTest(st);
  s.in.accel_u_mps2 = -9.8f;
  s.step(2999);
  CHECK(s.nSep == 0, "3 s 前不分離");
  s.step(10);
  CHECK(s.nSep == 1 && std::fabs(s.tSep - 3.0) <= 2e-3, "COAST 後 3 s 分離");
}

static void cpNoEarlySep() {
  std::printf("CP-NO-EARLY-SEP\n");
  Sim s;
  FmState st;
  st.ds = FmMode::BOOST_ACTIVE;
  st.t_liftoff_s = 0.0;
  st.motor_on = true;
  s.c.setStateForTest(st);
  s.in.sep_ok = true;
  s.in.accel_u_mps2 = 20.0f;
  s.step(500);
  CHECK(s.nSep == 0, "BOOST_ACTIVE 不分離");
}

// ---------------------------------------------------------------- FM-06
static void cpAbortD12() {
  std::printf("CP-ABORT-D12\n");
  Sim s;
  FmState st;
  st.ds = FmMode::BOOST_ACTIVE;
  st.t_liftoff_s = 0.0;
  st.motor_on = true;
  s.c.setStateForTest(st);
  s.t = 0.20;
  s.in.tilt_rad = 31.0f * kDeg;
  s.in.accel_u_mps2 = -1.0f;
  s.step(1201);
  CHECK(s.ds() == FmMode::ABORT, "傾角 31° 持續 1 s → ABORT");
  CHECK(!s.c.state().motor_on, "中止 motor_on=false");
  CHECK(s.nSep == 1 && s.nChuteDs == 1, "中止：分離＋開傘各一次");
  CHECK(s.o.authority == FmAuthority::LOCKED_CENTER, "中止舵權 LOCKED_CENTER");
  CHECK(s.c.state().us_chute_inhibit, "中止禁上級傘");
}

static void cpAbortTipoff() {
  std::printf("CP-ABORT-TIPOFF（離台 200 ms 內不算）\n");
  Sim s;
  FmState st;
  st.ds = FmMode::BOOST_PASSIVE;
  st.t_liftoff_s = 0.0;
  s.c.setStateForTest(st);
  s.in.rate_rads = 200.0f * kDeg;
  s.step(199);
  CHECK(s.c.state().t_rate_s == 0.0f, "tip-off 窗內不累計");
}

static void cpWatchdog() {
  std::printf("CP-WATCHDOG（離台 20 s 仍在 COAST）\n");
  Sim s;
  FmState st;
  st.ds = FmMode::COAST;
  st.t_liftoff_s = 0.0;
  st.t_coast_s = 19.9;  // 3 s 分離還沒到
  s.c.setStateForTest(st);
  s.t = 19.95;
  s.step(60);
  CHECK(s.ds() == FmMode::ABORT, "看門狗 → ABORT");
}

// ---------------------------------------------------------------- FM-04
static void cpCmdWhitelist() {
  std::printf("CP-CMD-WHITELIST\n");
  Sim s;
  FmState st;
  st.ds = FmMode::BOOST_ACTIVE;
  st.t_liftoff_s = 0.0;
  s.c.setStateForTest(st);
  s.t = 1.0;
  s.cmd.override_ = true;
  s.step();
  CHECK(s.ds() == FmMode::BOOST_ACTIVE && s.n(FmEvent::REJECT_OVERRIDE) == 1, "飛行中 override 拒絕");
  s.cmd.abortValid = true;
  s.step();
  CHECK(s.ds() == FmMode::ABORT, "已驗證 ABORT → ABORT");
  s.cmd.abortValid = true;
  s.step();
  CHECK(s.n(FmEvent::REJECT_ABORT) == 1 && s.nSep == 1, "第二次 ABORT 拒絕、分離只一次");
  s.cmd.gimbal_ds = true;
  s.step();
  CHECK(s.n(FmEvent::DROP_GIMBAL_DS) == 1, "下級雲台丟棄");
}

static void cpPadAbortIgnored() {
  std::printf("CP-PAD-ABORT（墊上 ABORT 不受理，走架）\n");
  Sim s;
  toArmed(s);
  s.cmd.abortValid = true;
  s.step();
  CHECK(s.ds() == FmMode::ARMED && s.nSep == 0, "墊上 ABORT 不分離（中止由架處理）");
}

static void cpIllegalTrans() {
  std::printf("CP-ILLEGAL-TRANS\n");
  Sim s;
  s.cmd.requestMode = static_cast<int>(FmMode::SEPARATED);
  s.step();
  CHECK(s.ds() == FmMode::PAD_IDLE && s.n(FmEvent::REJECT_TRANS) == 1, "非法 request_mode 拒絕");
  s.cmd.requestMode = static_cast<int>(FmMode::ARMED);
  s.step();
  CHECK(s.ds() == FmMode::PAD_IDLE && s.n(FmEvent::REJECT_TRANS) == 1, "合法 request_mode 也不切");
}

// ---------------------------------------------------------------- FM-14／16
static void cpChuteDs() {
  std::printf("CP-CHUTE-DS（FM-14／16 邏輯）\n");
  {
    Sim s;
    FmState st;
    st.ds = FmMode::LS_DESCENT;
    st.t_sep_cmd_s = 0.0;
    st.sep_fired = true;
    s.c.setStateForTest(st);
    s.in.accel_u_mps2 = 10.0f;  // accel_high
    s.step(3500);
    CHECK(s.nChuteDs == 0, "accel_high 抑制開傘");
    s.in.accel_u_mps2 = -9.8f;
    s.step();
    CHECK(s.nChuteDs == 1 && s.ds() == FmMode::LS_CHUTE, "加速度降下 → 開傘、LS_CHUTE");
  }
  {
    Sim s;
    FmState st;
    st.ds = FmMode::SEP_FAIL;
    st.t_sep_cmd_s = 0.0;
    st.sep_fired = true;
    s.c.setStateForTest(st);
    s.step(1099);
    CHECK(s.nChuteDs == 0, "1.1 s 前不開側傘");
    s.step(10);
    CHECK(s.nChuteDs == 1 && s.nSide == 1 && std::fabs(s.tChuteDs - 1.1) <= 2e-3, "SEP_FAIL 1.1 s 側傘");
    CHECK(s.ds() == FmMode::SEP_FAIL && s.n(FmEvent::SIDE_CHUTE) == 1, "模式留在 SEP_FAIL");
  }
}

// ---------------------------------------------------------------- FM-02 舵權
static void cpImuStale() {
  std::printf("CP-IMU-STALE\n");
  Sim s;
  FmState st;
  st.ds = FmMode::BOOST_ACTIVE;
  st.t_liftoff_s = 0.0;
  s.c.setStateForTest(st);
  s.t = 0.1;
  s.step();
  CHECK(s.o.authority == FmAuthority::CLOSED_LOOP, "BOOST_ACTIVE 閉環");
  s.in.imu_fresh = false;
  s.step(21);  // 20 ms（float 累加差一拍以內）
  CHECK(s.o.authority == FmAuthority::CENTER, "IMU 停 20 ms → CENTER");
  s.in.imu_fresh = true;
  s.step();
  CHECK(s.o.authority == FmAuthority::CLOSED_LOOP, "IMU 恢復 → 閉環");
}

// ---------------------------------------------------------------- 墊上安全
static void cpPadSafe() {
  std::printf("CP-PAD-SAFE（沒有架狀態：最壞輸入 60 s 不離開 PAD_IDLE）\n");
  Sim s;
  s.in.sep_switch_open = s.in.sep_ok = s.in.contact_ds = s.in.contact_us = true;
  s.in.accel_u_mps2 = 100.0f;
  s.in.tilt_rad = 3.0f;
  s.in.rate_rads = 50.0f;
  for (int k = 0; k < 60000; ++k) {
    s.cmd.abortValid = s.cmd.override_ = true;
    s.step();
  }
  CHECK(s.ds() == FmMode::PAD_IDLE && s.nSep == 0 && s.nChuteDs == 0, "墊上不轉移、不分離、不開傘");
}


// ---------------------------------------------------------------- FM-13：分離失敗
static void cpSepFail() {
  std::printf("CP-SEP-FAIL（下令後開關一直沒斷）\n");
  Sim s;
  FmState st;
  st.ds = FmMode::COAST;
  st.t_coast_s = 0.0;
  st.t_liftoff_s = -1.0;
  s.c.setStateForTest(st);
  s.in.accel_u_mps2 = -9.8f;
  s.step(10000);  // 3 s 分離＋5 s 逾時＋裕度
  CHECK(s.nSep == 1, "分離下令一次");
  CHECK(s.ds() == FmMode::SEP_FAIL && s.n(FmEvent::SEP_FAIL) == 1, "5 s 開關仍通 → SEP_FAIL");
  CHECK(s.nChuteDs == 1 && s.nSide == 1, "SEP_FAIL 開側傘");
  CHECK(std::fabs(s.tChuteDs - (s.tSep + 5.0)) <= 2e-3, "側傘在 SEP_FAIL 當拍（已過 1.1 s）");
  CHECK(s.c.state().us_chute_inhibit, "禁上級傘");
}

// ---------------------------------------------------------------- FM-05：假分
static void cpFalseSep() {
  std::printf("CP-FALSE-SEP（還沒下令開關就斷）\n");
  Sim s;
  FmState st;
  st.ds = FmMode::BOOST_ACTIVE;
  st.t_liftoff_s = 0.0;
  s.c.setStateForTest(st);
  s.t = 0.5;
  s.in.accel_u_mps2 = 20.0f;
  s.in.sep_switch_open = true;
  s.step();
  CHECK(s.c.state().us_chute_inhibit, "假分 → 禁上級傘");
  CHECK(s.nSep == 0, "假分不觸發分離");
}

// ---------------------------------------------------------------- FM-17：中止後續
static void cpAbortFollowUp() {
  std::printf("CP-ABORT-FOLLOW（中止後分得開／分不開）\n");
  {
    Sim s;
    FmState st;
    st.ds = FmMode::BOOST_ACTIVE;
    st.t_liftoff_s = 0.0;
    s.c.setStateForTest(st);
    s.t = 1.0;
    s.cmd.abortValid = true;
    s.step(30);
    s.in.sep_switch_open = true;
    s.step();
    CHECK(s.ds() == FmMode::LS_DESCENT, "中止後開關斷 → LS_DESCENT");
    s.step(5000);
    CHECK(s.nChuteDs == 1, "中止已開過傘，不再開第二次");
  }
  {
    Sim s;
    FmState st;
    st.ds = FmMode::BOOST_ACTIVE;
    st.t_liftoff_s = 0.0;
    s.c.setStateForTest(st);
    s.t = 1.0;
    s.cmd.abortValid = true;
    s.step(5100);
    CHECK(s.ds() == FmMode::SEP_FAIL && s.n(FmEvent::SEP_FAIL) == 1, "中止後 5 s 開關仍通 → SEP_FAIL");
  }
}

// ---------------------------------------------------------------- FM-15：著陸備援
static void cpLandMax() {
  std::printf("CP-LAND-MAX（沒收到著地，離台 50 s 備援）\n");
  Sim s;
  FmState st;
  st.ds = FmMode::LS_CHUTE;
  st.t_liftoff_s = 0.0;
  s.c.setStateForTest(st);
  s.t = 49.9;
  s.step(99);
  CHECK(s.ds() == FmMode::LS_CHUTE, "50 s 前不落地");
  s.step(2);
  CHECK(s.ds() == FmMode::LS_LANDED, "50 s → LS_LANDED");
}

// ---------------------------------------------------------------- FM-18：上級
namespace {
// 上級標準離台 helper：在 t=0 附近以 MPU6050 推力段（|a|=35 m/s²）持續 20 ms 閂鎖 t_liftoff_s，之後回到滑行阻力 2 m/s²
double usLiftoff(Sim& s) {
  s.in.mpu_valid = true;
  s.in.mpu_accel_mag_mps2 = 35.0f;
  s.step(20);  // 第 20 拍（t=0.019 s）滿 20 ms 閂鎖離台
  const double tLo = s.c.state().t_liftoff_s;
  s.in.mpu_accel_mag_mps2 = 2.0f;  // 進入滑行（無推力）
  return tLo;
}

// 推進到離台後第 dtMs 毫秒（結束後 s.t == tLo + dtMs * 1e-3，尚未執行該拍）
void advanceToUsMs(Sim& s, double tLo, int dtMs) {
  const int curMs = static_cast<int>(std::llround((s.t - tLo) * 1000.0));
  if (dtMs > curMs) s.step(dtMs - curMs);
}
}  // namespace

static void cpUs() {
  std::printf("CP-US（上級：離台 → 斷線＋MPU 雙重確認 → 1.5 s 逐拍開傘 → 著地）\n");
  Sim s(FmRole::US);
  const double tLo = usLiftoff(s);
  CHECK(tLo >= 0.0, "上級離台應閂鎖 t_liftoff_s");
  advanceToUsMs(s, tLo, 2000);
  CHECK(s.o.mode == FmMode::US_WAIT, "斷線未斷 → US_WAIT");
  // 2000 ms 開始斷線、2019 ms 滿 20 ms 去彈跳，同時給 MPU 分離尖峰
  s.in.sep_switch_open = true;
  s.step(19);
  CHECK(s.o.mode == FmMode::US_WAIT, "去彈跳第 19 拍尚未判定斷線");
  s.in.mpu_accel_mag_mps2 = 20.0f;
  const double tAccept = s.t;  // tLo + 2.019 s
  s.step();
  s.in.mpu_accel_mag_mps2 = 2.0f;
  CHECK(s.o.mode == FmMode::US_COAST, "第 20 拍去彈跳完成＋MPU 尖峰 → US_COAST");
  // 每拍 1 ms：第 1～1499 拍都不得開傘，尤其是門檻前一拍。
  bool early = false;
  for (int k = 1; k <= 1498; ++k) {
    s.step();
    if (s.o.chuteUs || s.n(FmEvent::CMD_CHUTE_US) != 0 || s.o.mode != FmMode::US_COAST) early = true;
  }
  CHECK(!early && s.nChuteUs == 0, "1.5 s 前不開上級傘");
  s.step();
  CHECK(std::fabs((s.t - 1e-3) - (tAccept + 1.499)) < 1e-9, "檢查的是門檻前一拍（1499 ms）");
  CHECK(!s.o.chuteUs && s.nChuteUs == 0 && s.n(FmEvent::CMD_CHUTE_US) == 0 && s.o.mode == FmMode::US_COAST,
        "1499 ms：門檻前一拍不開上級傘");
  s.step();
  CHECK(std::fabs((s.t - 1e-3) - (tAccept + 1.500)) < 1e-9, "檢查的是門檻當拍（1500 ms）");
  CHECK(s.o.chuteUs && s.nChuteUs == 1 && s.o.mode == FmMode::US_CHUTE && s.n(FmEvent::CMD_CHUTE_US) == 1,
        "1500 ms：門檻當拍開上級傘");
  CHECK(std::fabs(s.tChuteUs - (tAccept + 1.5)) < 1e-9, "開傘時刻＝確認分離 + 1.500 s（逐拍精確）");
  CHECK(s.n(FmEvent::CMD_CHUTE_US) == 1, "記 CMD_CHUTE_US");
  s.in.contact_us = true;
  s.step();
  CHECK(s.o.mode == FmMode::US_LANDED, "著地 → US_LANDED");
}

static void cpUsPadPullFallbackChute() {
  std::printf("CP-US-PAD-PULL-FALLBACK（未離台時斷線退回舊做法：去彈跳後 1.5 s 開傘；19 ms 抖動不觸發）\n");
  // 1) 發射台未離台時誤扯斷線 → 退回舊做法（寧可早開、不能不開）：去彈跳 20 ms → US_COAST → 1.5 s 開傘
  {
    Sim s(FmRole::US);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 9.81f;  // 靜置 1 g
    s.step(100);                      // 開機先連著 100 ms
    s.in.sep_switch_open = true;      // 誤扯斷線
    s.step(19);
    CHECK(s.c.state().t_liftoff_s < 0.0, "未離台不應閂鎖 t_liftoff_s");
    CHECK(s.o.mode == FmMode::US_WAIT, "去彈跳第 19 拍尚未判定斷線");
    const double tAccept = s.t;
    s.step();  // 第 20 拍去彈跳完成
    CHECK(s.o.mode == FmMode::US_COAST, "未離台退回做法：去彈跳第 20 拍直接進 US_COAST");
    CHECK(!s.o.usSepSuspect, "退回做法不標可疑");
    s.step(1499);
    CHECK(s.nChuteUs == 0 && s.o.mode == FmMode::US_COAST, "1499 ms 尚未開傘");
    s.step();
    CHECK(s.nChuteUs == 1 && s.o.mode == FmMode::US_CHUTE, "滿 1500 ms 當拍開傘");
    CHECK(std::fabs(s.tChuteUs - (tAccept + 1.5)) < 1e-6, "開傘時刻＝去彈跳完成 + 1.500 s");
  }
  // 2) 未離台時 19 ms 抖動不觸發退回開傘
  {
    Sim s(FmRole::US);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 9.81f;
    for (int r = 0; r < 100; ++r) {
      s.in.sep_switch_open = true;
      s.step(19);
      s.in.sep_switch_open = false;
      s.step(1);
    }
    CHECK(s.o.mode == FmMode::US_WAIT && s.nChuteUs == 0, "未離台 19 ms 抖動不進 US_COAST、不開傘");
  }
}

static void cpUsBreakBeforeLock() {
  std::printf("CP-US-BEFORE-LOCK（T_lock 前斷線不採信；一路斷著在 T_Lock1 準時讀秒；接回則待 T_Lock2）\n");
  // 1) T_lock 前就斷且一路斷著 → T_lock～T_Lock1-1 維持忽略，達 T_Lock1 當拍進 US_COAST 讀秒 1.5 s
  {
    Sim s(FmRole::US);
    const double tLo = usLiftoff(s);
    advanceToUsMs(s, tLo, 1180);
    s.in.sep_switch_open = true;
    s.step(19);  // 1198 ms（第 19 拍）
    s.in.mpu_accel_mag_mps2 = 25.0f;
    s.step();    // 1199 ms（T_lock - 1 ms，第 20 拍去彈跳完成）
    s.in.mpu_accel_mag_mps2 = 2.0f;
    CHECK(s.o.mode == FmMode::US_WAIT, "T_lock - 1 ms 斷線必須忽略");
    CHECK(!s.o.usSepSuspect, "T_lock 前斷線不標可疑");
    advanceToUsMs(s, tLo, 3399);
    s.step();  // 3399 ms = T_Lock1 - 1 ms
    CHECK(s.o.mode == FmMode::US_WAIT && s.nChuteUs == 0, "T_Lock1 - 1 ms 仍維持 US_WAIT");
    s.step();  // 3400 ms = T_Lock1
    CHECK(s.o.mode == FmMode::US_COAST, "一路斷著的線在 T_Lock1 當拍進 US_COAST（電位判斷）");
    s.step(1499);
    CHECK(s.nChuteUs == 0 && s.o.mode == FmMode::US_COAST, "T_Lock1 + 1499 ms 尚未開傘");
    s.step();  // 4900 ms = T_Lock1 + 1500 ms
    CHECK(s.nChuteUs == 1 && s.o.mode == FmMode::US_CHUTE, "T_Lock1 + 1500 ms 當拍開傘");
    CHECK(std::fabs(s.tChuteUs - (tLo + 4.9)) < 1e-6, "開傘時刻＝t_liftoff + 4.900 s");
  }
  // 2) T_lock 前斷開但 T_Lock1 前接回 → T_Lock1 不進讀秒，待 T_Lock2 備援開傘
  {
    Sim s(FmRole::US);
    const double tLo = usLiftoff(s);
    advanceToUsMs(s, tLo, 1180);
    s.in.sep_switch_open = true;
    s.step(20);  // 1199 ms 完成去彈跳
    advanceToUsMs(s, tLo, 2000);
    s.in.sep_switch_open = false;  // T_Lock1 前接回
    advanceToUsMs(s, tLo, 3400);
    s.step();  // 3400 ms = T_Lock1
    CHECK(s.o.mode == FmMode::US_WAIT && s.nChuteUs == 0, "T_Lock1 時已接回 → 不進讀秒");
    advanceToUsMs(s, tLo, 12499);
    s.step();
    CHECK(s.o.mode == FmMode::US_WAIT && s.nChuteUs == 0, "T_Lock2 - 1 ms 尚未開傘");
    s.step();  // 12500 ms = T_Lock2
    CHECK(s.o.mode == FmMode::US_CHUTE && s.nChuteUs == 1, "T_Lock2 準時備援開傘");
    CHECK(s.n(FmEvent::US_BACKUP_CHUTE) == 1, "記 US_BACKUP_CHUTE");
  }
}

static void cpUsAbortBeforeLock() {
  std::printf("CP-US-ABORT-LOCK（T_lock 之前 Abort 例外照常中止；發射台 Abort 忽略）\n");
  {
    Sim s(FmRole::US);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 9.81f;
    s.cmd.abortValid = true;
    s.step();
    CHECK(s.o.mode == FmMode::US_WAIT && !s.c.state().abort_done, "發射台上未離台 Abort 忽略");
  }
  {
    Sim s(FmRole::US);
    const double tLo = usLiftoff(s);
    advanceToUsMs(s, tLo, 500);  // 遠早於 T_lock（1200 ms）
    s.cmd.abortValid = true;
    s.step();
    CHECK(s.o.mode == FmMode::US_CHUTE_INHIBIT, "T_lock 前 Abort 立即進 US_CHUTE_INHIBIT");
    CHECK(s.c.state().abort_done && s.c.state().us_chute_inhibit, "記 abort_done 與 us_chute_inhibit");
    // 重複 Abort 記 REJECT_ABORT
    s.cmd.abortValid = true;
    s.step();
    CHECK(s.n(FmEvent::REJECT_ABORT) == 1, "重複 Abort 記 REJECT_ABORT");
    // 撐過 T_Lock2 仍不開傘（已禁傘）
    advanceToUsMs(s, tLo, 13000);
    s.step();
    CHECK(s.nChuteUs == 0 && s.o.mode == FmMode::US_CHUTE_INHIBIT, "Abort 禁傘後到 T_Lock2 也不開傘");
  }
}

static void cpUsDualConfirmExact() {
  std::printf("CP-US-DUAL-CONFIRM（T_lock 邊界、±Δt 雙向邊界、尖峰門檻邊界）\n");
  // 1) 剛好在 T_lock（1200 ms）完成去彈跳＋MPU 剛好等於門檻 15.0 m/s²
  {
    Sim s(FmRole::US);
    const double tLo = usLiftoff(s);
    advanceToUsMs(s, tLo, 1181);
    s.in.sep_switch_open = true;
    s.step(19);  // 到 1199 ms（第 19 拍）
    s.in.mpu_accel_mag_mps2 = 15.0f;  // 剛好等於門檻
    const double tAccept = s.t;       // 1200 ms = T_lock
    s.step();
    s.in.mpu_accel_mag_mps2 = 2.0f;
    CHECK(s.o.mode == FmMode::US_COAST, "剛好 T_lock（1200 ms）＋剛好 15.0 m/s² → 接受");
    s.step(1499);
    CHECK(s.nChuteUs == 0, "1499 ms 不開傘");
    s.step();
    CHECK(s.nChuteUs == 1 && std::fabs(s.tChuteUs - (tAccept + 1.5)) < 1e-6, "剛好 +1500 ms 開傘");
  }
  // 2) 低於門檻 14.99 m/s² 不確認（標可疑）
  {
    Sim s(FmRole::US);
    const double tLo = usLiftoff(s);
    advanceToUsMs(s, tLo, 2000);
    s.in.sep_switch_open = true;
    s.step(19);
    s.in.mpu_accel_mag_mps2 = 14.99f;
    s.step();
    CHECK(s.o.mode == FmMode::US_WAIT && s.o.usSepSuspect, "14.99 m/s² < 15.0 門檻 → 不確認、標可疑");
  }
  // 3) MPU 尖峰在前、斷線在後：+150 ms 接受，+151 ms 不接受
  {
    Sim s(FmRole::US);
    const double tLo = usLiftoff(s);
    advanceToUsMs(s, tLo, 2000);
    s.in.mpu_accel_mag_mps2 = 20.0f;
    s.step();  // 尖峰在 2000 ms
    s.in.mpu_accel_mag_mps2 = 2.0f;
    advanceToUsMs(s, tLo, 2131);  // 2131..2150 = 20 拍，完成於 2150 ms（+150 ms）
    s.in.sep_switch_open = true;
    s.step(20);
    CHECK(s.o.mode == FmMode::US_COAST, "MPU 在前、斷線 +150 ms（剛好 Δt）→ 確認");
  }
  {
    Sim s(FmRole::US);
    const double tLo = usLiftoff(s);
    advanceToUsMs(s, tLo, 2000);
    s.in.mpu_accel_mag_mps2 = 20.0f;
    s.step();  // 尖峰在 2000 ms
    s.in.mpu_accel_mag_mps2 = 2.0f;
    advanceToUsMs(s, tLo, 2132);  // 完成於 2151 ms（+151 ms > Δt）
    s.in.sep_switch_open = true;
    s.step(20);
    CHECK(s.o.mode == FmMode::US_WAIT && s.o.usSepSuspect, "MPU 在前、斷線 +151 ms（超 Δt）→ 標可疑不確認");
  }
  // 4) 斷線在前（先標可疑）、MPU 尖峰在後：+150 ms 接受，+151 ms 不接受
  {
    Sim s(FmRole::US);
    const double tLo = usLiftoff(s);
    advanceToUsMs(s, tLo, 2000);
    s.in.sep_switch_open = true;
    s.step(20);  // 完成於 2019 ms，無尖峰 → 標可疑
    CHECK(s.o.mode == FmMode::US_WAIT && s.o.usSepSuspect, "斷線先到無 MPU → 先標可疑");
    advanceToUsMs(s, tLo, 2169);  // 2169 - 2019 = 150 ms
    s.in.mpu_accel_mag_mps2 = 20.0f;
    s.step();
    CHECK(s.o.mode == FmMode::US_COAST && !s.o.usSepSuspect, "MPU 晚 150 ms 到 → 確認並清可疑");
  }
  {
    Sim s(FmRole::US);
    const double tLo = usLiftoff(s);
    advanceToUsMs(s, tLo, 2000);
    s.in.sep_switch_open = true;
    s.step(20);  // 完成於 2019 ms
    advanceToUsMs(s, tLo, 2170);  // 2170 - 2019 = 151 ms > Δt
    s.in.mpu_accel_mag_mps2 = 20.0f;
    s.step();
    CHECK(s.o.mode == FmMode::US_WAIT && s.o.usSepSuspect, "MPU 晚 151 ms 到（超 Δt）→ 仍維持可疑");
  }
}

static void cpUsBreakOnlyThenLock1() {
  std::printf("CP-US-SUSPECT-LOCK1（T_lock～T_Lock1 只有斷線標可疑，達 T_Lock1 仍斷開即進讀秒）\n");
  Sim s(FmRole::US);
  const double tLo = usLiftoff(s);
  advanceToUsMs(s, tLo, 2000);
  s.in.sep_switch_open = true;
  s.step(20);  // 2019 ms 斷線、無 MPU 尖峰
  CHECK(s.o.mode == FmMode::US_WAIT && s.o.usSepSuspect, "T_lock～T_Lock1 僅斷線 → 標可疑、不讀秒");
  CHECK(s.n(FmEvent::US_SEP_SUSPECT) == 1, "記一次 US_SEP_SUSPECT");
  // 推到 T_Lock1 - 1 ms（3399 ms）：仍維持可疑、不開傘
  advanceToUsMs(s, tLo, 3399);
  s.step();  // 執行 3399 ms
  CHECK(s.o.mode == FmMode::US_WAIT && s.o.usSepSuspect && s.nChuteUs == 0, "T_Lock1 - 1 ms 仍維持可疑");
  // 第 3400 ms（T_Lock1）：仍斷開 → 進 US_COAST 開始 1.5 s 讀秒
  const double tLock1 = s.t;
  s.step();
  CHECK(s.o.mode == FmMode::US_COAST && !s.o.usSepSuspect, "T_Lock1（3400 ms）當拍接受可疑斷線 → US_COAST");
  s.step(1499);
  CHECK(s.nChuteUs == 0, "T_Lock1 + 1499 ms 不開傘");
  s.step();
  CHECK(s.nChuteUs == 1 && s.o.mode == FmMode::US_CHUTE, "T_Lock1 + 1500 ms 當拍開傘");
  CHECK(std::fabs(s.tChuteUs - (tLock1 + 1.5)) < 1e-6, "開傘時刻＝T_Lock1 + 1.500 s");
}

static void cpUsBreakOnlyAfterLock1() {
  std::printf("CP-US-AFTER-LOCK1（達 T_Lock1 後 MPU 失效、單獨斷線即可開傘讀秒）\n");
  Sim s(FmRole::US);
  const double tLo = usLiftoff(s);
  s.in.mpu_valid = false;  // 離台後 MPU 失效
  s.in.mpu_accel_mag_mps2 = 0.0f;
  advanceToUsMs(s, tLo, 4000);
  s.in.sep_switch_open = true;
  s.step(19);
  CHECK(s.o.mode == FmMode::US_WAIT, "去彈跳第 19 拍尚未接受");
  const double tAccept = s.t;  // 4019 ms
  s.step();
  CHECK(s.o.mode == FmMode::US_COAST && !s.o.usSepSuspect, "T_Lock1 後單獨斷線直接進 US_COAST");
  s.step(1499);
  CHECK(s.nChuteUs == 0, "1499 ms 不開傘");
  s.step();
  CHECK(s.nChuteUs == 1 && std::fabs(s.tChuteUs - (tAccept + 1.5)) < 1e-6, "+1500 ms 當拍開傘");
}

static void cpUsDebounceChatter() {
  std::printf("CP-US-DEBOUNCE（斷線震動抖動 19 ms 不誤判，連續 20 ms 才接受）\n");
  Sim s(FmRole::US);
  const double tLo = usLiftoff(s);
  advanceToUsMs(s, tLo, 4000);  // 已過 T_Lock1，排除 MPU 因素
  // 連續 10 輪「開 19 ms、關 1 ms」，同時給 MPU 尖峰
  for (int r = 0; r < 10; ++r) {
    s.in.sep_switch_open = true;
    s.in.mpu_accel_mag_mps2 = 25.0f;
    s.step(19);
    CHECK(s.o.mode == FmMode::US_WAIT, "19 ms 抖動不得接受");
    s.in.sep_switch_open = false;
    s.step(1);
    CHECK(s.o.mode == FmMode::US_WAIT, "關 1 ms 歸零去彈跳計數");
  }
  // 改成連續 20 ms 開 → 第 20 拍接受
  s.in.sep_switch_open = true;
  s.step(19);
  CHECK(s.o.mode == FmMode::US_WAIT, "第 19 拍仍未達 20 ms 去彈跳");
  s.step();
  CHECK(s.o.mode == FmMode::US_COAST, "第 20 拍滿 20 ms 去彈跳 → 接受");
}

static void cpUsFailsafeBackup() {
  std::printf("CP-US-FAILSAFE（斷線壞／MPU 壞／雙壞 → T_Lock2 準時備援開傘；US_COAST 逾時亦同）\n");
  // 1) 斷線壞（永遠不開）、MPU 正常且有尖峰 → T_Lock2 開傘
  {
    Sim s(FmRole::US);
    const double tLo = usLiftoff(s);
    advanceToUsMs(s, tLo, 4000);
    s.in.mpu_accel_mag_mps2 = 30.0f;
    s.step(50);
    s.in.mpu_accel_mag_mps2 = 2.0f;
    advanceToUsMs(s, tLo, 12499);
    s.step();  // 12499 ms
    CHECK(s.o.mode == FmMode::US_WAIT && s.nChuteUs == 0, "斷線壞：T_Lock2 - 1 ms 尚未開傘");
    s.step();  // 12500 ms
    CHECK(s.o.mode == FmMode::US_CHUTE && s.nChuteUs == 1, "斷線壞：T_Lock2 當拍立刻開傘");
    CHECK(std::fabs(s.tChuteUs - (tLo + 12.5)) < 1e-6, "斷線壞：開傘時刻＝t_liftoff + 12.500 s");
    CHECK(s.n(FmEvent::US_BACKUP_CHUTE) == 1 && s.n(FmEvent::CMD_CHUTE_US) == 1, "記備援與開傘事件");
  }
  // 2) MPU 壞（離台後無效）、斷線也壞（永遠不開）→ T_Lock2 開傘，且不受 accel_u_mps2 影響
  {
    Sim s(FmRole::US);
    const double tLo = usLiftoff(s);
    s.in.mpu_valid = false;
    s.in.mpu_accel_mag_mps2 = 0.0f;
    s.in.accel_u_mps2 = 20.0f;  // 就算 accel_u 高，T_Lock2 備援仍一律開傘
    advanceToUsMs(s, tLo, 12499);
    s.step();
    CHECK(s.o.mode == FmMode::US_WAIT && s.nChuteUs == 0, "雙壞：T_Lock2 - 1 ms 尚未開傘");
    s.step();
    CHECK(s.o.mode == FmMode::US_CHUTE && s.nChuteUs == 1, "雙壞：T_Lock2 當拍立刻開傘");
    CHECK(std::fabs(s.tChuteUs - (tLo + 12.5)) < 1e-6, "雙壞：開傘時刻＝t_liftoff + 12.500 s");
  }
  // 3) 讀秒期間遇到 T_Lock2（11.5 s 才斷線 → 1.5 s 讀秒會到 13.0 s，T_Lock2 在 12.5 s 提前強制開傘）
  {
    Sim s(FmRole::US);
    const double tLo = usLiftoff(s);
    advanceToUsMs(s, tLo, 11500);
    s.in.sep_switch_open = true;
    s.step(20);
    CHECK(s.o.mode == FmMode::US_COAST, "11.5 s 後斷線進 US_COAST");
    advanceToUsMs(s, tLo, 12499);
    s.step();
    CHECK(s.o.mode == FmMode::US_COAST && s.nChuteUs == 0, "US_COAST 於 T_Lock2 - 1 ms 尚未開傘");
    s.step();
    CHECK(s.o.mode == FmMode::US_CHUTE && s.nChuteUs == 1, "US_COAST 於 T_Lock2 當拍立刻開傘");
    CHECK(std::fabs(s.tChuteUs - (tLo + 12.5)) < 1e-6, "US_COAST 備援時刻＝t_liftoff + 12.500 s");
  }
}



// ---------------------------------------------------------------- FM-18c：發射台上自檢（MPU6050＋斷線）
static void cpUsPadMpuCheck() {
  std::printf("CP-US-PAD-MPU（發射台上 MPU 自檢：缺資料／非有限／不合理 → NO-GO；健康 → GO；恢復解除）\n");
  // 1) 缺資料：從未收到 MPU
  {
    Sim s(FmRole::US);
    s.step(999);
    CHECK(!s.o.usMpuNoGo && s.n(FmEvent::US_MPU_NOGO) == 0, "缺資料 999 ms 尚未 NO-GO");
    s.step();
    CHECK(s.o.usMpuNoGo && s.o.usLaunchNoGo, "缺資料滿 1000 ms → NO-GO");
    CHECK(s.n(FmEvent::US_MPU_NOGO) == 1, "NO-GO 事件恰一次");
    s.step(500);
    CHECK(s.n(FmEvent::US_MPU_NOGO) == 1, "持續缺資料不重複發事件");
    CHECK(s.o.mode == FmMode::US_WAIT && s.nChuteUs == 0, "NO-GO 不改模式、不開傘");
  }
  // 2) 過期：曾有效，之後外殼標 mpu_valid=false
  {
    Sim s(FmRole::US);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 9.81f;
    s.step(200);
    s.in.mpu_valid = false;
    s.step(999);
    CHECK(!s.o.usMpuNoGo, "過期 999 ms 尚未 NO-GO");
    s.step();
    CHECK(s.o.usMpuNoGo && s.n(FmEvent::US_MPU_NOGO) == 1, "過期滿 1000 ms → NO-GO");
  }
  // 3) 非有限：NaN、Inf
  for (float bad : {std::nanf(""), std::numeric_limits<float>::infinity()}) {
    Sim s(FmRole::US);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = bad;
    s.step(999);
    CHECK(!s.o.usMpuNoGo, "非有限 999 ms 尚未 NO-GO");
    s.step();
    CHECK(s.o.usMpuNoGo && s.n(FmEvent::US_MPU_NOGO) == 1, "非有限滿 1000 ms → NO-GO");
    CHECK(s.c.state().t_liftoff_s < 0.0, "非有限值不閂鎖離台");
  }
  // 4) 不合理：靜置讀到 0（遠離 1 g）；邊界 |a| = g ± 5.0 仍算合理
  {
    Sim s(FmRole::US);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 0.0f;
    s.step(1000);
    CHECK(s.o.usMpuNoGo, "靜置 |a|=0 → NO-GO");
  }
  {
    Sim s(FmRole::US);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 9.80665f + 5.0f;
    s.step(3000);
    CHECK(!s.o.usMpuNoGo && !s.o.usLaunchNoGo, "|a| = g + 5.0（邊界）→ GO");
    s.in.mpu_accel_mag_mps2 = 9.80665f - 5.0f;
    s.step(3000);
    CHECK(!s.o.usMpuNoGo, "|a| = g − 5.0（邊界）→ GO");
  }
  // 5) 健康 → GO，無事件
  {
    Sim s(FmRole::US);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 9.81f;
    s.step(5000);
    CHECK(!s.o.usMpuNoGo && !s.o.usLaunchNoGo, "健康靜置 → GO");
    CHECK(s.n(FmEvent::US_MPU_NOGO) == 0 && s.n(FmEvent::US_MPU_GO) == 0, "健康不發 NO-GO／恢復事件");
  }
  // 6) 不健康中斷：999 ms 壞、1 ms 好 → 重新計數
  {
    Sim s(FmRole::US);
    s.step(999);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 9.81f;
    s.step();
    s.in.mpu_valid = false;
    s.step(999);
    CHECK(!s.o.usMpuNoGo, "中斷後重新計數，999 ms 不 NO-GO");
    s.step();
    CHECK(s.o.usMpuNoGo, "中斷後再滿 1000 ms → NO-GO");
  }
  // 7) 恢復：NO-GO 後健康連續滿 1000 ms 解除；999 ms 不解除；中途壞一拍重新計
  {
    Sim s(FmRole::US);
    s.step(1000);
    CHECK(s.o.usMpuNoGo, "（前置）缺資料 → NO-GO");
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 9.81f;
    s.step(999);
    CHECK(s.o.usMpuNoGo && s.n(FmEvent::US_MPU_GO) == 0, "恢復 999 ms 仍 NO-GO");
    s.in.mpu_valid = false;
    s.step();  // 壞一拍
    s.in.mpu_valid = true;
    s.step(999);
    CHECK(s.o.usMpuNoGo, "恢復中斷後 999 ms 仍 NO-GO");
    s.step();
    CHECK(!s.o.usMpuNoGo && !s.o.usLaunchNoGo, "健康連續滿 1000 ms → 解除 NO-GO");
    CHECK(s.n(FmEvent::US_MPU_GO) == 1, "恢復事件恰一次");
  }
}

static void cpUsPadBreakwireCheck() {
  std::printf("CP-US-PAD-BW（發射台上斷線自檢：斷開 → NO-GO；連著 → GO；抖動由去彈跳處理；恢復解除）\n");
  // 1) 發射台上斷開
  {
    Sim s(FmRole::US);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 9.81f;
    s.in.sep_switch_open = true;
    s.step(19 + 999);
    CHECK(!s.o.usBreakwireNoGo && s.n(FmEvent::US_BW_NOGO) == 0, "去彈跳 20 ms＋999 ms 尚未 NO-GO");
    s.step();
    CHECK(s.o.usBreakwireNoGo && s.o.usLaunchNoGo, "斷開持續滿 → NO-GO");
    CHECK(s.n(FmEvent::US_BW_NOGO) == 1, "斷線 NO-GO 事件恰一次");
    CHECK(!s.o.usMpuNoGo, "MPU 健康不受斷線影響");
    // 退回做法：去彈跳完成後（19 ms）已進 US_COAST，1019 ms 時尚未滿 1500 ms 讀秒
    CHECK(s.o.mode == FmMode::US_COAST && s.nChuteUs == 0, "退回做法於去彈跳後進 US_COAST，滿 1000 ms NO-GO 時尚未開傘");
    s.step(500);  // 距去彈跳完成滿 1499 ms
    CHECK(s.o.mode == FmMode::US_COAST && s.nChuteUs == 0, "1499 ms 尚未開傘");
    s.step();     // 距去彈跳完成滿 1500 ms
    CHECK(s.n(FmEvent::US_BW_NOGO) == 1 && s.nChuteUs == 1 && s.o.mode == FmMode::US_CHUTE,
          "持續斷開不重複 NO-GO 事件，且滿 1500 ms 讀秒當拍開傘");
  }
  // 2) 連著 → GO
  {
    Sim s(FmRole::US);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 9.81f;
    s.step(5000);
    CHECK(!s.o.usBreakwireNoGo && !s.o.usLaunchNoGo, "斷線連著 → GO");
    CHECK(s.n(FmEvent::US_BW_NOGO) == 0, "連著不發事件");
  }
  // 3) 抖動：19 ms 斷、1 ms 連，重複 → 去彈跳不成立，不 NO-GO
  {
    Sim s(FmRole::US);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 9.81f;
    for (int r = 0; r < 300; ++r) {
      s.in.sep_switch_open = true;
      s.step(19);
      s.in.sep_switch_open = false;
      s.step(1);
    }
    CHECK(!s.o.usBreakwireNoGo && s.n(FmEvent::US_BW_NOGO) == 0, "19 ms 抖動不觸發斷線 NO-GO");
  }
  // 4) 恢復：接好後連續滿 1000 ms 解除；中途再斷重新計
  {
    Sim s(FmRole::US);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 9.81f;
    s.in.sep_switch_open = true;
    s.step(1019);
    CHECK(s.o.usBreakwireNoGo, "（前置）斷線 NO-GO");
    s.in.sep_switch_open = false;
    s.step(500);
    CHECK(s.o.usBreakwireNoGo && s.n(FmEvent::US_BW_GO) == 0, "接好 500 ms 仍 NO-GO");
    s.in.sep_switch_open = true;
    s.step(20);  // 再斷開（去彈跳後）
    s.in.sep_switch_open = false;
    s.step(999);
    CHECK(s.o.usBreakwireNoGo, "恢復中斷後 999 ms 仍 NO-GO");
    s.step();
    CHECK(!s.o.usBreakwireNoGo && !s.o.usLaunchNoGo, "接好連續滿 1000 ms → 解除");
    CHECK(s.n(FmEvent::US_BW_GO) == 1, "斷線恢復事件恰一次");
  }
  // 5) 兩個都壞 → 兩個事件，合併旗標
  {
    Sim s(FmRole::US);
    s.in.sep_switch_open = true;
    s.step(1100);
    CHECK(s.o.usMpuNoGo && s.o.usBreakwireNoGo && s.o.usLaunchNoGo, "MPU 缺＋斷線斷 → 兩者 NO-GO");
  }
}

static void cpUsPadNoGoAfterLiftoff() {
  std::printf("CP-US-PAD-NOGO-FLIGHT（NO-GO 不改離台後飛行邏輯；離台後凍結）\n");
  // a：發射台上先 MPU NO-GO（MPU 缺資料，斷線保持連著以免觸發未離台退回開傘）；b：發射台上一直健康
  Sim a(FmRole::US), b(FmRole::US);
  a.step(1100);
  CHECK(a.o.usMpuNoGo && !a.o.usBreakwireNoGo && a.o.usLaunchNoGo, "（前置）a 在發射台上 MPU NO-GO");
  b.in.mpu_valid = true;
  b.in.mpu_accel_mag_mps2 = 9.81f;
  b.step(1100);
  CHECK(!b.o.usLaunchNoGo, "（前置）b 健康 → GO");

  bool same = true;
  double tLo = -1;
  for (int k = 0; k < 16000; ++k) {
    for (Sim* p : {&a, &b}) {
      p->in.mpu_valid = true;
      const bool boost = k < 20;
      p->in.mpu_accel_mag_mps2 = boost ? 35.0f : 2.0f;
      // 離台後約 2.0 s：斷線＋MPU 尖峰
      if (k == 2020) p->in.sep_switch_open = true;
      if (k == 2039) p->in.mpu_accel_mag_mps2 = 20.0f;
      if (k == 15000) p->in.contact_us = true;
    }
    a.step();
    b.step();
    if (tLo < 0 && a.c.state().t_liftoff_s >= 0) tLo = a.c.state().t_liftoff_s;
    same = same && a.o.mode == b.o.mode && a.o.chuteUs == b.o.chuteUs && a.nChuteUs == b.nChuteUs &&
           a.tChuteUs == b.tChuteUs && a.c.state().t_liftoff_s == b.c.state().t_liftoff_s &&
           a.c.state().t_sep_cmd_s == b.c.state().t_sep_cmd_s && a.o.usSepSuspect == b.o.usSepSuspect;
  }
  CHECK(tLo >= 0, "a 有離台");
  CHECK(same, "NO-GO 的 a 與健康的 b 離台後逐拍一致（模式、開傘、計時）");
  CHECK(a.nChuteUs == 1 && b.nChuteUs == 1, "兩者都開傘一次");
  CHECK(a.o.usMpuNoGo && !a.o.usBreakwireNoGo && a.o.usLaunchNoGo, "離台後 NO-GO 旗標凍結（不再更新）");
  CHECK(a.n(FmEvent::US_MPU_GO) == 0 && a.n(FmEvent::US_BW_GO) == 0, "離台後不發恢復事件");
  CHECK(!b.o.usLaunchNoGo, "b 全程 GO");
}


// ---------------------------------------------------------------- FM-18b 首席複驗補測：退回做法＋非有限尖峰＋HAL
static void cpUsFallbackMpuDeadOnPad() {
  std::printf("CP-US-FALLBACK-MPU-DEAD（MPU 架上即壞、永遠未閂鎖離台 → 斷線後退回 1.5 s 開傘）\n");
  Sim s(FmRole::US);
  s.in.mpu_valid = false;
  s.in.mpu_accel_mag_mps2 = 0.0f;
  s.step(5000);  // 架上＋起飛＋滑行，MPU 始終無效
  CHECK(s.c.state().t_liftoff_s < 0.0 && s.o.mode == FmMode::US_WAIT, "MPU 失效未閂鎖離台，斷線前維持 US_WAIT");
  s.in.sep_switch_open = true;
  s.step(19);
  CHECK(s.o.mode == FmMode::US_WAIT, "去彈跳第 19 拍尚未進 US_COAST");
  const double tAccept = s.t;
  s.step();
  CHECK(s.o.mode == FmMode::US_COAST, "MPU 失效退回做法：第 20 拍進 US_COAST");
  s.step(1499);
  CHECK(s.nChuteUs == 0 && s.o.mode == FmMode::US_COAST, "1499 ms 不開傘");
  s.step();
  CHECK(s.nChuteUs == 1 && s.o.mode == FmMode::US_CHUTE, "1500 ms 當拍開傘");
  CHECK(std::fabs(s.tChuteUs - (tAccept + 1.5)) < 1e-6, "開傘時刻＝去彈跳完成 + 1.500 s");
}

static void cpUsFallbackMpuStuck() {
  std::printf("CP-US-FALLBACK-MPU-STUCK（UsMpu6050 架上 FAULT_STUCK 停送 → 斷線後退回 1.5 s 開傘）\n");
  Sim s(FmRole::US);
  // 模擬架上靜置 500 ms（50 筆 @100 Hz）後進 FAULT_STUCK，外殼 50 ms 後標 mpu_valid=false 且永不恢復
  s.in.mpu_valid = true;
  s.in.mpu_accel_mag_mps2 = 9.81f;
  s.step(550);
  s.in.mpu_valid = false;
  s.in.mpu_accel_mag_mps2 = 0.0f;
  s.step(4000);  // 起飛與滑行期間 MPU 維持 FAULT_STUCK
  CHECK(s.c.state().t_liftoff_s < 0.0 && s.o.usMpuNoGo, "FAULT_STUCK 導致未閂鎖離台且舉 MPU NO-GO");
  s.in.sep_switch_open = true;
  s.step(19);
  CHECK(s.o.mode == FmMode::US_WAIT, "去彈跳第 19 拍尚未進 US_COAST");
  const double tAccept = s.t;
  s.step();
  CHECK(s.o.mode == FmMode::US_COAST, "FAULT_STUCK 退回做法：第 20 拍進 US_COAST");
  s.step(1499);
  CHECK(s.nChuteUs == 0 && s.o.mode == FmMode::US_COAST, "1499 ms 不開傘");
  s.step();
  CHECK(s.nChuteUs == 1 && s.o.mode == FmMode::US_CHUTE, "1500 ms 當拍開傘");
  CHECK(std::fabs(s.tChuteUs - (tAccept + 1.5)) < 1e-6, "開傘時刻＝去彈跳完成 + 1.500 s");
}

static void cpUsFallbackRebootBrokenAtBoot() {
  std::printf("CP-US-FALLBACK-REBOOT-BROKEN（飛行中重開機、開機時斷線已斷 → 去彈跳後 1.5 s 開傘）\n");
  // 1) 滑行段重開機（加速度近 0，未閂鎖離台），開機起斷線已斷
  {
    Sim s(FmRole::US);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 0.5f;  // 滑行段近 0 g
    s.in.sep_switch_open = true;     // 開機時斷線已經是斷的
    s.step(19);
    CHECK(s.o.mode == FmMode::US_WAIT, "開機已斷：去彈跳第 19 拍尚未進 US_COAST");
    const double tAccept = s.t;
    s.step();
    CHECK(s.c.state().us_bw_broken_at_boot, "應標記 us_bw_broken_at_boot");
    CHECK(s.o.mode == FmMode::US_COAST, "第 20 拍進 US_COAST");
    s.step(1499);
    CHECK(s.nChuteUs == 0 && s.o.mode == FmMode::US_COAST, "1499 ms 不開傘");
    s.step();
    CHECK(s.nChuteUs == 1 && s.o.mode == FmMode::US_CHUTE, "1500 ms 當拍開傘");
    CHECK(std::fabs(s.tChuteUs - (tAccept + 1.5)) < 1e-6, "開傘時刻＝去彈跳完成 + 1.500 s");
  }
  // 2) 推進段重開機且開機時斷線已斷（第 20 拍同時閂鎖離台）：仍須走開機已斷退回做法，不被 T_lock 擋住
  {
    Sim s(FmRole::US);
    s.in.mpu_valid = true;
    s.in.mpu_accel_mag_mps2 = 35.0f;  // 高加速度，第 20 拍同時閂鎖離台
    s.in.sep_switch_open = true;      // 開機時已斷
    s.step(19);
    CHECK(s.o.mode == FmMode::US_WAIT, "去彈跳第 19 拍尚未進 US_COAST");
    const double tAccept = s.t;
    s.step();
    CHECK(s.c.state().t_liftoff_s >= 0.0 && s.c.state().us_bw_broken_at_boot, "同時閂鎖離台與開機已斷");
    CHECK(s.o.mode == FmMode::US_COAST, "開機已斷不受 T_lock 限制，第 20 拍進 US_COAST");
    s.step(1500);
    CHECK(s.nChuteUs == 1 && s.o.mode == FmMode::US_CHUTE, "1500 ms 準時開傘");
    CHECK(std::fabs(s.tChuteUs - (tAccept + 1.5)) < 1e-6, "開傘時刻＝去彈跳完成 + 1.500 s");
  }
}

static void cpUsFallbackRebootIntactThenBreak() {
  std::printf("CP-US-FALLBACK-REBOOT-INTACT（飛行中重開機、斷線先連著後斷開 → 退回 1.5 s 開傘）\n");
  Sim s(FmRole::US);
  s.in.mpu_valid = true;
  s.in.mpu_accel_mag_mps2 = 0.5f;  // 滑行段近 0 g，無法重新閂鎖離台
  s.in.sep_switch_open = false;
  s.step(2000);
  CHECK(s.c.state().t_liftoff_s < 0.0 && !s.c.state().us_bw_broken_at_boot && s.o.mode == FmMode::US_WAIT,
        "重開後斷線連著維持 US_WAIT");
  s.in.sep_switch_open = true;
  s.step(19);
  CHECK(s.o.mode == FmMode::US_WAIT, "去彈跳第 19 拍尚未進 US_COAST");
  const double tAccept = s.t;
  s.step();
  CHECK(s.o.mode == FmMode::US_COAST, "滑行段重開後斷線：第 20 拍退回進 US_COAST");
  s.step(1499);
  CHECK(s.nChuteUs == 0 && s.o.mode == FmMode::US_COAST, "1499 ms 不開傘");
  s.step();
  CHECK(s.nChuteUs == 1 && s.o.mode == FmMode::US_CHUTE, "1500 ms 當拍開傘");
  CHECK(std::fabs(s.tChuteUs - (tAccept + 1.5)) < 1e-6, "開傘時刻＝去彈跳完成 + 1.500 s");
}

static void cpUsSpikeIgnoreNonFinite() {
  std::printf("CP-US-SPIKE-NONFINITE（MPU 尖峰紀錄排除 Inf／NaN，不得誤作雙重確認）\n");
  const float badVals[2] = {std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN()};
  for (float bad : badVals) {
    Sim s(FmRole::US);
    const double tLo = usLiftoff(s);
    advanceToUsMs(s, tLo, 2000);
    s.in.sep_switch_open = true;
    s.step(19);
    s.in.mpu_accel_mag_mps2 = bad;  // 第 20 拍給 Inf 或 NaN
    s.step();
    s.in.mpu_accel_mag_mps2 = 2.0f;
    CHECK(s.o.mode == FmMode::US_WAIT, "Inf／NaN 不可確認分離，維持 US_WAIT");
    CHECK(s.o.usSepSuspect && s.n(FmEvent::US_SEP_SUSPECT) == 1, "僅標為可疑，不進讀秒");
    CHECK(s.c.state().t_us_mpu_spike_s < 0.0, "Inf／NaN 不應寫入 t_us_mpu_spike_s");
    // 等到 T_Lock1 才由電位判斷進 US_COAST
    advanceToUsMs(s, tLo, 3399);
    s.step();
    CHECK(s.o.mode == FmMode::US_WAIT, "T_Lock1 - 1 ms 仍維持 US_WAIT");
    s.step();  // 3400 ms = T_Lock1
    CHECK(s.o.mode == FmMode::US_COAST, "達 T_Lock1 進 US_COAST");
    s.step(1500);
    CHECK(s.nChuteUs == 1 && s.o.mode == FmMode::US_CHUTE, "T_Lock1 + 1500 ms 開傘");
  }
}

static void cpBreakwireHalUnit() {
  std::printf("CP-US-BW-HAL（SimBreakwireHal 開汲極雙向、腳位紀錄與線與電位）\n");
  SimBreakwireHal hal;
  CHECK(!hal.configured() && !hal.driveLow(), "預設未設定、開汲極釋放");
  hal.configure(21);
  CHECK(hal.configured() && hal.configuredGpio() == 21, "configure 記錄 GPIO21");
  hal.setSimDsPulse(false);
  CHECK(hal.readPinHigh(21) && hal.lastReadGpio() == 21 && hal.readCount() == 1, "雙方釋放且無下級脈衝時外部上拉讀 HIGH");
  hal.setSimDsPulse(true);
  bool sawPulseLow = false, sawHigh = false;
  for (int i = 0; i < 50; ++i) { if (hal.readPinHigh(21)) sawHigh = true; else sawPulseLow = true; }
  CHECK(sawPulseLow && sawHigh, "SIL 預設模擬下級在線脈衝：50 ms 內有 LOW 也有 HIGH");
  hal.setSimDsPulse(false);
  hal.setDriveLow(21, true);
  CHECK(!hal.readPinHigh(21) && hal.driveLow() && hal.driveLowCount() == 1, "己方拉低讀 LOW");
  hal.setDriveLow(21, false);
  hal.setPeerDriveLow(true);
  CHECK(!hal.readPinHigh(21), "對端拉低且未斷線讀 LOW");
  hal.setWireCut(true);
  CHECK(hal.readPinHigh(21), "斷線後對端拉低失效，己方上拉讀 HIGH");
}

// ---------------------------------------------------------------- FM-20 重啟恢復（Issue #81）
// Edward 2026-12-04 更正：恢復＝管線清空後重算，不是重設飛行狀態。FmState 一個欄位都不能動。
namespace {

//! 記錄呼叫順序的假管線端
struct FakeHooks final : IRecoveryHooks {
  int calls[3] = {0, 0, 0};
  int order[3] = {-1, -1, -1};  // order[i]＝第 i 個動作是第幾個被叫
  int seq = 0;
  void centerServos() override { calls[0]++; order[0] = seq++; }
  void flushQueues() override { calls[1]++; order[1] = seq++; }
  void clearIntegrators() override { calls[2]++; order[2] = seq++; }
  int total() const { return calls[0] + calls[1] + calls[2]; }
};

//! 一個「飛到一半」的髒狀態：每個欄位都不是初始值（排程、積分、閂鎖、模式、待送脈衝全有東西）。
FmState dirtyState() {
  FmState st;
  st.ds = FmMode::COAST;
  st.us = FmMode::US_COAST;
  st.t_fire_s = 1.0;
  st.t_liftoff_s = 2.0;
  st.t_coast_s = 3.0;
  st.t_sep_cmd_s = 4.0;
  st.t_hi_s = 0.5f;
  st.t_lo_s = 0.6f;
  st.t_tilt_s = 0.7f;
  st.t_rate_s = 0.8f;
  st.imu_stale_s = 0.9f;
  st.motor_on = true;
  st.sep_fired = st.chute_ds_fired = st.chute_us_fired = true;
  st.abort_done = st.fire_latched = st.us_chute_inhibit = true;
  st.pulse_sep = st.pulse_chute_ds = st.pulse_chute_us = true;
  st.us_bw_open_ticks = 12;
  st.us_bw_debounced = true;
  st.us_bw_broken_after_lock = true;
  st.us_sep_suspect = true;
  st.t_us_bw_break_s = 5.0;
  st.t_us_mpu_spike_s = 5.1;
  st.us_mpu_bad_ticks = 7;
  st.us_mpu_good_ticks = 3;
  st.us_mpu_nogo = true;
  st.us_bw_pad_bad_ticks = 9;
  st.us_bw_pad_good_ticks = 4;
  st.us_bw_nogo = true;
  return st;
}

//! 逐欄比對（含脈衝、motor_on）。FmState 加欄位時這裡也要加。
bool sameState(const FmState& a, const FmState& b) {
  return a.ds == b.ds && a.us == b.us && a.t_fire_s == b.t_fire_s && a.t_liftoff_s == b.t_liftoff_s &&
         a.t_coast_s == b.t_coast_s && a.t_sep_cmd_s == b.t_sep_cmd_s && a.t_hi_s == b.t_hi_s &&
         a.t_lo_s == b.t_lo_s && a.t_tilt_s == b.t_tilt_s && a.t_rate_s == b.t_rate_s &&
         a.imu_stale_s == b.imu_stale_s && a.motor_on == b.motor_on && a.sep_fired == b.sep_fired &&
         a.chute_ds_fired == b.chute_ds_fired && a.chute_us_fired == b.chute_us_fired &&
         a.abort_done == b.abort_done && a.fire_latched == b.fire_latched &&
         a.us_chute_inhibit == b.us_chute_inhibit && a.pulse_sep == b.pulse_sep &&
         a.pulse_chute_ds == b.pulse_chute_ds && a.pulse_chute_us == b.pulse_chute_us &&
         a.us_bw_open_ticks == b.us_bw_open_ticks && a.us_bw_debounced == b.us_bw_debounced &&
         a.us_bw_broken_after_lock == b.us_bw_broken_after_lock && a.us_sep_suspect == b.us_sep_suspect &&
         a.us_mpu_bad_ticks == b.us_mpu_bad_ticks && a.us_mpu_good_ticks == b.us_mpu_good_ticks &&
         a.us_mpu_nogo == b.us_mpu_nogo && a.us_bw_pad_bad_ticks == b.us_bw_pad_bad_ticks &&
         a.us_bw_pad_good_ticks == b.us_bw_pad_good_ticks && a.us_bw_nogo == b.us_bw_nogo &&
         a.t_us_bw_break_s == b.t_us_bw_break_s && a.t_us_mpu_spike_s == b.t_us_mpu_spike_s;
}

}  // namespace

static void cpRestartPowerOn() {
  std::printf("CP-RESTART-POWERON（POWER_ON／SOFTWARE／UNKNOWN 不走恢復：不叫管線、狀態不動）\n");
  const ResetCause normal[] = {ResetCause::POWER_ON, ResetCause::SOFTWARE, ResetCause::UNKNOWN};
  for (ResetCause rc : normal) {
    Sim s;
    FakeHooks h;
    s.c.setStateForTest(dirtyState());
    FmRecovery rep;
    CHECK(!s.c.restartRecovery(rc, &h, rep), "正常開機回 false");
    CHECK(!rep.ran && rep.nSteps == 0 && rep.msg == FmRestartMsg::NONE, "正常開機沒有步驟、沒有訊息");
    CHECK(h.total() == 0, "正常開機不叫任何管線動作");
    CHECK(!s.c.centerHold(), "正常開機不回中保持");
    CHECK(sameState(s.c.state(), dirtyState()), "正常開機狀態一欄不動");
  }
}

static void cpRestartReasons() {
  std::printf("CP-RESTART-REASONS（WATCHDOG／PANIC → MCU 斷訊；BROWNOUT → 檢查電力；順序 回中→清佇列→積分→繼續）\n");
  struct Case { ResetCause rc; FmRestartMsg msg; };
  const Case cases[] = {{ResetCause::WATCHDOG, FmRestartMsg::MCU_RESTARTING},
                        {ResetCause::PANIC, FmRestartMsg::MCU_RESTARTING},
                        {ResetCause::BROWNOUT, FmRestartMsg::CHECK_POWER}};
  for (const Case& k : cases) {
    Sim s;
    FakeHooks h;
    s.c.setStateForTest(dirtyState());
    FmRecovery rep;
    CHECK(s.c.restartRecovery(k.rc, &h, rep), "異常重開回 true");
    CHECK(rep.ran && rep.cause == k.rc, "記下原因");
    CHECK(rep.msg == k.msg, "地面站訊息種類對");
    CHECK(rep.nSteps == kFmRecoverySteps, "四步都做");
    CHECK(rep.steps[0] == FmRecoveryStep::CENTER_SERVOS, "第 1 步：舵機回中（在清佇列之前）");
    CHECK(rep.steps[1] == FmRecoveryStep::FLUSH_QUEUES, "第 2 步：清佇列");
    CHECK(rep.steps[2] == FmRecoveryStep::CLEAR_INTEGRATORS, "第 3 步：積分歸零");
    CHECK(rep.steps[3] == FmRecoveryStep::RESUME, "第 4 步：用新值繼續");
    CHECK(h.calls[0] == 1 && h.calls[1] == 1 && h.calls[2] == 1, "三個管線動作各叫一次");
    CHECK(h.order[0] == 0 && h.order[1] == 1 && h.order[2] == 2, "管線動作順序：回中 → 清佇列 → 積分");
    CHECK(s.c.centerHold(), "恢復後回中保持到下一拍");
  }
  {  // hooks 可為空（UsMcu）；force 不看原因（給「當機／醒來」路徑）
    Sim s;
    FmRecovery rep;
    CHECK(s.c.restartRecovery(ResetCause::WATCHDOG, nullptr, rep), "沒有管線端也能跑");
    FakeHooks h;
    Sim s2;
    CHECK(!s2.c.restartRecovery(ResetCause::POWER_ON, &h, rep), "POWER_ON 預設不走");
    CHECK(s2.c.restartRecovery(ResetCause::POWER_ON, &h, rep, true), "force＝true 直接走（可呼叫入口）");
    CHECK(h.calls[0] == 1 && h.calls[1] == 1 && h.calls[2] == 1, "force 也是三個動作各一次");
  }
}

static void cpRestartPreserve() {
  std::printf("CP-RESTART-PRESERVE（飛行狀態原樣：模式、計時、閂鎖、待送脈衝、已下令記憶；DS／US）\n");
  const FmRole roles[] = {FmRole::DS, FmRole::US};
  const ResetCause causes[] = {ResetCause::WATCHDOG, ResetCause::BROWNOUT, ResetCause::PANIC, ResetCause::POWER_ON};
  for (FmRole r : roles) {
    for (ResetCause rc : causes) {
      Sim s(r);
      FakeHooks h;
      s.c.setStateForTest(dirtyState());
      FmRecovery rep;
      (void)s.c.restartRecovery(rc, &h, rep, true);  // force：POWER_ON 也跑一次，狀態同樣不能動
      CHECK(sameState(s.c.state(), dirtyState()), "FmState 一個欄位都沒動");
      const FmState& st = s.c.state();
      CHECK(st.ds == FmMode::COAST && st.us == FmMode::US_COAST, "模式沒被重設");
      CHECK(st.t_liftoff_s == 2.0 && st.t_coast_s == 3.0 && st.t_sep_cmd_s == 4.0 && st.t_fire_s == 1.0, "飛行計時沒清");
      CHECK(st.fire_latched && st.sep_fired && st.chute_ds_fired && st.chute_us_fired, "FIRE 閂、已下令記憶沒清");
      CHECK(st.abort_done && st.us_chute_inhibit, "中止／禁傘記憶沒清");
      CHECK(st.pulse_sep && st.pulse_chute_ds && st.pulse_chute_us, "待送脈衝沒清");
      CHECK(s.c.role() == r, "部署角色不變");
    }
  }
}

static void cpRestartCenterHold() {
  std::printf("CP-RESTART-CENTER（恢復後第一拍舵權 CENTER；第二拍照常；脈衝與模式不受影響）\n");
  {
    Sim s;
    FmState st;
    st.ds = FmMode::COAST;
    st.t_coast_s = 0.0;
    s.c.setStateForTest(st);
    FmRecovery rep;
    (void)s.c.restartRecovery(ResetCause::WATCHDOG, nullptr, rep);
    s.step();
    CHECK(s.o.authority == FmAuthority::CENTER, "恢復後第一拍舵機回中");
    CHECK(s.o.mode == FmMode::COAST, "模式照舊 COAST（沒回 PAD_IDLE）");
    CHECK(!s.c.centerHold(), "回中保持只一拍");
    s.step();
    CHECK(s.o.authority == FmAuthority::CLOSED_LOOP, "第二拍照原本邏輯");
  }
  {
    Sim s;  // 對照：沒恢復就是 CLOSED_LOOP
    FmState st;
    st.ds = FmMode::COAST;
    st.t_coast_s = 0.0;
    s.c.setStateForTest(st);
    s.step();
    CHECK(s.o.authority == FmAuthority::CLOSED_LOOP, "對照：沒恢復 COAST 閉環");
  }
  {  // 恢復拍剛好該分離：分離脈衝照出（回中只改舵權，不吃脈衝）
    Sim s;
    s.t = 3.5;
    FmState st;
    st.ds = FmMode::COAST;
    st.t_coast_s = 0.0;  // 3.5 s ≥ 3.0 s → 該分離
    s.c.setStateForTest(st);
    FmRecovery rep;
    (void)s.c.restartRecovery(ResetCause::PANIC, nullptr, rep);
    s.step();
    CHECK(s.o.sepFire && s.o.sepMask == kFmSepMaskAll, "恢復拍照常下令分離");
    CHECK(s.o.mode == FmMode::SEPARATED, "照常進 SEPARATED");
    CHECK(s.o.authority == FmAuthority::CENTER, "同一拍舵權仍是 CENTER");
  }
}

static void cpRestartThenNormal() {
  std::printf("CP-RESTART-NORMAL（恢復只差一拍舵權；之後逐拍與沒恢復完全一致：轉移沒有改）\n");
  const FmRole roles[] = {FmRole::DS, FmRole::US};
  for (FmRole r : roles) {
    // a：每隔 1.5 s 恢復一次（飛行中各階段都恢復）；b：從不恢復
    Sim a(r), b(r);
    FakeHooks h;
    bool same = true;
    int diffAuth = 0;
    if (r == FmRole::DS) {
      toArmed(a);
      toArmed(b);
      for (Sim* p : {&a, &b}) p->pad(FmPad::COUNTDOWN, 0, 1.0f);
    }
    float v = 0.0f;
    for (int k = 0; k < 20000 && same; ++k) {
      if (r == FmRole::DS) {
        if (k == 900) for (Sim* p : {&a, &b}) p->pad(FmPad::IGNITION, FmPad::FLAG_IGNITER_ON);
        const bool burning = k > 920 && k < 2100;
        for (Sim* p : {&a, &b}) {
          p->in.accel_u_mps2 = burning ? 30.0f : (k > 920 ? -9.8f : 0.0f);
          if (k == 1000) p->umbilicalGone();
          if (p->tSep > 0 && p->t >= p->tSep + 0.030) p->in.sep_switch_open = true;
          if (k == 15000) p->in.contact_ds = true;
        }
        v += a.in.accel_u_mps2 * 1e-3f;
        a.in.v_est_mps = b.in.v_est_mps = std::fabs(v);
      } else {
        a.in.mpu_valid = b.in.mpu_valid = true;
        a.in.mpu_accel_mag_mps2 = b.in.mpu_accel_mag_mps2 = (k >= 920 && k < 1200) ? 35.0f : 2.0f;
        if (k == 5000) a.in.sep_switch_open = b.in.sep_switch_open = true;
        if (k == 15000) a.in.contact_us = b.in.contact_us = true;
      }
      const bool doRec = (k % 1500) == 1499;
      if (doRec) {
        FmRecovery rep;
        (void)a.c.restartRecovery(ResetCause::WATCHDOG, &h, rep);
      }
      a.step();
      b.step();
      if (a.o.authority != b.o.authority) {
        ++diffAuth;
        same = same && doRec && a.o.authority == FmAuthority::CENTER;  // 只有恢復那一拍、且是回中
      }
      same = same && a.o.mode == b.o.mode && a.o.sepFire == b.o.sepFire && a.o.sepMask == b.o.sepMask &&
             a.o.chuteDs == b.o.chuteDs && a.o.chuteDsSide == b.o.chuteDsSide && a.o.chuteUs == b.o.chuteUs &&
             a.o.nEvents == b.o.nEvents && sameState(a.c.state(), b.c.state());
    }
    CHECK(same, "反覆恢復的整段飛行與沒恢復逐拍一致（模式、脈衝、事件、FmState；舵權只差恢復那拍）");
    if (r == FmRole::DS) CHECK(diffAuth >= 1, "（對照有效）DS 至少有一拍舵權不同");
    CHECK(a.nSep == b.nSep && a.nChuteDs == b.nChuteDs && a.nChuteUs == b.nChuteUs, "分離、開傘次數一樣");
    if (r == FmRole::DS) {
      CHECK(a.nSep == 1 && a.nChuteDs == 1, "分離恰一次、開傘恰一次（恢復不重送）");
      CHECK(a.ds() == FmMode::LS_LANDED, "照常落地");
    } else {
      CHECK(a.nChuteUs == 1 && a.c.state().us == FmMode::US_LANDED, "US 照常開傘一次、落地");
    }
  }
}

int main() {
  cpInterlock();
  cpHangfire();
  cpFinalCountdown();
  cpParamDefaults();
  cpNominal();
  cpInhibitSep();
  cpBackupSep();
  cpNoEarlySep();
  cpAbortD12();
  cpAbortTipoff();
  cpWatchdog();
  cpCmdWhitelist();
  cpPadAbortIgnored();
  cpIllegalTrans();
  cpChuteDs();
  cpImuStale();
  cpPadSafe();
  cpSepFail();
  cpFalseSep();
  cpAbortFollowUp();
  cpLandMax();
  cpUs();
  cpUsPadPullFallbackChute();
  cpUsBreakBeforeLock();
  cpUsAbortBeforeLock();
  cpUsDualConfirmExact();
  cpUsBreakOnlyThenLock1();
  cpUsBreakOnlyAfterLock1();
  cpUsDebounceChatter();
  cpUsFailsafeBackup();
  cpUsPadMpuCheck();
  cpUsPadBreakwireCheck();
  cpUsPadNoGoAfterLiftoff();
  cpUsFallbackMpuDeadOnPad();
  cpUsFallbackMpuStuck();
  cpUsFallbackRebootBrokenAtBoot();
  cpUsFallbackRebootIntactThenBreak();
  cpUsSpikeIgnoreNonFinite();
  cpBreakwireHalUnit();
  cpRestartPowerOn();
  cpRestartReasons();
  cpRestartPreserve();
  cpRestartCenterHold();
  cpRestartThenNormal();
  if (g_fail) {
    std::printf("FlightModeCore: FAIL (%d)\n", g_fail);
    return 1;
  }
  std::printf("FlightModeCore: PASS（44 組）\n");
  return 0;
}
