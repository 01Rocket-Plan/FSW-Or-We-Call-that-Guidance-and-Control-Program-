// ======================================================================
// \title  BreakwireInterlockTest.cpp
// \author 唐德遠 MCU組
// \brief  上下級單線開汲極斷線互鎖（UsBreakwireCore ＋ DsBreakwireCore ＋
//         FlightModeCore ＋ UmbilicalLinkCore ＋ PadControllerCore）主機測試。
// ======================================================================
#include <cstdio>
#include <cstdlib>

#include "Components/MCU/FlightMode/BreakwireDriver/BreakwireHal.hpp"
#include "Components/MCU/FlightMode/BreakwireDriver/BreakwireInterlockCore.hpp"
#include "Components/MCU/FlightMode/FlightModeCore.hpp"
#include "Components/Wireless/UmbilicalLink/UmbilicalLinkCore.hpp"
#include "Components/MCU/Platform/PlatformCore.hpp"
#include "Components/Power/NvFlags/NvFlagsCore.hpp"
#include "Components/Power/NvFlags/RamNvStore.hpp"

namespace {

int g_fail = 0;
int g_pass = 0;

#define CHECK(cond, msg)                                                                \
  do {                                                                                  \
    if (!(cond)) {                                                                      \
      std::printf("  [FAIL] L%d: %s\n", __LINE__, msg);                                \
      ++g_fail;                                                                         \
    } else {                                                                            \
      ++g_pass;                                                                         \
    }                                                                                   \
  } while (0)

//! 模擬兩級間單線開汲極實體（線與邏輯：任一端拉低即 LOW；斷線後各自受 10 kΩ 上拉到 3.3 V）
struct SimSharedWire {
  bool connected = true;
  bool shortToGnd = false;
  bool usDriveLow = false;
  bool dsDriveLow = false;

  bool usPinHigh() const {
    if (shortToGnd || usDriveLow) return false;
    if (connected && dsDriveLow) return false;
    return true;
  }
  bool dsPinHigh() const {
    if (shortToGnd || dsDriveLow) return false;
    if (connected && usDriveLow) return false;
    return true;
  }
};

struct NullUart final : PadLink::IUmbilicalUart {
  int write(const std::uint8_t*, std::size_t n) override { return static_cast<int>(n); }
};

struct PairRig {
  SimSharedWire wire;
  Mcu::UsBreakwireCore us;
  Mcu::DsBreakwireCore ds;
  Mcu::UsBwOut usOut{};
  Mcu::DsBwOut dsOut{};
  int dsGoEvents = 0;
  int dsNoGoEvents = 0;
  int dsHoldEvents = 0;
  int usHandoffEvents = 0;

  void step(bool usNoGo, Mcu::FmMode dsMode, int ticks = 1) {
    for (int i = 0; i < ticks; ++i) {
      const bool usPin = wire.usPinHigh();
      const bool dsPin = wire.dsPinHigh();
      usOut = us.tick(usPin, usNoGo);
      dsOut = ds.tick(dsPin, dsMode);
      wire.usDriveLow = usOut.driveLow;
      wire.dsDriveLow = dsOut.driveLow;
      if (usOut.handoffJustLatched) ++usHandoffEvents;
      if (dsOut.event == Mcu::DsBwEvent::US_GO) ++dsGoEvents;
      if (dsOut.event == Mcu::DsBwEvent::US_NOGO) ++dsNoGoEvents;
      if (dsOut.event == Mcu::DsBwEvent::HANDOFF_HOLD_LOW) ++dsHoldEvents;
    }
  }
};

void testNormalPadStartupAndGo() {
  std::printf("CP-BI-01（架上開機：DS 預設 fail-safe NO-GO → 收到 2 個有效半週期轉 GO，US 架上永不報斷線）\n");
  PairRig r;
  NullUart uart;
  PadLink::UmbilicalLinkCore umb(uart, 1);
  umb.setMode(static_cast<std::uint8_t>(Mcu::FmMode::PAD_IDLE));
  umb.setBit(PadLink::kRocketBitHardMask, 0.0);
  CHECK(umb.computeReady(0.0), "requireUsInterlock=false 且從未收到上級結論 → 沿用原本 ready 判斷");
  {
    PadLink::UmbilicalLinkCore req(uart, 1);
    PadLink::UmbilicalLinkParams rp;
    rp.requireUsInterlock = true;
    req.configure(rp);
    req.setMode(static_cast<std::uint8_t>(Mcu::FmMode::PAD_IDLE));
    req.setBit(PadLink::kRocketBitHardMask, 0.0);
    CHECK(!req.computeReady(0.0), "requireUsInterlock=true 且未收到上級結論 → ready=false（fail-safe）");
  }

  bool everBrokenOnPad = false;
  for (int ms = 0; ms < 250; ++ms) {
    r.step(false, Mcu::FmMode::PAD_IDLE, 1);
    if (r.usOut.sepSwitchOpen) everBrokenOnPad = true;
    umb.setBit(PadLink::kRocketBitHardMask, ms * 0.001);
    umb.setUsInterlockGo(r.dsOut.usGo, ms * 0.001);
  }
  CHECK(!everBrokenOnPad, "Phase 1 架上 US 絕不能回報 sepSwitchOpen=true");
  CHECK(r.us.phase() == Mcu::UsBwPhase::PAD_HEARTBEAT, "US 仍在 Phase 1");
  CHECK(r.ds.phase() == Mcu::DsBwPhase::PAD_MONITOR, "DS 仍在 Phase 1");
  CHECK(r.dsOut.usGo && r.dsGoEvents == 1 && r.dsNoGoEvents == 0, "收到有效方波後 DS 轉 GO 且無誤報 NO-GO");
  CHECK(umb.computeReady(0.25), "上級 GO 時 UmbilicalLink ready=true");
}

void testUsMpuNoGoBlocksReadyAndRecovers() {
  std::printf("CP-BI-02／03（US MPU 自檢 NO-GO → 停方波 → DS 300 ms 內撤 ready → 恢復後解除）\n");
  PairRig r;
  Mcu::FlightModeCore fmUs;
  fmUs.setRole(Mcu::FmRole::US);
  NullUart uart;
  PadLink::UmbilicalLinkCore umb(uart, 1);
  umb.setMode(static_cast<std::uint8_t>(Mcu::FmMode::ARMED));

  double t = 0.0;
  Mcu::FmInputs in{};
  Mcu::FmGroundCmd cmd{};
  Mcu::FmOutputs fmOut{};

  for (int i = 0; i < 300; ++i) {
    in.t_s = t;
    in.mpu_valid = true;
    in.mpu_accel_mag_mps2 = 9.81f;
    in.sep_switch_open = r.usOut.sepSwitchOpen;
    fmUs.tick(in, cmd, fmOut);
    r.step(fmOut.usLaunchNoGo, Mcu::FmMode::ARMED, 1);
    umb.setBit(PadLink::kRocketBitHardMask, t);
    umb.setUsInterlockGo(r.dsOut.usGo, t);
    t += 0.001;
  }
  CHECK(r.dsOut.usGo && umb.computeReady(t), "健康時 ready=true");

  for (int i = 0; i < 1350; ++i) {
    in.t_s = t;
    in.mpu_valid = false;
    in.sep_switch_open = r.usOut.sepSwitchOpen;
    fmUs.tick(in, cmd, fmOut);
    r.step(fmOut.usLaunchNoGo, Mcu::FmMode::ARMED, 1);
    umb.setBit(PadLink::kRocketBitHardMask, t);
    umb.setUsInterlockGo(r.dsOut.usGo, t);
    t += 0.001;
  }
  CHECK(fmOut.usMpuNoGo && fmOut.usLaunchNoGo, "US FlightMode 已進 UsMpuNoGo");
  CHECK(!r.usOut.driveLow, "US NO-GO 時必須釋放開汲極");
  CHECK(!r.dsOut.usGo && r.dsNoGoEvents == 1, "DS 逾時後切 NO-GO 並發事件");
  CHECK(!umb.computeReady(t), "US NO-GO 時 UmbilicalLink ready=false");

  for (int i = 0; i < 1200; ++i) {
    in.t_s = t;
    in.mpu_valid = true;
    in.mpu_accel_mag_mps2 = 9.81f;
    in.sep_switch_open = r.usOut.sepSwitchOpen;
    fmUs.tick(in, cmd, fmOut);
    r.step(fmOut.usLaunchNoGo, Mcu::FmMode::ARMED, 1);
    umb.setBit(PadLink::kRocketBitHardMask, t);
    umb.setUsInterlockGo(r.dsOut.usGo, t);
    t += 0.001;
  }
  CHECK(!fmOut.usLaunchNoGo, "US NO-GO 已解除");
  CHECK(r.dsOut.usGo && r.dsGoEvents == 2, "DS 重新確認心跳 → 恢復 GO");
  CHECK(umb.computeReady(t), "恢復 GO 後 ready=true");
}

void testUpperPowerLossAndHangs() {
  std::printf("CP-BI-04／05／06（US 斷電卡高／ESD 卡低／當機拉低／當機釋放 → DS 全轉 NO-GO）\n");
  {
    Mcu::DsBreakwireCore ds;
    Mcu::DsBwOut o{};
    int nogoEv = 0;
    for (int i = 0; i < 305; ++i) {
      o = ds.tick(true, Mcu::FmMode::PAD_IDLE);
      if (o.event == Mcu::DsBwEvent::US_NOGO) ++nogoEv;
    }
    CHECK(!o.usGo && nogoEv == 1, "US 斷電卡高：300 ms 內發 NO-GO 且 usGo=false");
  }
  {
    Mcu::DsBreakwireCore ds;
    Mcu::DsBwOut o{};
    int nogoEv = 0;
    for (int i = 0; i < 305; ++i) {
      o = ds.tick(false, Mcu::FmMode::PAD_IDLE);
      if (o.event == Mcu::DsBwEvent::US_NOGO) ++nogoEv;
    }
    CHECK(!o.usGo && nogoEv == 1, "卡低：300 ms 內發 NO-GO 且 usGo=false");
  }
  {
    PairRig r;
    r.step(false, Mcu::FmMode::PAD_IDLE, 250);
    CHECK(r.dsOut.usGo, "當機前 GO");
    r.wire.usDriveLow = true;
    int noGoAt = -1;
    for (int i = 1; i <= 350; ++i) {
      r.dsOut = r.ds.tick(r.wire.dsPinHigh(), Mcu::FmMode::PAD_IDLE);
      if (!r.dsOut.usGo && noGoAt < 0) noGoAt = i;
    }
    CHECK(!r.dsOut.usGo && noGoAt > 0 && noGoAt <= 301, "US 當機卡低 → 最後有效邊緣起 300 ms 內轉 NO-GO");
  }
  {
    PairRig r;
    r.step(false, Mcu::FmMode::PAD_IDLE, 250);
    CHECK(r.dsOut.usGo, "當機前 GO");
    r.wire.usDriveLow = false;
    int noGoAt = -1;
    for (int i = 1; i <= 350; ++i) {
      r.dsOut = r.ds.tick(r.wire.dsPinHigh(), Mcu::FmMode::PAD_IDLE);
      if (!r.dsOut.usGo && noGoAt < 0) noGoAt = i;
    }
    CHECK(!r.dsOut.usGo && noGoAt > 0 && noGoAt <= 301, "US 當機卡高 → 最後有效邊緣起 300 ms 內轉 NO-GO");
  }
}

void testWireCutAndShortOnPad() {
  std::printf("CP-BI-07／08（架上扯斷或對地短路：DS 轉 NO-GO 擋發射；扯斷後 US 300 ms 收不到脈衝 → 回報斷開）\n");
  {
    PairRig r;
    r.step(false, Mcu::FmMode::PAD_IDLE, 250);
    CHECK(r.dsOut.usGo, "剪斷前 GO");
    r.wire.connected = false;
    bool usEverOpen = false;
    for (int i = 0; i < 400; ++i) {
      r.step(false, Mcu::FmMode::PAD_IDLE, 1);
      if (r.usOut.sepSwitchOpen) usEverOpen = true;
    }
    CHECK(!r.dsOut.usGo && r.dsNoGoEvents == 1, "架上剪斷 → DS 轉 NO-GO");
    CHECK(usEverOpen && r.us.linkLost() && r.us.phase() == Mcu::UsBwPhase::PAD_HEARTBEAT,
          "架上剪斷 → US 收不到 DS 脈衝，300 ms 後回報斷開（退回做法；靠 DS NO-GO 擋發射）");
  }
  {
    PairRig r;
    r.step(false, Mcu::FmMode::PAD_IDLE, 250);
    r.wire.shortToGnd = true;
    bool usEverOpen = false;
    for (int i = 0; i < 400; ++i) {
      r.step(false, Mcu::FmMode::PAD_IDLE, 1);
      if (r.usOut.sepSwitchOpen) usEverOpen = true;
    }
    CHECK(!r.dsOut.usGo && r.dsNoGoEvents == 1, "架上短路 → DS 轉 NO-GO");
    CHECK(!usEverOpen, "架上短路 → US 讀 LOW，視為 DS 持續拉低進 Phase 2，回報連著，不開傘");
  }
}

void testPadChatterRejection() {
  std::printf("CP-BI-09（架上抖動／雜訊拒收：DS 拒收 <30 ms 抖動；US 拒收 <20 ms 低電位干擾）\n");
  const int kChatters[] = {1, 5, 10, 20, 29};
  for (int half : kChatters) {
    Mcu::DsBreakwireCore ds;
    bool everGo = false;
    for (int t = 0; t < 1000; ++t) {
      const bool hi = ((t / half) % 2) == 0;
      const auto o = ds.tick(hi, Mcu::FmMode::PAD_IDLE);
      if (o.usGo) everGo = true;
    }
    CHECK(!everGo, "DS 拒收短於 30 ms 的架上抖動");
  }
  {
    Mcu::DsBreakwireCore ds30, ds75, ds76;
    bool go30 = false, go75 = false, go76 = false;
    for (int t = 0; t < 500; ++t) {
      if (ds30.tick(((t / 30) % 2) == 0, Mcu::FmMode::PAD_IDLE).usGo) go30 = true;
      if (ds75.tick(((t / 75) % 2) == 0, Mcu::FmMode::PAD_IDLE).usGo) go75 = true;
      if (ds76.tick(((t / 76) % 2) == 0, Mcu::FmMode::PAD_IDLE).usGo) go76 = true;
    }
    CHECK(go30 && go75 && !go76, "DS 半週期邊界 30 ms／75 ms 接受，76 ms 拒收");
  }
  {
    // 交接 vs 脈衝邊界：LOW 連續 12 ms 後回 HIGH＝脈衝上限（不交接）；13～19 ms 回 HIGH＝兩者之間（不交接、不算脈衝）；
    // 連續 19 ms 尚未交接，第 20 ms 交接。
    const int kWidths[] = {5, 12, 13, 19};
    for (int w : kWidths) {
      Mcu::UsBreakwireCore us;
      for (int i = 0; i < w; ++i) (void)us.tick(false, false);
      const auto o = us.tick(true, false);
      CHECK(o.phase == Mcu::UsBwPhase::PAD_HEARTBEAT, "短於 20 ms 的 LOW 不觸發交接");
      if (w <= 12) CHECK(us.dsPulseCount() == 1, "2～12 ms LOW 後回 HIGH 算收到 DS 脈衝");
      else CHECK(us.dsPulseCount() == 0, "13～19 ms LOW 不算 DS 脈衝");
    }
    {
      Mcu::UsBreakwireCore us;
      (void)us.tick(false, false);
      const auto o = us.tick(true, false);
      CHECK(us.dsPulseCount() == 0 && o.phase == Mcu::UsBwPhase::PAD_HEARTBEAT, "1 ms LOW 抖動不算 DS 脈衝");
    }
    Mcu::UsBreakwireCore us;
    Mcu::UsBwOut o2{};
    for (int i = 0; i < 19; ++i) {
      o2 = us.tick(false, false);
      CHECK(o2.phase == Mcu::UsBwPhase::PAD_HEARTBEAT, "滿 19 ms 尚未交接");
    }
    o2 = us.tick(false, false);
    CHECK(o2.phase == Mcu::UsBwPhase::BREAKWIRE && o2.handoffJustLatched, "滿 20 ms 剛好閂鎖 Phase 2");
  }
}

void testHandoffBoundariesAndSeparationChute() {
  std::printf("CP-BI-10（交接邊界：HANGFIRE 不交接 → LIFTOFF 交接拉低 → 飛行忽略上級 → 分離扯斷開傘）\n");
  PairRig r;
  r.step(false, Mcu::FmMode::PAD_IDLE, 200);
  CHECK(r.dsOut.usGo, "PAD_IDLE GO");

  r.step(false, Mcu::FmMode::ARMED, 100);
  r.step(false, Mcu::FmMode::HANGFIRE, 100);
  CHECK(r.ds.phase() == Mcu::DsBwPhase::PAD_MONITOR && r.ds.pulseCount() > 0, "ARMED／HANGFIRE 維持 Phase 1（只發在線脈衝）");

  while (!r.us.drivingLow()) r.step(false, Mcu::FmMode::ARMED, 1);

  int handoffMs = -1;
  const int noGoBefore = r.dsNoGoEvents;
  for (int i = 1; i <= 100; ++i) {
    r.step(false, Mcu::FmMode::LIFTOFF, 1);
    if (r.us.phase() == Mcu::UsBwPhase::BREAKWIRE && handoffMs < 0) handoffMs = i;
  }
  CHECK(r.ds.phase() == Mcu::DsBwPhase::FLIGHT_HOLD_LOW && r.dsOut.driveLow && r.dsHoldEvents == 1,
        "DS 離台立刻閂鎖 Phase 2 持續拉低");
  CHECK(handoffMs > 0 && handoffMs <= 80, "最壞相角下 US 在 80 ms 內完成交接進 Phase 2");
  CHECK(r.usHandoffEvents == 1 && !r.usOut.sepSwitchOpen, "交接後線路連著時 sepSwitchOpen=false");

  Mcu::FlightModeCore fmUs;
  fmUs.setRole(Mcu::FmRole::US);
  Mcu::FmInputs in{};
  Mcu::FmGroundCmd cmd{};
  Mcu::FmOutputs fmOut{};
  double t = 0.0;
  for (int i = 0; i < 3500; ++i) {
    r.step(false, Mcu::FmMode::COAST, 1);
    in.t_s = t;
    in.mpu_valid = true;
    in.mpu_accel_mag_mps2 = (i < 50) ? 20.0f : 9.81f;
    in.sep_switch_open = r.usOut.sepSwitchOpen;
    fmUs.tick(in, cmd, fmOut);
    t += 0.001;
  }
  CHECK(r.dsNoGoEvents == noGoBefore, "離台後 DS 忽略上級狀態，不發 NO-GO");
  CHECK(fmOut.mode == Mcu::FmMode::US_WAIT, "分離前 US 停在 US_WAIT");

  r.wire.connected = false;
  bool sawChute = false;
  for (int i = 0; i < 1600; ++i) {
    r.step(false, Mcu::FmMode::COAST, 1);
    in.t_s = t;
    in.mpu_valid = true;
    in.mpu_accel_mag_mps2 = 9.81f;
    in.sep_switch_open = r.usOut.sepSwitchOpen;
    fmUs.tick(in, cmd, fmOut);
    if (fmOut.chuteUs) sawChute = true;
    t += 0.001;
  }
  CHECK(r.dsNoGoEvents == noGoBefore, "分離後斷線 DS 仍不發 NO-GO");
  CHECK(sawChute && fmOut.mode == Mcu::FmMode::US_CHUTE, "分離扯斷後 US 走既有去彈跳與 t_chute_us_s 開傘");
}

void testUpperRebootInFlightBeforeSep() {
  std::printf("CP-BI-11（上級飛行中重開機、分離前：直接偵測 DS 拉低進 Phase 2，分離時仍能開傘）\n");
  SimSharedWire wire;
  wire.dsDriveLow = true;
  Mcu::UsBreakwireCore usFresh;
  Mcu::FlightModeCore fmFresh;
  fmFresh.setRole(Mcu::FmRole::US);

  bool everDroveLow = false;
  bool everOpenBeforeSep = false;
  int handoffMs = -1;
  Mcu::FmInputs in{};
  Mcu::FmGroundCmd cmd{};
  Mcu::FmOutputs fmOut{};
  double t = 0.0;

  for (int i = 1; i <= 200; ++i) {
    const auto o = usFresh.tick(wire.usPinHigh(), false);
    wire.usDriveLow = o.driveLow;
    if (o.driveLow) everDroveLow = true;
    if (o.sepSwitchOpen) everOpenBeforeSep = true;
    if (o.handoffJustLatched) handoffMs = i;
    in.t_s = t;
    in.mpu_valid = true;
    in.mpu_accel_mag_mps2 = 0.0f;
    in.sep_switch_open = o.sepSwitchOpen;
    fmFresh.tick(in, cmd, fmOut);
    t += 0.001;
  }
  CHECK(!everDroveLow, "飛行中重開機起手為釋放，22 ms 內進 Phase 2，從未主動拉低");
  CHECK(handoffMs == 20, "連續讀到 LOW 第 20 拍進 Phase 2");
  CHECK(!everOpenBeforeSep && fmOut.mode == Mcu::FmMode::US_WAIT, "分離前維持 US_WAIT 不早開");

  wire.connected = false;
  bool sawChute = false;
  for (int i = 0; i < 1600; ++i) {
    const auto o = usFresh.tick(wire.usPinHigh(), false);
    in.t_s = t;
    in.mpu_valid = true;
    in.mpu_accel_mag_mps2 = 0.0f;
    in.sep_switch_open = o.sepSwitchOpen;
    fmFresh.tick(in, cmd, fmOut);
    if (fmOut.chuteUs) sawChute = true;
    t += 0.001;
  }
  CHECK(sawChute && fmOut.mode == Mcu::FmMode::US_CHUTE, "飛行中重開機後分離扯斷，退回做法成功開傘");
}

void testSimDsHalBehavior() {
  std::printf("CP-BI-12（SimDsBreakwireHal 預設 10 Hz 心跳讓 DS 進 GO；停心跳／斷線轉 NO-GO）\n");
  Mcu::SimDsBreakwireHal hal;
  hal.configure(21);
  Mcu::DsBreakwireCore ds;
  Mcu::DsBwOut o{};
  for (int i = 0; i < 200; ++i) {
    o = ds.tick(hal.readPinHigh(21), Mcu::FmMode::PAD_IDLE);
    hal.setDriveLow(21, o.driveLow);
  }
  CHECK(o.usGo && ds.totalValidHalves() >= 2, "SimDsBreakwireHal 預設心跳讓 DS 轉 GO");

  hal.setWireCut(true);
  for (int i = 0; i < 350; ++i) {
    o = ds.tick(hal.readPinHigh(21), Mcu::FmMode::PAD_IDLE);
    hal.setDriveLow(21, o.driveLow);
  }
  CHECK(!o.usGo, "SimDsBreakwireHal 剪斷後轉 NO-GO");
}

struct FmRig {
  Mcu::FlightModeCore fm;
  double t = 0.0;
  Mcu::FmOutputs out{};
  bool chute = false;
  FmRig() { fm.setRole(Mcu::FmRole::US); }
  void step(bool sepOpen) {
    Mcu::FmInputs in{};
    Mcu::FmGroundCmd cmd{};
    in.t_s = t;
    in.mpu_valid = true;
    in.mpu_accel_mag_mps2 = 0.0f;  // 重開後滑行／架上靜置，不會重新閂鎖離台
    in.sep_switch_open = sepOpen;
    fm.tick(in, cmd, out);
    if (out.chuteUs) chute = true;
    t += 0.001;
  }
};

void testUpperRebootAfterSeparation() {
  std::printf("CP-BI-13（上級分離後重開機：收不到 DS 脈衝 → 300 ms 後回報斷開 → 退回做法開傘）\n");
  SimSharedWire wire;
  wire.connected = false;  // 已分離：DS 不拉低、脈衝也傳不到
  Mcu::UsBreakwireCore us;
  FmRig f;
  int lostAt = -1;
  for (int i = 1; i <= 2200; ++i) {
    const auto o = us.tick(wire.usPinHigh(), false);
    wire.usDriveLow = o.driveLow;
    if (o.linkLostJustDeclared) lostAt = i;
    f.step(o.sepSwitchOpen);
    if (i == 299) CHECK(!o.sepSwitchOpen, "299 ms 尚未判定斷開");
    if (i == 300) CHECK(o.sepSwitchOpen, "第 300 ms 判定斷開");
  }
  CHECK(lostAt == 300, "開機起 300 ms 沒收到 DS 脈衝 → 判定斷開");
  CHECK(f.chute && f.out.mode == Mcu::FmMode::US_CHUTE, "分離後重開機 → 退回做法開傘");
}

void testUpperRebootOnPadDsHealthy() {
  std::printf("CP-BI-14（上級架上重開機、下級正常：300 ms 內收到 DS 脈衝 → 連著，不開傘）\n");
  PairRig r;
  FmRig f;
  bool everOpen = false;
  for (int i = 0; i < 4000; ++i) {
    r.step(false, Mcu::FmMode::PAD_IDLE, 1);
    if (r.usOut.sepSwitchOpen) everOpen = true;
    f.step(r.usOut.sepSwitchOpen);
  }
  CHECK(!everOpen && !r.us.linkLost() && r.us.dsPulseCount() > 10, "架上收到 DS 脈衝 → 一直回報連著");
  CHECK(!f.chute && f.out.mode == Mcu::FmMode::US_WAIT, "架上重開機不開傘");
  CHECK(r.dsOut.usGo, "DS 排除自己的脈衝後仍正確判定 US 心跳 GO");
}

void testDsLatePowerUp() {
  std::printf("CP-BI-15（下級比上級晚開機：上級先開、300 ms 內下級未發脈衝 → 判定斷開並走退回做法）\n");
  {
    PairRig r;
    FmRig f;
    bool everOpen = false;
    for (int i = 1; i <= 4000; ++i) {
      const bool dsOn = (i >= 200);
      const bool usPin = r.wire.usPinHigh();
      const bool dsPin = r.wire.dsPinHigh();
      r.usOut = r.us.tick(usPin, false);
      if (dsOn) {
        r.dsOut = r.ds.tick(dsPin, Mcu::FmMode::PAD_IDLE);
        r.wire.dsDriveLow = r.dsOut.driveLow;
      } else {
        r.wire.dsDriveLow = false;
      }
      r.wire.usDriveLow = r.usOut.driveLow;
      if (r.usOut.sepSwitchOpen) everOpen = true;
      f.step(r.usOut.sepSwitchOpen);
    }
    CHECK(!everOpen && !f.chute, "DS 晚 200 ms 上電（<300 ms）→ US 在 300 ms 前收到脈衝，不判定斷開、不開傘");
  }
  {
    PairRig r;
    FmRig f;
    int lostAt = -1;
    for (int i = 1; i <= 4000; ++i) {
      const bool dsOn = (i >= 1000);
      const bool usPin = r.wire.usPinHigh();
      const bool dsPin = r.wire.dsPinHigh();
      r.usOut = r.us.tick(usPin, false);
      if (dsOn) {
        r.dsOut = r.ds.tick(dsPin, Mcu::FmMode::PAD_IDLE);
        r.wire.dsDriveLow = r.dsOut.driveLow;
      } else {
        r.wire.dsDriveLow = false;
      }
      r.wire.usDriveLow = r.usOut.driveLow;
      if (r.usOut.linkLostJustDeclared) lostAt = i;
      f.step(r.usOut.sepSwitchOpen);
    }
    CHECK(lostAt == 300, "DS 未上電 → US 第 300 ms 判定斷開");
    CHECK(f.chute, "DS 晚 1000 ms 上電 → 退回做法已開傘（先開下級電源，再開上級）");
  }
}

void testDsPulsesWhenUpperNoGo() {
  std::printf("CP-BI-16（US NO-GO 時 DS 仍持續發脈衝；US 持續釋放仍看得到脈衝 → 連著）\n");
  PairRig r;
  r.step(false, Mcu::FmMode::PAD_IDLE, 300);
  const uint32_t p0 = r.ds.pulseCount();
  r.step(true, Mcu::FmMode::PAD_IDLE, 1000);
  CHECK(r.ds.pulseCount() >= p0 + 15, "US NO-GO 期間 DS 仍持續發脈衝");
  bool everOpen = false;
  for (int i = 0; i < 500; ++i) {
    r.step(true, Mcu::FmMode::PAD_IDLE, 1);
    if (r.usOut.sepSwitchOpen) everOpen = true;
  }
  CHECK(!everOpen && !r.us.linkLost(), "US NO-GO 持續釋放時仍收到 DS 脈衝 → 連著");
  CHECK(!r.dsOut.usGo, "US NO-GO 停方波 → DS 判 NO-GO");
}

void testPulseHeartbeatBoundaries() {
  std::printf("CP-BI-17（DS 自己的脈衝不會被當成心跳：US 停擺時 DS 只看到自己的脈衝 → 不 GO）\n");
  Mcu::DsBreakwireCore ds;
  bool line = true;
  bool everGo = false;
  bool everPulse = false;
  for (int i = 0; i < 2000; ++i) {
    const auto o = ds.tick(line, Mcu::FmMode::PAD_IDLE);
    if (o.usGo) everGo = true;
    if (o.driveLow) everPulse = true;
    line = !o.driveLow;  // US 釋放：線路只受 DS 自己的脈衝影響
  }
  CHECK(everPulse, "DS 有發脈衝");
  CHECK(!everGo && ds.totalValidHalves() == 0, "DS 自己的脈衝不算有效半週期");
}

void testDsPulseOnlyWhenLineHigh() {
  std::printf("CP-BI-18（DS 在線脈衝只在線路 HIGH 時開始：US 拉低期間 DS 不開始脈衝）\n");
  PairRig r;
  bool prevDsLow = false;
  int startsWhileUsLow = 0;
  int starts = 0;
  for (int i = 0; i < 2000; ++i) {
    const bool usWasLow = r.wire.usDriveLow;
    r.step(false, Mcu::FmMode::PAD_IDLE, 1);
    if (r.wire.dsDriveLow && !prevDsLow) {
      ++starts;
      if (usWasLow) ++startsWhileUsLow;
    }
    prevDsLow = r.wire.dsDriveLow;
  }
  CHECK(starts >= 20, "DS 有開始在線脈衝");
  CHECK(startsWhileUsLow == 0, "US 拉低期間 DS 不開始脈衝（脈衝落在 US 釋放半週期）");
}


//! 模擬 DsBreakwireDriver 對 NvFlags 專用 dsLiftoffLatched 欄位的離台紀錄（與驅動相同的清除規則）
struct DsNvRecord {
  NvFlags::RamNvStore store;
  void writeLiftoff() {
    NvFlags::NvFlagsCore c(store);
    (void)c.init();
    (void)c.setDsLiftoffLatched(true);
  }
  bool read() {
    NvFlags::NvFlagsCore c(store);
    (void)c.init();
    return c.dsLiftoffLatched();
  }
  //! 開機：非異常重開且離台紀錄已設 → 清除；回傳讀到的離台紀錄
  bool bootRead(Mcu::ResetCause cause) {
    NvFlags::NvFlagsCore c(store);
    (void)c.init();
    const bool flag = c.dsLiftoffLatched();
    if (!Mcu::isAbnormalReset(cause) && flag) (void)c.setDsLiftoffLatched(false);
    return flag;
  }
};

void testDsAbnormalRebootInFlight() {
  std::printf("CP-BI-19（DS 飛行中、分離前異常重開：有離台紀錄 → 直接 Phase 2 持續拉低，US 維持連著、不開傘）\n");
  const Mcu::ResetCause causes[3] = {Mcu::ResetCause::WATCHDOG, Mcu::ResetCause::BROWNOUT, Mcu::ResetCause::PANIC};
  for (const Mcu::ResetCause cause : causes) {
    PairRig r;
    r.step(false, Mcu::FmMode::PAD_IDLE, 1000);
    r.step(false, Mcu::FmMode::LIFTOFF, 300);
    CHECK(r.ds.phase() == Mcu::DsBwPhase::FLIGHT_HOLD_LOW, "DS 離台後進 Phase 2");
    DsNvRecord nv;
    nv.writeLiftoff();  // 驅動觀察到離台時寫入

    // US 已在 Phase 2
    CHECK(r.us.phase() == Mcu::UsBwPhase::BREAKWIRE, "US 已交接進 Phase 2");

    // DS 異常重開：新的核心，重開期間腳位釋放
    Mcu::DsBreakwireCore fresh;
    r.wire.dsDriveLow = false;
    const bool flag = nv.bootRead(cause);
    const bool resumed = fresh.resumeAfterReboot(cause, flag);
    CHECK(resumed, "異常重開且有離台紀錄 → 直接 Phase 2");
    r.wire.dsDriveLow = true;  // 驅動 configureBoot 立即拉低
    r.ds = fresh;

    Mcu::FlightModeCore fm;
    fm.setRole(Mcu::FmRole::US);
    Mcu::FmInputs in{};
    Mcu::FmGroundCmd cmd{};
    Mcu::FmOutputs fmOut{};
    bool sawOpen = false;
    bool sawChute = false;
    bool dsEverReleased = false;
    double t = 0.0;
    for (int i = 0; i < 3000; ++i) {
      const bool usPin = r.wire.usPinHigh();
      const bool dsPin = r.wire.dsPinHigh();
      r.usOut = r.us.tick(usPin, false);
      // FM-20 不恢復飛行態：重開後 DS 的 FlightMode 回到 PAD_IDLE
      r.dsOut = r.ds.tick(dsPin, Mcu::FmMode::PAD_IDLE);
      r.wire.usDriveLow = r.usOut.driveLow;
      r.wire.dsDriveLow = r.dsOut.driveLow;
      if (!r.dsOut.driveLow) dsEverReleased = true;
      if (r.usOut.sepSwitchOpen) sawOpen = true;
      in.t_s = t;
      in.mpu_valid = true;
      in.mpu_accel_mag_mps2 = 0.0f;
      in.sep_switch_open = r.usOut.sepSwitchOpen;
      fm.tick(in, cmd, fmOut);
      if (fmOut.chuteUs) sawChute = true;
      t += 0.001;
    }
    CHECK(!dsEverReleased, "重開後 DS 持續拉低、不再發 Phase 1 脈衝");
    CHECK(r.ds.phase() == Mcu::DsBwPhase::FLIGHT_HOLD_LOW, "重開後 DS 維持 Phase 2");
    CHECK(!sawOpen && !r.us.linkLost(), "US 一直讀到連著");
    CHECK(!sawChute, "US 不開傘");
    CHECK(nv.read(), "異常重開不清除離台紀錄");
  }
}

void testDsAbnormalRebootOnPad() {
  std::printf("CP-BI-20（DS 架上異常重開、無離台紀錄：維持 Phase 1，不自行進 HOLD_LOW、不誤判 GO）\n");
  const Mcu::ResetCause causes[3] = {Mcu::ResetCause::WATCHDOG, Mcu::ResetCause::BROWNOUT, Mcu::ResetCause::PANIC};
  for (const Mcu::ResetCause cause : causes) {
    // 情境 A：US 正常送心跳
    {
      PairRig r;
      r.step(false, Mcu::FmMode::PAD_IDLE, 1000);
      CHECK(r.ds.usGo(), "重開前 DS 讀到 GO");
      DsNvRecord nv;  // 架上從未離台 → 無紀錄
      Mcu::DsBreakwireCore fresh;
      r.wire.dsDriveLow = false;
      const bool resumed = fresh.resumeAfterReboot(cause, nv.bootRead(cause));
      CHECK(!resumed, "無離台紀錄 → 不進 Phase 2");
      r.ds = fresh;
      bool everHold = false;
      bool everDroveLow = false;
      for (int i = 0; i < 200; ++i) {
        r.step(false, Mcu::FmMode::PAD_IDLE, 1);
        if (r.ds.phase() == Mcu::DsBwPhase::FLIGHT_HOLD_LOW) everHold = true;
        if (r.dsOut.driveLow && r.ds.phase() == Mcu::DsBwPhase::FLIGHT_HOLD_LOW) everDroveLow = true;
      }
      CHECK(!everHold && !everDroveLow, "架上異常重開不自行進 HOLD_LOW");
      CHECK(r.ds.phase() == Mcu::DsBwPhase::PAD_MONITOR, "維持 Phase 1");
      r.step(false, Mcu::FmMode::PAD_IDLE, 800);
      CHECK(r.ds.usGo(), "US 心跳正常時重開後重新確認 GO");
    }
    // 情境 B：US NO-GO（釋放）
    {
      PairRig r;
      r.step(true, Mcu::FmMode::PAD_IDLE, 1000);
      DsNvRecord nv;
      Mcu::DsBreakwireCore fresh;
      r.wire.dsDriveLow = false;
      CHECK(!fresh.resumeAfterReboot(cause, nv.bootRead(cause)), "無離台紀錄 → 不進 Phase 2");
      r.ds = fresh;
      bool everGo = false;
      for (int i = 0; i < 1500; ++i) {
        r.step(true, Mcu::FmMode::PAD_IDLE, 1);
        if (r.ds.usGo()) everGo = true;
      }
      CHECK(!everGo, "US NO-GO 時架上重開不誤判 GO");
      CHECK(r.ds.phase() == Mcu::DsBwPhase::PAD_MONITOR, "維持 Phase 1");
    }
    // 情境 C：US 未上電（線路只靠上拉）
    {
      PairRig r;
      DsNvRecord nv;
      Mcu::DsBreakwireCore fresh;
      CHECK(!fresh.resumeAfterReboot(cause, nv.bootRead(cause)), "無離台紀錄 → 不進 Phase 2");
      r.ds = fresh;
      bool everGo = false;
      for (int i = 0; i < 1500; ++i) {
        const bool dsPin = r.wire.dsPinHigh();
        r.dsOut = r.ds.tick(dsPin, Mcu::FmMode::PAD_IDLE);
        r.wire.dsDriveLow = r.dsOut.driveLow;
        if (r.ds.usGo()) everGo = true;
      }
      CHECK(!everGo && r.ds.phase() == Mcu::DsBwPhase::PAD_MONITOR, "US 未上電時架上重開維持 NO-GO、Phase 1");
    }
  }
}

void testDsNormalPowerOnWithStaleFlag() {
  std::printf("CP-BI-21（正常上電／軟體重開帶著舊離台紀錄：清除紀錄並維持 Phase 1）\n");
  const Mcu::ResetCause causes[3] = {Mcu::ResetCause::POWER_ON, Mcu::ResetCause::SOFTWARE, Mcu::ResetCause::UNKNOWN};
  for (const Mcu::ResetCause cause : causes) {
    PairRig r;
    DsNvRecord nv;
    nv.writeLiftoff();  // 上次飛行留下的紀錄
    Mcu::DsBreakwireCore fresh;
    const bool flag = nv.bootRead(cause);
    CHECK(flag, "開機時讀到舊離台紀錄");
    CHECK(!fresh.resumeAfterReboot(cause, flag), "非異常重開即使有紀錄也不進 Phase 2");
    CHECK(!nv.read(), "非異常重開清除離台紀錄");
    r.ds = fresh;
    bool everHold = false;
    for (int i = 0; i < 1000; ++i) {
      r.step(false, Mcu::FmMode::PAD_IDLE, 1);
      if (r.ds.phase() == Mcu::DsBwPhase::FLIGHT_HOLD_LOW) everHold = true;
    }
    CHECK(!everHold && r.ds.phase() == Mcu::DsBwPhase::PAD_MONITOR, "維持 Phase 1");
    CHECK(r.ds.usGo(), "US 心跳正常 → GO");
  }
  // 核心層：異常重開但無紀錄、非異常重開有紀錄，皆不進 Phase 2
  Mcu::DsBreakwireCore a;
  CHECK(!a.resumeAfterReboot(Mcu::ResetCause::WATCHDOG, false), "異常重開無紀錄 → Phase 1");
  Mcu::DsBreakwireCore b;
  CHECK(!b.resumeAfterReboot(Mcu::ResetCause::POWER_ON, true), "正常上電有紀錄 → Phase 1");
  Mcu::DsBreakwireCore c;
  CHECK(c.resumeAfterReboot(Mcu::ResetCause::PANIC, true) && c.phase() == Mcu::DsBwPhase::FLIGHT_HOLD_LOW,
        "異常重開有紀錄 → Phase 2");
  CHECK(!c.resumeAfterReboot(Mcu::ResetCause::PANIC, true), "已在 Phase 2 不重複處理");
}
void testDsLiftoffRecordIndependent() {
  std::printf("CP-BI-22（dsLiftoffLatched 是專用欄位：NvFlags phase 不觸發恢復，寫入失敗可重試）\n");
  // phase 即使留有舊版借用的值，也不當成離台紀錄
  {
    DsNvRecord nv;
    {
      NvFlags::NvFlagsCore c(nv.store);
      (void)c.init();
      (void)c.setPhase(0x44534C31u, 0);
    }
    Mcu::DsBreakwireCore fresh;
    const bool flag = nv.bootRead(Mcu::ResetCause::WATCHDOG);
    CHECK(!flag, "phase 的值不代表 dsLiftoffLatched");
    CHECK(!fresh.resumeAfterReboot(Mcu::ResetCause::WATCHDOG, flag), "只有 phase 有值時不進 Phase 2");
    CHECK(!fresh.usGo() && fresh.phase() == Mcu::DsBwPhase::PAD_MONITOR, "維持 Phase 1、NO-GO");

    nv.writeLiftoff();
    CHECK(nv.read(), "寫入 dsLiftoffLatched 後重新載入仍為 true");
    CHECK(nv.bootRead(Mcu::ResetCause::POWER_ON), "正常上電讀到 dsLiftoffLatched");
    CHECK(!nv.read(), "正常上電清除 dsLiftoffLatched");
    NvFlags::NvFlagsCore c(nv.store);
    (void)c.init();
    CHECK(c.phase() == 0x44534C31u, "寫入與清除 dsLiftoffLatched 都不改 phase");
  }
  // 寫入失敗：保留原值，之後可重試
  {
    NvFlags::RamNvStore store;
    NvFlags::NvFlagsCore c(store);
    (void)c.init();
    store.setFailWrites(true);
    CHECK(c.setDsLiftoffLatched(true) == NvFlags::CoreStatus::Failure, "寫入失敗回報 Failure");
    CHECK(!c.dsLiftoffLatched(), "設定失敗維持 false");
    store.setFailWrites(false);
    CHECK(c.setDsLiftoffLatched(true) == NvFlags::CoreStatus::Success && c.dsLiftoffLatched(), "重試設定成功");
    store.setFailWrites(true);
    CHECK(c.setDsLiftoffLatched(false) == NvFlags::CoreStatus::Failure, "清除失敗回報 Failure");
    CHECK(c.dsLiftoffLatched(), "清除失敗維持 true");
    store.setFailWrites(false);
    CHECK(c.setDsLiftoffLatched(false) == NvFlags::CoreStatus::Success && !c.dsLiftoffLatched(), "重試清除成功");
  }
}

}  // namespace

int main() {
  testNormalPadStartupAndGo();
  testUsMpuNoGoBlocksReadyAndRecovers();
  testUpperPowerLossAndHangs();
  testWireCutAndShortOnPad();
  testPadChatterRejection();
  testHandoffBoundariesAndSeparationChute();
  testUpperRebootInFlightBeforeSep();
  testSimDsHalBehavior();
  testUpperRebootAfterSeparation();
  testUpperRebootOnPadDsHealthy();
  testDsLatePowerUp();
  testDsPulsesWhenUpperNoGo();
  testPulseHeartbeatBoundaries();
  testDsPulseOnlyWhenLineHigh();
  testDsAbnormalRebootInFlight();
  testDsAbnormalRebootOnPad();
  testDsNormalPowerOnWithStaleFlag();
  testDsLiftoffRecordIndependent();

  std::printf("\nBreakwireInterlockTest: %d passed, %d failed\n", g_pass, g_fail);
  return (g_fail == 0) ? 0 : 1;
}
