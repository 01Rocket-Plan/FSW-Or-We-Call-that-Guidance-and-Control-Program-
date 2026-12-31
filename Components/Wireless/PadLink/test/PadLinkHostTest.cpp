// PadLinkHostTest：Issue #24 箭↔架（臍帶，雙向）／架↔地面（NRF24）／架上主控 host 自測
// 不需要 F´。金鑰：只用明顯假的測試驗證器，不是密碼學、不能上飛行。
#include "Components/Wireless/PadLink/PadCmdGate.hpp"
#include "Components/Wireless/PadController/PadControllerCore.hpp"
#include "Components/Wireless/PadLink/PadLinkCodec.hpp"
#include "Components/Wireless/UmbilicalLink/UmbilicalLinkCore.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

using namespace PadLink;

namespace {

int g_fail = 0;
#define CHECK(c)                                                         \
  do {                                                                   \
    if (!(c)) {                                                          \
      std::printf("CHECK failed: %s (%s:%d)\n", #c, __FILE__, __LINE__); \
      ++g_fail;                                                          \
    }                                                                    \
  } while (0)

// FAKE_TEST_ONLY：簡單的鍵控雜湊，只用來測試流程；飛行要接 HMAC-SHA256（PR #13）。
const std::uint8_t kFakeKey[] = "FAKE_PAD_TEST_KEY_DO_NOT_FLY";
void fakeTag(const std::uint8_t* msg, std::size_t n, std::uint8_t out[kCmdTagBytes]) {
  std::uint32_t h = 2166136261u;
  for (std::size_t i = 0; i < sizeof(kFakeKey); ++i) h = (h ^ kFakeKey[i]) * 16777619u;
  for (std::size_t i = 0; i < n; ++i) h = (h ^ msg[i]) * 16777619u;
  for (std::size_t i = 0; i < kCmdTagBytes; ++i) {
    h = (h ^ static_cast<std::uint32_t>(i)) * 16777619u;
    out[i] = static_cast<std::uint8_t>(h >> 24);
  }
}
struct FakeAuth : IPadCmdAuth {
  bool verify(const std::uint8_t* msg, std::size_t n, const std::uint8_t* tag) override {
    std::uint8_t want[kCmdTagBytes];
    fakeTag(msg, n, want);
    std::uint8_t diff = 0;
    for (std::size_t i = 0; i < kCmdTagBytes; ++i) diff |= static_cast<std::uint8_t>(want[i] ^ tag[i]);
    return diff == 0;
  }
};

std::vector<std::uint8_t> cmdFrame(PadCmdOp op, std::uint32_t counter, std::uint8_t bootId,
                                   bool goodTag = true) {
  GroundCmdMsg c;
  c.op = op;
  c.counter = counter;
  c.bootId = bootId;
  std::uint8_t mac[PadCmdGate::kMacMsgBytes];
  const std::size_t n = PadCmdGate::buildMacMessage(bootId, counter, op, mac, sizeof(mac));
  fakeTag(mac, n, c.tag);
  if (!goodTag) c.tag[0] ^= 0x01u;
  std::uint8_t p[kGroundCmdBytes];
  packGroundCmd(c, p, sizeof(p));
  std::vector<std::uint8_t> f(kMaxFrameBytes);
  f.resize(encodeFrame(PadMsgType::GROUND_CMD, 0, p, sizeof(p), f.data(), f.size()));
  return f;
}

// 臍帶回送：UmbilicalLinkCore（箭）寫出的位元組直接餵 PadControllerCore（架）。
struct LoopUart : IUmbilicalUart {
  PadControllerCore* pad = nullptr;
  double now = 0.0;
  bool connected = true;
  int write(const std::uint8_t* d, std::size_t n) override {
    if (!connected) return 0;
    if (pad != nullptr) pad->onUmbilicalBytes(d, n, now);
    return static_cast<int>(n);
  }
};

constexpr std::uint8_t kBoot = 7;
constexpr std::uint16_t kBitAllOk = kRocketBitHardMask | BIT_SD_OK | BIT_TLM_OK;
constexpr double kPi = 3.14159265358979323846;
double degToRad(double deg) { return deg * (kPi / 180.0); }

PadInputs greenInputs() {
  PadInputs in;
  in.seated = true;
  in.continuity = true;
  in.keyOn = true;
  in.railJam = false;
  in.tilt_rad = degToRad(5.0);  // 標稱發射角：離垂線 5°（仰角 85°），在 2°～8° 窗內（Status #11）
  in.padV_V = 12.4;
  in.load_N = 20.0;  // 箭靜置在架上（假設約 2 kg）
  return in;
}

struct EvRec : IPadEvents {
  PadReason lastCmdReason = PadReason::NONE;
  int stateChanges = 0;
  int badParams = 0;
  void onStateChange(PadState, PadState, PadReason) override { ++stateChanges; }
  void onCommand(PadCmdOp, PadCmdResult, PadReason why) override { lastCmdReason = why; }
  void onBadParams(const PadParams&) override { ++badParams; }
};

//! 一套「架＋箭＋地面」模擬：1 kHz 跑架（1 ms 一拍），10 Hz 送臍帶，5 Hz 送地面心跳。
//! autoClamp：模擬夾持機構，鬆夾持命令發出後 clampLatencyTicks 拍讀到開到位。
struct Rig {
  FakeAuth auth;
  EvRec ev;
  PadControllerCore pad{&auth, kBoot, &ev};
  LoopUart uart;
  UmbilicalLinkCore rocket{uart, 3};
  PadInputs in = greenInputs();
  std::uint16_t bit = kBitAllOk;
  long steps = 0;
  PadOutputs out;
  double t = 0.0;
  std::uint32_t ctr = 0;
  bool groundAlive = true;
  bool everIgniterWithoutKey = false;
  bool clampReleasedThenLocked = false;
  bool sawClampRelease = false;
  bool autoClamp = true;
  int clampLatencyTicks = 20;  // 假設 clampActuatorLatency_s＝0.02 s
  int releasedTicks = 0;

  Rig() {
    uart.pad = &pad;
    rocket.setMode(kModePadIdle);
    rocket.setBattV(15.8);
  }
  PadCmdResult send(PadCmdOp op, bool goodTag = true) {
    const auto f = cmdFrame(op, ++ctr, kBoot, goodTag);
    return pad.onGroundPacket(f.data(), f.size(), t);
  }
  void step(double dt = 0.001) {
    t += dt;
    ++steps;
    uart.now = t;
    rocket.setBit(bit, t);
    rocket.tick(t);
    if (groundAlive && steps % 200 == 0) send(PadCmdOp::HEARTBEAT);
    if (autoClamp && releasedTicks >= clampLatencyTicks) in.clampOpen = true;
    out = pad.tick(in, t);
    if (out.clampRelease) ++releasedTicks;
    // 架 → 箭（臍帶）：10 Hz（每 100 拍）回送架狀態
    if (steps % 100 == 0 && uart.connected) {
      std::uint8_t f[kMaxFrameBytes];
      const std::size_t n = pad.buildUmbilicalFrame(f, sizeof(f));
      rocket.onUmbilicalBytes(f, n, t);
    }
    if (out.igniterOn && !in.keyOn) everIgniterWithoutKey = true;
    if (sawClampRelease && !out.clampRelease) clampReleasedThenLocked = true;
    if (out.clampRelease) sawClampRelease = true;
  }
  void run(double sec) {
    const int n = static_cast<int>(sec * 1000.0 + 0.5);
    for (int i = 0; i < n; ++i) step();
  }
  void warmUp() { run(1.0); }
};

// ---------------------------------------------------------------------------

void testCodecRoundTripAndCrc() {
  RocketStatusMsg r;
  r.flightMode = 1;
  r.bitFlags = kBitAllOk;
  r.ready = true;
  r.battV_mV = 15800;
  r.bootCount = 9;
  std::uint8_t p[kRocketStatusBytes];
  CHECK(packRocketStatus(r, p, sizeof(p)) == kRocketStatusBytes);
  std::uint8_t f[kMaxFrameBytes];
  const std::size_t n = encodeFrame(PadMsgType::ROCKET_STATUS, 0x1234, p, sizeof(p), f, sizeof(f));
  CHECK(n == kOverheadBytes + kRocketStatusBytes);
  DecodedFrame d;
  CHECK(decodeFrame(f, n, d));
  CHECK(d.seq == 0x1234 && d.type == PadMsgType::ROCKET_STATUS);
  RocketStatusMsg r2;
  CHECK(unpackRocketStatus(d.payload, d.len, r2));
  CHECK(r2.ready && r2.battV_mV == 15800 && r2.bitFlags == kBitAllOk && r2.bootCount == 9);
  f[7] ^= 0x40u;  // 翻一個位元
  CHECK(!decodeFrame(f, n, d));
  // CRC-16/CCITT-FALSE 標準測試向量 "123456789" → 0x29B1
  CHECK(crc16Ccitt(reinterpret_cast<const std::uint8_t*>("123456789"), 9) == 0x29B1u);
  // 架 → 箭 PadToRocket 往返
  PadToRocketMsg pr;
  pr.padState = static_cast<std::uint8_t>(PadState::COUNTDOWN);
  pr.lastReason = 0;
  pr.countdown_ds = 123;
  pr.flags = PTR_ROCKET_LINK_OK;
  pr.padBootId = 7;
  std::uint8_t pp[kPadToRocketBytes];
  CHECK(packPadToRocket(pr, pp, sizeof(pp)) == kPadToRocketBytes);
  PadToRocketMsg pr2;
  CHECK(unpackPadToRocket(pp, sizeof(pp), pr2));
  CHECK(pr2.padState == 2 && pr2.countdown_ds == 123 && pr2.flags == PTR_ROCKET_LINK_OK &&
        pr2.padBootId == 7);
  pp[0] = 9;  // 不存在的 PadState
  CHECK(!unpackPadToRocket(pp, sizeof(pp), pr2));
  pp[0] = 2;
  pp[4] = 0x80u;  // 未定義旗標
  CHECK(!unpackPadToRocket(pp, sizeof(pp), pr2));
  CHECK(!unpackPadToRocket(pp, sizeof(pp) - 1, pr2));
  // 酬載過長拒絕
  std::uint8_t big[kMaxPayload + 1] = {};
  CHECK(encodeFrame(PadMsgType::PAD_STATUS, 0, big, sizeof(big), f, sizeof(f)) == 0);
}

void testEveryMessageFitsNrf24() {
  CHECK(kMaxFrameBytes == kNrf24PayloadBytes);
  CHECK(kOverheadBytes + kPadStatusBytes <= kNrf24PayloadBytes);
  CHECK(kOverheadBytes + kGroundCmdBytes <= kNrf24PayloadBytes);
  PadControllerCore pad(nullptr, 1);
  std::uint8_t f[kMaxFrameBytes];
  CHECK(pad.buildStatusFrame(f, sizeof(f)) <= kNrf24PayloadBytes);
  CHECK(pad.buildUmbilicalFrame(f, sizeof(f)) == kOverheadBytes + kPadToRocketBytes);
  CHECK(cmdFrame(PadCmdOp::ARM, 1, 1).size() <= kNrf24PayloadBytes);
}

void testStreamDeframerResync() {
  RocketStatusMsg r;
  r.ready = true;
  std::uint8_t p[kRocketStatusBytes];
  packRocketStatus(r, p, sizeof(p));
  std::uint8_t good[kMaxFrameBytes];
  const std::size_t n = encodeFrame(PadMsgType::ROCKET_STATUS, 5, p, sizeof(p), good, sizeof(good));
  std::vector<std::uint8_t> s = {0x00, 0xA5, 0xA5, 0x13, 0xFF};  // 雜訊＋假 sync
  std::vector<std::uint8_t> bad(good, good + n);
  bad[8] ^= 0x01u;  // 壞 CRC 的一幀
  s.insert(s.end(), bad.begin(), bad.end());
  s.insert(s.end(), good, good + n);
  StreamDeframer df;
  DecodedFrame d;
  int got = 0;
  for (std::uint8_t b : s) {
    if (df.push(b, d)) ++got;
  }
  CHECK(got == 1);
  CHECK(d.seq == 5);
  CHECK(df.crcErrors() == 1);
}

void testCmdGate() {
  FakeAuth auth;
  PadCmdGate g(&auth, kBoot);
  auto chk = [&](PadCmdOp op, std::uint32_t c, std::uint8_t boot, bool good) {
    const auto f = cmdFrame(op, c, boot, good);
    DecodedFrame d;
    GroundCmdMsg m;
    decodeFrame(f.data(), f.size(), d);
    unpackGroundCmd(d.payload, d.len, m);
    return g.check(m);
  };
  CHECK(chk(PadCmdOp::ARM, 1, kBoot, false) == PadCmdResult::AUTH_FAIL);
  CHECK(chk(PadCmdOp::ARM, 1, kBoot, true) == PadCmdResult::ACCEPTED);
  CHECK(chk(PadCmdOp::ARM, 1, kBoot, true) == PadCmdResult::REPLAY);
  CHECK(chk(PadCmdOp::LAUNCH, 2, kBoot + 1, true) == PadCmdResult::WRONG_BOOT);  // 上次開機的封包
  CHECK(chk(PadCmdOp::ABORT, 0, 0, false) != PadCmdResult::ACCEPTED);  // ABORT 要簽名（#42 C1）
  CHECK(chk(PadCmdOp::ABORT, 2, kBoot, false) == PadCmdResult::AUTH_FAIL);  // 偽造的 ABORT 擋掉
  CHECK(chk(PadCmdOp::DISARM, 0, 0, false) != PadCmdResult::ACCEPTED);  // DISARM 也要簽名
  CHECK(chk(PadCmdOp::DISARM, 2, kBoot, false) == PadCmdResult::AUTH_FAIL);  // 偽造的 DISARM 擋掉
  CHECK(g.lastCounter() == 1u);                                        // 失敗的不推進計數器
  CHECK(chk(PadCmdOp::ABORT, 2, kBoot, true) == PadCmdResult::ACCEPTED);  // 簽過名的 ABORT 收
  CHECK(g.lastCounter() == 2u);
  CHECK(chk(PadCmdOp::HEARTBEAT, 3, kBoot, false) == PadCmdResult::AUTH_FAIL);
  CHECK(chk(PadCmdOp::DISARM, 3, kBoot, true) == PadCmdResult::ACCEPTED);  // 簽過名的 DISARM 收
  CHECK(g.lastCounter() == 3u);
  CHECK(chk(PadCmdOp::DISARM, 3, kBoot, true) == PadCmdResult::REPLAY);  // 重放的 DISARM 擋掉
  for (std::uint8_t op = 0; op < 0xFFu; ++op) {  // 不認得的 op 也一律要簽名
    CHECK(PadCmdGate::requiresAuth(static_cast<PadCmdOp>(op)));
  }
  PadCmdGate none(nullptr, kBoot);  // 沒接驗證器 → deny-by-default
  GroundCmdMsg m;
  m.op = PadCmdOp::ARM;
  m.counter = 1;
  m.bootId = kBoot;
  CHECK(none.check(m) == PadCmdResult::NO_VERIFIER);
}

void testNominalLaunch() {
  Rig r;
  r.warmUp();
  CHECK(r.pad.state() == PadState::SAFE);
  CHECK((r.pad.interlocks() & kPadPermitMask) == kPadPermitMask);
  CHECK(!r.out.igniterOn && !r.out.clampRelease);
  // 雙向：箭收得到架狀態，且知道架有看到自己的 READY
  CHECK(r.rocket.padLinkOk(r.t));
  CHECK(r.rocket.lastPadStatus().padState == static_cast<std::uint8_t>(PadState::SAFE));
  CHECK(r.rocket.lastPadStatus().flags & PTR_ROCKET_LINK_OK);
  CHECK(r.rocket.lastPadStatus().padBootId == kBoot);
  CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::ACCEPTED);
  CHECK(r.pad.state() == PadState::ARMED);
  CHECK(r.send(PadCmdOp::LAUNCH) == PadCmdResult::ACCEPTED);
  CHECK(r.pad.state() == PadState::COUNTDOWN);
  r.run(29.5);
  CHECK(r.pad.state() == PadState::COUNTDOWN);
  CHECK(!r.out.igniterOn);
  CHECK(r.rocket.lastPadStatus().padState == static_cast<std::uint8_t>(PadState::COUNTDOWN));
  CHECK(r.rocket.lastPadStatus().countdown_ds > 0 && r.rocket.lastPadStatus().countdown_ds <= 6);
  for (int i = 0; i < 1000 && !r.out.igniterOn; ++i) r.step();  // 走到 T＝0
  CHECK(r.pad.state() == PadState::IGNITION);
  CHECK(r.out.igniterOn && !r.out.clampRelease);  // 先點、夾持還鎖著
  {
    // 臍帶 10 Hz 不一定剛好在 IGNITION 這 21 ms 內送，這裡直接送一幀給箭看
    std::uint8_t f[kMaxFrameBytes];
    const std::size_t n = r.pad.buildUmbilicalFrame(f, sizeof(f));
    r.rocket.onUmbilicalBytes(f, n, r.t);
  }
  CHECK(r.rocket.lastPadStatus().flags & PTR_IGNITER_ON);
  CHECK(!(r.rocket.lastPadStatus().flags & PTR_CLAMP_RELEASED));
  r.in.thrustOk = true;  // 點火延遲當 0：T+1 ms 起就有推力
  r.run(0.01);
  CHECK(r.pad.state() == PadState::IGNITION);  // 還沒持續滿 thrustConfirm_s（0.02 s）
  r.run(0.03);
  CHECK(r.pad.state() == PadState::RELEASED);
  CHECK(!r.out.igniterOn && r.out.clampRelease);
  r.run(0.1);  // 讓下一幀 PadToRocket 送到箭
  CHECK(r.pad.state() == PadState::RELEASED);
  CHECK(r.rocket.lastPadStatus().padState == static_cast<std::uint8_t>(PadState::RELEASED));
  CHECK((r.rocket.lastPadStatus().flags & (PTR_THRUST_CONFIRMED | PTR_CLAMP_RELEASED)) ==
        (PTR_THRUST_CONFIRMED | PTR_CLAMP_RELEASED));
  // 起飛：臍帶拔脫、掛耳離軌；架上不應報錯
  r.uart.connected = false;
  r.in.offRail = true;
  r.in.seated = false;
  r.step();
  CHECK(r.pad.state() == PadState::LIFTED_OFF);
  CHECK(r.pad.lastReason() == PadReason::NONE);
  r.run(2.0);
  CHECK(r.pad.state() == PadState::LIFTED_OFF);
  CHECK(r.out.clampRelease && !r.out.igniterOn);
  CHECK(!r.clampReleasedThenLocked);
  CHECK(!r.everIgniterWithoutKey);
  // 箭這端：架狀態斷了是預期的，只標 padLinkOk=false，保留最後一筆
  CHECK(!r.rocket.padLinkOk(r.t));
  CHECK(r.rocket.lastPadStatus().flags & PTR_CLAMP_RELEASED);
  // 一次開機只點一次
  CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::REJECTED);
}

void testArmRejectedWhenAnyRed() {
  struct Case {
    void (*apply)(Rig&);
    PadReason want;
  } cases[] = {
      {[](Rig& r) { r.in.seated = false; }, PadReason::NOT_SEATED},
      {[](Rig& r) { r.in.continuity = false; }, PadReason::NO_CONTINUITY},
      {[](Rig& r) { r.in.keyOn = false; }, PadReason::KEY_OFF},
      {[](Rig& r) { r.in.tilt_rad = 0.2; }, PadReason::TILT},
      {[](Rig& r) { r.in.tilt_rad = 0.0; }, PadReason::TILT},  // 太直也不給 ARM（Status #11）
      {[](Rig& r) { r.in.railJam = true; }, PadReason::RAIL_JAM},
      {[](Rig& r) { r.in.padV_V = 9.0; }, PadReason::PAD_POWER},
      {[](Rig& r) { r.uart.connected = false; }, PadReason::ROCKET_LINK_LOST},
  };
  for (const Case& c : cases) {
    Rig r;
    r.warmUp();
    c.apply(r);
    r.run(1.0);
    CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::REJECTED);
    CHECK(r.pad.state() == PadState::SAFE);
    CHECK(r.pad.lastReason() == c.want);
  }
  // 箭體沒 READY（硬擋 BIT 沒過）
  Rig r;
  r.warmUp();
  for (int i = 0; i < 100; ++i) {
    r.t += 0.01;
    r.uart.now = r.t;
    r.rocket.setBit(kBitAllOk & static_cast<std::uint16_t>(~BIT_IMU_OK), r.t);
    r.rocket.tick(r.t);
    if (i % 20 == 0) r.send(PadCmdOp::HEARTBEAT);
    r.pad.tick(r.in, r.t);
  }
  CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::REJECTED);
  CHECK(r.pad.lastReason() == PadReason::ROCKET_NOT_READY);
}

void testNoGroundLinkNoArm() {
  Rig r;
  r.groundAlive = false;
  r.run(1.0);
  // 第一包簽名 ARM 本身會讓地面鏈路變綠，所以要測「只有偽造心跳」的情況：
  for (int i = 0; i < 5; ++i) {
    const auto f = cmdFrame(PadCmdOp::HEARTBEAT, 1000 + i, kBoot, false);
    r.pad.onGroundPacket(f.data(), f.size(), r.t);
  }
  r.step();
  CHECK(!(r.pad.interlocks() & IL_GROUND_LINK_OK));  // 偽造心跳不算鏈路
  CHECK(r.send(PadCmdOp::ARM, false) == PadCmdResult::AUTH_FAIL);
  CHECK(r.pad.state() == PadState::SAFE);
}

void testLaunchNeedsArmFirst() {
  Rig r;
  r.warmUp();
  CHECK(r.send(PadCmdOp::LAUNCH) == PadCmdResult::REJECTED);
  CHECK(r.pad.state() == PadState::SAFE);
}

void testRedDuringCountdownNeedsFullRearm() {
  Rig r;
  r.warmUp();
  r.send(PadCmdOp::ARM);
  r.send(PadCmdOp::LAUNCH);
  r.run(10.0);
  r.in.seated = false;  // 間歇 seated=false
  r.step();
  CHECK(r.pad.state() == PadState::SAFE);
  CHECK(r.pad.lastReason() == PadReason::NOT_SEATED);
  r.in.seated = true;
  r.run(1.0);
  CHECK(r.pad.state() == PadState::SAFE);  // 不會自動恢復
  CHECK(r.send(PadCmdOp::LAUNCH) == PadCmdResult::REJECTED);  // 要重走 ARM → LAUNCH
  CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::ACCEPTED);
  CHECK(!r.pad.ignitionUsed());
}

// 偽造（沒簽名／簽錯）的 DISARM 不能停倒數；簽過名的才行（DISARM 在 COUNTDOWN 也會退回 SAFE）。
void testForgedDisarmDuringCountdownIgnored() {
  Rig r;
  r.warmUp();
  CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::ACCEPTED);
  CHECK(r.send(PadCmdOp::LAUNCH) == PadCmdResult::ACCEPTED);
  r.run(1.0);
  CHECK(r.send(PadCmdOp::DISARM, false) == PadCmdResult::AUTH_FAIL);
  CHECK(r.pad.state() == PadState::COUNTDOWN);
  CHECK(r.send(PadCmdOp::DISARM) == PadCmdResult::ACCEPTED);
  CHECK(r.pad.state() == PadState::SAFE);
  CHECK(r.pad.lastReason() == PadReason::CMD_DISARM);
}

void testGroundLossDuringCountdownAborts() {
  Rig r;
  r.warmUp();
  r.send(PadCmdOp::ARM);
  r.send(PadCmdOp::LAUNCH);
  r.run(5.0);
  r.groundAlive = false;
  r.run(1.5);
  CHECK(r.pad.state() == PadState::SAFE);
  CHECK(r.pad.lastReason() == PadReason::GROUND_LINK_LOST);
  CHECK(!r.pad.ignitionUsed());
}

// 走到 T＝0 那一拍就停（點火延遲當 0，期限 T+0.05，所以不能多跑）。extraWarm_s 只是讓浮點時間值不同。
void reachIgnition(Rig& r, double extraWarm_s = 0.0) {
  r.warmUp();
  r.run(extraWarm_s);
  r.send(PadCmdOp::ARM);
  r.send(PadCmdOp::LAUNCH);
  for (int i = 0; i < 31000 && !r.out.igniterOn; ++i) r.step();
  CHECK(r.pad.state() == PadState::IGNITION);
  CHECK(std::fabs(r.pad.missionTime_s()) < 1e-9);  // 停在 T＝0
}

void testHangFire() {
  Rig r;
  reachIgnition(r);
  CHECK(r.pad.state() == PadState::IGNITION);
  r.run(0.05);  // T+0.05：期限那一拍，還在等
  CHECK(r.pad.state() == PadState::IGNITION);
  r.step();     // T+0.051：過了期限都沒推力
  CHECK(r.pad.state() == PadState::HANG_FIRE);
  CHECK(r.pad.lastReason() == PadReason::NO_THRUST);
  CHECK(!r.out.igniterOn && !r.out.clampRelease);  // 點火關、夾持保持鎖死
  r.run(5.0);
  CHECK(r.pad.state() == PadState::HANG_FIRE);  // 不自動重試
  CHECK(r.pad.ignitionUsed());
  CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::REJECTED);
  CHECK(r.ev.lastCmdReason == PadReason::IGNITION_LOCKED);  // 一次開機只點一次
}

// 點火延遲當 0（Issue #56）：推力最晚要在 T+30 ms 那一拍出現。
// T+30 ms 出現 → T+49 確認、T+50 鬆（剛好在期限上）；T+31 ms 才出現 → T+51 過期限 → LATE_RELEASE、不鬆。
void testLateThrustStart() {
  {
    Rig r;
    reachIgnition(r);
    r.run(0.029);  // T+1 … T+29 ms 沒推力
    r.in.thrustOk = true;
    r.run(0.020);  // T+30 … T+49：T+49 確認
    CHECK(r.pad.state() == PadState::IGNITION);
    r.step();      // T+50 鬆
    CHECK(r.pad.state() == PadState::RELEASED);
    CHECK(r.out.clampRelease && !r.out.igniterOn);
  }
  {
    Rig r;
    reachIgnition(r);
    r.run(0.030);  // T+1 … T+30 ms 沒推力
    r.in.thrustOk = true;
    r.run(0.020);  // T+31 … T+50：T+50 確認，還沒鬆
    CHECK(r.pad.state() == PadState::IGNITION);
    r.step();      // T+51：過期限
    CHECK(r.pad.state() == PadState::HOLD_ABORT);
    CHECK(r.pad.lastReason() == PadReason::LATE_RELEASE);
    CHECK(!r.sawClampRelease && !r.out.igniterOn);
  }
}

// 任務時間 T 只有一條軸（Edward 2026-11-14）：點火前 SAFE／ARMED 停在 T−30，倒數 T−30 → T−0，
// T＝0＝點火信號發出那一拍，之後 T+；倒數中止回 SAFE，T 回到 −30。期限 T+0.05 用 T 判。
void testMissionTimeAxis() {
  auto near = [](double a, double b) { return std::fabs(a - b) < 1e-6; };
  Rig r;
  r.warmUp();
  CHECK(!r.pad.missionStarted());
  CHECK(near(r.pad.missionTime_s(), -30.0));  // SAFE：hold 在 T−30
  CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::ACCEPTED);
  r.run(5.0);
  CHECK(near(r.pad.missionTime_s(), -30.0));  // ARMED：同一條軸，時鐘還沒走
  CHECK(r.send(PadCmdOp::LAUNCH) == PadCmdResult::ACCEPTED);
  CHECK(near(r.pad.missionTime_s(), -30.0));
  r.run(10.0);
  CHECK(std::fabs(r.pad.missionTime_s() - (-20.0)) < 0.0015);  // T−20
  CHECK(r.send(PadCmdOp::DISARM) == PadCmdResult::ACCEPTED);  // 倒數中止
  CHECK(near(r.pad.missionTime_s(), -30.0));
  r.step();
  CHECK(near(r.pad.missionTime_s(), -30.0));
  // 重走一次到點火
  CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::ACCEPTED);
  CHECK(r.send(PadCmdOp::LAUNCH) == PadCmdResult::ACCEPTED);
  double tIgnite = -1.0;
  for (int i = 0; i < 31000 && tIgnite < 0.0; ++i) {
    r.step();
    if (r.out.igniterOn) tIgnite = r.t;
  }
  CHECK(tIgnite > 0.0);
  CHECK(r.pad.missionStarted());
  CHECK(near(r.pad.missionTime_s(), 0.0));  // 點火信號發出那一拍＝T0
  r.run(0.05);
  CHECK(std::fabs(r.pad.missionTime_s() - 0.05) < 1e-6);  // T+0.05
  CHECK(r.pad.state() == PadState::IGNITION);  // 期限那一拍還在等
  r.step();
  CHECK(r.pad.state() == PadState::HANG_FIRE);  // T+0.051：沒推力 → HANG_FIRE，沒人鬆架
  CHECK(!r.out.clampRelease && !r.out.igniterOn);
  r.run(1.0);
  CHECK(std::fabs(r.pad.missionTime_s() - 1.051) < 1e-6);  // 終態 T 繼續算
}

// 點火後地面斷線不中止（點了只能自己走完）。IGNITION 只有約 21 ms，所以把地面逾時調到 5 ms，
// 倒數期間每拍送心跳，T＝0 起停送。
void testGroundLossDuringIgnitionContinues() {
  Rig r;
  PadParams pp;
  pp.groundLinkTimeout_s = 0.005;
  CHECK(r.pad.configure(pp));
  r.groundAlive = false;  // 心跳改由這裡手動送
  r.warmUp();
  CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::ACCEPTED);
  CHECK(r.send(PadCmdOp::LAUNCH) == PadCmdResult::ACCEPTED);
  for (int i = 0; i < 31000 && !r.out.igniterOn; ++i) {
    r.send(PadCmdOp::HEARTBEAT);
    r.step();
  }
  CHECK(r.pad.state() == PadState::IGNITION);
  r.in.thrustOk = true;
  r.run(0.015);  // 地面已逾時 5 ms 以上
  CHECK(!(r.pad.interlocks() & IL_GROUND_LINK_OK));
  CHECK(r.pad.state() == PadState::IGNITION);
  r.run(0.006);  // T+0.021 鬆
  CHECK(r.pad.state() == PadState::RELEASED);
}

void testAbortDuringIgnitionHoldsClamp() {
  Rig r;
  reachIgnition(r);
  r.in.thrustOk = true;  // 推力剛起來，還沒滿確認時間（thrustConfirm_s＝0.02 s → 只走 10 拍）
  r.run(0.01);
  CHECK(r.send(PadCmdOp::ABORT) == PadCmdResult::ACCEPTED);
  CHECK(r.pad.state() == PadState::HOLD_ABORT);
  r.run(1.0);
  CHECK(!r.out.igniterOn && !r.out.clampRelease);
}

void testKeyPulledDuringIgnition() {
  Rig r;
  reachIgnition(r);
  r.in.keyOn = false;
  r.step();
  CHECK(r.pad.state() == PadState::HOLD_ABORT);
  CHECK(r.pad.lastReason() == PadReason::KEY_OFF);
  CHECK(!r.out.igniterOn && !r.out.clampRelease);
  CHECK(!r.everIgniterWithoutKey);
}

// 推力確認的精確時序（1 kHz，點火延遲當 0）：T+1 … T+20 ms 連 20 個樣本有推力 → T+20 ms 確認 →
// 再等 releaseMargin_s（1e-3 s＝一拍）→ T+21 ms 那一拍鬆夾持。
// 換幾個不同的開機時間（浮點時間值不同），每次都要剛好在同一拍，不能隨機多等一拍。
void testThrustConfirmExactTiming() {
  for (int offset = 0; offset < 10; ++offset) {
    Rig r;
    reachIgnition(r, offset * 0.007);
    r.in.thrustOk = true;
    for (int i = 1; i <= 20; ++i) {  // T+1 … T+20 ms：T+20 確認了但還不鬆
      r.step();
      CHECK(r.pad.state() == PadState::IGNITION);
      CHECK(!r.out.clampRelease && r.out.igniterOn);
    }
    r.step();  // T+21 ms
    CHECK(r.pad.state() == PadState::RELEASED);
    CHECK(r.out.clampRelease && !r.out.igniterOn);
    CHECK(std::fabs(r.pad.missionTime_s() - 0.021) < 1e-6);
  }
  // 排程抖動：實機 1 kHz 的拍子可能早到幾十 µs（例如 30 µs），第 20 個樣本仍要算數、鬆架那拍也不能多等。
  {
    Rig j;
    reachIgnition(j);
    j.in.thrustOk = true;
    for (int i = 0; i < 19; ++i) j.step(0.001);   // T+19 ms
    j.step(0.00097);                              // T+19.97 ms：第 20 個樣本，早到 30 µs → 確認
    CHECK(j.pad.state() == PadState::IGNITION && !j.out.clampRelease);
    j.step(0.00097);                              // 裕度 0.97 ms ≥ 1 ms − kTimeEps_s → 鬆
    CHECK(j.pad.state() == PadState::RELEASED);
  }
  // 雜訊：推力中斷一拍就從那拍重新計時（T+11 沒推力 → T+31 確認、T+32 鬆，仍在 T+50 期限內）
  Rig r;
  reachIgnition(r);
  r.in.thrustOk = true;
  r.run(0.010);  // T+1 … T+10
  r.in.thrustOk = false;
  r.step();      // T+11
  r.in.thrustOk = true;
  r.run(0.020);  // T+12 … T+31：T+31 確認
  CHECK(r.pad.state() == PadState::IGNITION);
  r.step();      // T+32
  CHECK(r.pad.state() == PadState::RELEASED);
}

// releaseMargin_s：鬆夾持剛好落在「確認＋裕度」那一拍；裕度 0 就是確認那拍鬆。
void testReleaseAtConfirmPlusMargin() {
  const struct {
    double margin;
    int releaseTick;  // T+幾 ms 鬆（T＝0 之後第幾拍）
  } cases[] = {{0.001, 21}, {0.005, 25}, {0.0, 20}};
  for (const auto& c : cases) {
    Rig r;
    PadParams pp;
    pp.releaseMargin_s = c.margin;
    CHECK(r.pad.configure(pp));
    reachIgnition(r);
    r.in.thrustOk = true;
    for (int i = 1; i < c.releaseTick; ++i) {
      r.step();
      CHECK(r.pad.state() == PadState::IGNITION && !r.out.clampRelease);
    }
    r.step();
    CHECK(r.pad.state() == PadState::RELEASED && r.out.clampRelease);
  }
}

// 等 releaseMargin_s 的這段時間推力消失 → HOLD_ABORT／THRUST_LOST、絕不鬆夾持。
void testThrustLostDuringMargin() {
  for (int lostAt = 21; lostAt <= 25; ++lostAt) {  // 裕度 5 ms：T+20 確認，T+21～25 任一拍掉（T+25 是鬆架那拍）
    Rig r;
    PadParams pp;
    pp.releaseMargin_s = 0.005;
    CHECK(r.pad.configure(pp));
    reachIgnition(r);
    r.in.thrustOk = true;
    for (int i = 1; i < lostAt; ++i) r.step();
    CHECK(r.pad.state() == PadState::IGNITION);
    r.in.thrustOk = false;
    r.step();
    CHECK(r.pad.state() == PadState::HOLD_ABORT);
    CHECK(r.pad.lastReason() == PadReason::THRUST_LOST);
    CHECK(!r.out.clampRelease && !r.out.igniterOn);
    r.in.thrustOk = true;
    r.run(0.5);
    CHECK(r.pad.state() == PadState::HOLD_ABORT && !r.sawClampRelease);
  }
  // 預設裕度一拍：剛好在鬆架那一拍（T+21 ms）推力消失 → 也不鬆
  Rig r;
  reachIgnition(r);
  r.in.thrustOk = true;
  for (int i = 1; i <= 20; ++i) r.step();
  r.in.thrustOk = false;
  r.step();
  CHECK(r.pad.state() == PadState::HOLD_ABORT);
  CHECK(r.pad.lastReason() == PadReason::THRUST_LOST);
  CHECK(!r.sawClampRelease);
}

// 鬆夾持期限（releaseDeadline_s＝0.05 s，從 T＝0 起算，Edward 2026-11-14）：
// 推力抖動讓確認＋裕度拖過 T+50 → 不鬆、繼續夾住（HOLD_ABORT／LATE_RELEASE）；在期限內 → 照常鬆。
void testLateReleaseHoldsClamp() {
  // 推力：T+1 … T+10 有、T+11 起斷 gap 拍、之後一直有。最後沒推力的是 T+(10+gap) →
  // T+(30+gap) 確認、T+(31+gap) 鬆。
  auto drive = [](Rig& r, int gap, int total) {
    for (int ms = 1; ms <= total; ++ms) {
      r.in.thrustOk = !(ms >= 11 && ms < 11 + gap);
      r.step();
    }
  };
  {
    // 斷 10 ms：T+41 鬆
    Rig r;
    reachIgnition(r);
    drive(r, 10, 41);
    CHECK(r.pad.state() == PadState::RELEASED);
    CHECK(r.out.clampRelease);
  }
  {
    // 斷 19 ms：T+50 鬆（剛好在期限上）
    Rig r;
    reachIgnition(r);
    drive(r, 19, 49);
    CHECK(r.pad.state() == PadState::IGNITION);
    drive(r, 0, 1);
    CHECK(r.pad.state() == PadState::RELEASED);
  }
  {
    // 斷 20 ms：T+50 確認 → T+51 該鬆時已過期限 → 不鬆
    Rig r;
    reachIgnition(r);
    drive(r, 20, 51);
    CHECK(r.pad.state() == PadState::HOLD_ABORT);
    CHECK(r.pad.lastReason() == PadReason::LATE_RELEASE);
    CHECK(!r.sawClampRelease);
  }
  {
    // 斷 21 ms：T+51 才湊滿 20 ms，但期限先判 → 不確認、不鬆
    Rig r;
    reachIgnition(r);
    drive(r, 21, 51);
    CHECK(r.pad.state() == PadState::HOLD_ABORT);
    CHECK(r.pad.lastReason() == PadReason::LATE_RELEASE);
    CHECK(!r.out.clampRelease && !r.out.igniterOn);
    r.in.thrustOk = true;
    r.run(1.0);  // 之後推力再穩也不鬆（終態）
    CHECK(r.pad.state() == PadState::HOLD_ABORT);
    CHECK(!r.sawClampRelease);
    r.run(0.1);  // 箭端看不到 THRUST_CONFIRMED／CLAMP_RELEASED
    CHECK(!(r.rocket.lastPadStatus().flags & (PTR_THRUST_CONFIRMED | PTR_CLAMP_RELEASED)));
  }
}

// 參數檢查：thrustConfirm_s＋releaseMargin_s＋clampActuatorLatency_s 超過 releaseDeadline_s（或 NaN／負值）
// → configure() 回 false、通知事件、ARM 以 BAD_PARAMS 拒絕；改回合理值就能 ARM。
void testBadParamsRefuseArm() {
  CHECK(PadControllerCore::paramsValid(PadParams{}));
  PadParams edge;
  edge.clampActuatorLatency_s = 0.029;  // 0.02＋0.001＋0.029＝0.05：剛好等於期限 → 可以
  CHECK(PadControllerCore::paramsValid(edge));
  PadParams bads[5];
  bads[0].clampActuatorLatency_s = 0.04;  // 0.061 > 0.05
  bads[1].releaseDeadline_s = 0.0;        // 期限比確認時間短
  bads[2].releaseMargin_s = -0.001;
  bads[3].thrustConfirm_s = std::numeric_limits<double>::quiet_NaN();
  bads[4].releaseMargin_s = 0.03;         // 0.02＋0.03＋0.02 > 0.05
  for (const PadParams& b : bads) {
    Rig r;
    CHECK(!r.pad.configure(b));
    CHECK(!r.pad.paramsOk());
    CHECK(r.ev.badParams == 1);
    r.warmUp();
    CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::REJECTED);
    CHECK(r.ev.lastCmdReason == PadReason::BAD_PARAMS);
    CHECK(r.pad.state() == PadState::SAFE);
    CHECK(r.pad.configure(PadParams{}));
    CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::ACCEPTED);
  }
  // ARMED 中被改成不合理 → 退回 SAFE／BAD_PARAMS
  Rig r;
  r.warmUp();
  CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::ACCEPTED);
  CHECK(!r.pad.configure(bads[0]));
  r.step();
  CHECK(r.pad.state() == PadState::SAFE);
  CHECK(r.pad.lastReason() == PadReason::BAD_PARAMS);
}

// 架傾角窗 5°±3°（Status #11）：2°～8° 含邊界才給 IL_TILT_OK、才能 ARM；太直、太斜、NaN 都紅。
// 傾角參數不合理（下限 > 上限、負值、NaN）→ paramsValid＝false、ARM 以 BAD_PARAMS 拒絕。
void testTiltWindow() {
  struct Case {
    double deg;
    bool green;
  } cases[] = {
      {0.0, false}, {1.9, false}, {2.0, true}, {5.0, true}, {5.2, true}, {8.0, true}, {8.1, false},
  };
  for (const Case& c : cases) {
    Rig r;
    r.in.tilt_rad = degToRad(c.deg);
    r.warmUp();
    CHECK(((r.pad.interlocks() & IL_TILT_OK) != 0) == c.green);
    if (c.green) {
      CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::ACCEPTED);
      CHECK(r.pad.state() == PadState::ARMED);
    } else {
      CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::REJECTED);
      CHECK(r.pad.state() == PadState::SAFE);
      CHECK(r.pad.lastReason() == PadReason::TILT);
    }
  }
  // 也照 F32 讀值（PadIoSample.tilt_rad 是 F32）檢查邊界
  {
    Rig r;
    r.in.tilt_rad = static_cast<double>(static_cast<float>(degToRad(2.0)));
    r.warmUp();
    CHECK((r.pad.interlocks() & IL_TILT_OK) != 0);
    r.in.tilt_rad = static_cast<double>(static_cast<float>(degToRad(8.0)));
    r.run(0.01);
    CHECK((r.pad.interlocks() & IL_TILT_OK) != 0);
  }
  // NaN → 紅
  {
    Rig r;
    r.in.tilt_rad = std::numeric_limits<double>::quiet_NaN();
    r.warmUp();
    CHECK((r.pad.interlocks() & IL_TILT_OK) == 0);
    CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::REJECTED);
    CHECK(r.pad.lastReason() == PadReason::TILT);
  }
  // 倒數中傾角跑出窗外（太直）→ 終止回 SAFE／TILT
  {
    Rig r;
    r.warmUp();
    CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::ACCEPTED);
    CHECK(r.send(PadCmdOp::LAUNCH) == PadCmdResult::ACCEPTED);
    CHECK(r.pad.state() == PadState::COUNTDOWN);
    r.in.tilt_rad = degToRad(1.0);
    r.run(0.01);
    CHECK(r.pad.state() == PadState::SAFE);
    CHECK(r.pad.lastReason() == PadReason::TILT);
  }
  // 預設值與參數檢查
  {
    const PadParams d;
    CHECK(std::fabs(d.minTilt_rad - degToRad(2.0)) < 1e-6);
    CHECK(std::fabs(d.maxTilt_rad - degToRad(8.0)) < 1e-6);
    PadParams bads[4];
    bads[0].minTilt_rad = 0.2;  // 下限 > 上限
    bads[1].minTilt_rad = -0.01;
    bads[2].maxTilt_rad = std::numeric_limits<double>::quiet_NaN();
    bads[3].minTilt_rad = std::numeric_limits<double>::infinity();
    for (const PadParams& b : bads) {
      CHECK(!PadControllerCore::paramsValid(b));
      Rig r;
      CHECK(!r.pad.configure(b));
      r.warmUp();
      CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::REJECTED);
      CHECK(r.ev.lastCmdReason == PadReason::BAD_PARAMS);
    }
    PadParams eq;  // 下限＝上限 合理
    eq.minTilt_rad = eq.maxTilt_rad;
    CHECK(PadControllerCore::paramsValid(eq));
  }
}

void releaseNow(Rig& r) {
  reachIgnition(r);
  r.in.thrustOk = true;
  r.run(0.022);
  CHECK(r.pad.state() == PadState::RELEASED);
}

// 離軌主判定：離軌開關單獨成立就算（夾持開到位沒讀到、荷重元還在、臍帶還在都一樣）。
void testOffRailAloneLiftsOff() {
  Rig r;
  r.autoClamp = false;
  releaseNow(r);
  r.run(0.005);
  r.in.offRail = true;
  r.step();
  CHECK(r.pad.state() == PadState::LIFTED_OFF);
  CHECK(r.pad.lastReason() == PadReason::NONE);
}

// 臍帶斷單獨不算離軌（可能只是被震斷）：荷重元還在 → 一直 RELEASED，到 liftoffTimeout_s → NO_LIFTOFF。
void testUmbilicalLossAloneNotLiftoff() {
  Rig r;
  releaseNow(r);
  r.uart.connected = false;
  r.run(0.8);  // 早已超過 umbilicalTimeout_s
  CHECK(!r.pad.rocketLinkOk());
  CHECK(r.pad.state() == PadState::RELEASED);
  r.run(0.25);  // 超過 liftoffTimeout_s
  CHECK(r.pad.state() == PadState::NO_LIFTOFF);
  CHECK(r.pad.lastReason() == PadReason::NO_LIFTOFF);
  CHECK(r.out.clampRelease && !r.out.igniterOn && !r.clampReleasedThenLocked);
}

// 荷重元備援：在空架帶內持續 liftoffLoadHold_s（0.05 s）→ LIFTED_OFF；
// 臍帶斷＋荷重元在空架帶內同時成立 → 不必等持續時間。
void testLoadCellLiftoff() {
  {
    Rig r;
    releaseNow(r);
    r.run(0.03);  // 夾持已開到位
    r.in.load_N = 0.1;
    for (int i = 0; i < 50; ++i) {  // 第 0…49 拍（49 ms）還不算
      r.step();
      CHECK(r.pad.state() == PadState::RELEASED);
    }
    r.step();  // 50 ms
    CHECK(r.pad.state() == PadState::LIFTED_OFF);
  }
  {
    Rig r;
    releaseNow(r);
    r.run(0.03);
    r.uart.connected = false;
    r.run(0.6);  // 臍帶逾時，但荷重元還在 → 不算
    CHECK(r.pad.state() == PadState::RELEASED);
    r.in.load_N = 0.0;
    r.step();
    CHECK(r.pad.state() == PadState::LIFTED_OFF);
  }
  {
    // 夾持沒讀到開到位時，荷重元掉下來不算（夾持卡住、箭在拉夾持）→ CLAMP_STUCK
    Rig r;
    r.autoClamp = false;
    releaseNow(r);
    r.in.load_N = 0.0;
    r.run(0.09);
    CHECK(r.pad.state() == PadState::RELEASED);
    r.run(0.02);
    CHECK(r.pad.state() == PadState::NO_LIFTOFF);
    CHECK(r.pad.lastReason() == PadReason::CLAMP_STUCK);
  }
}

// Issue #74：荷重元備援只在空架帶（預設 −0.5 N ＜ load_N ＜ +0.5 N）內成立。
// 推力大於重量時夾持在往下拉，荷重元是負的＝還抓著，不准啟動備援；
// 讀到夾持開到位前不累積計時；讀值離開空架帶就歸零重算。
void releaseNowManualClamp(Rig& r, double loadAtRelease_N) {
  r.autoClamp = false;  // 夾持開到位由測試自己控制
  reachIgnition(r);
  r.in.thrustOk = true;
  r.in.load_N = loadAtRelease_N;
  for (int i = 0; i < 100 && r.pad.state() == PadState::IGNITION; ++i) r.step();
  CHECK(r.pad.state() == PadState::RELEASED);
}

void testLoadCellBandIssue74() {
  {
    // 1a. 夾持還抓著、荷重元強烈為負（−30 N）：就算夾持開到位開關已經讀到（開關誤報）也不算離軌，
    //     一路到 liftoffTimeout_s → NO_LIFTOFF。
    Rig r;
    releaseNowManualClamp(r, -30.0);
    r.in.clampOpen = true;
    r.run(0.5);
    CHECK(r.pad.state() == PadState::RELEASED);
    r.run(0.6);
    CHECK(r.pad.state() == PadState::NO_LIFTOFF);
    CHECK(r.pad.lastReason() == PadReason::NO_LIFTOFF);
  }
  {
    // 1b. 沒裝開到位開關（clampOpenTimeout_s＝0，備援不必等開到位）：負荷重（還抓著）不能被當成離軌。
    //     修正前這裡 0.05 s 就會誤判 LIFTED_OFF。
    Rig r;
    PadParams pp;
    pp.clampOpenTimeout_s = 0.0;
    CHECK(r.pad.configure(pp));
    releaseNowManualClamp(r, -30.0);
    r.run(0.5);
    CHECK(r.pad.state() == PadState::RELEASED);
  }
  {
    // 1c. 輔助判定（臍帶逾時＋荷重元）也一樣：負荷重不算「沒東西」。
    Rig r;
    releaseNowManualClamp(r, 20.0);
    r.in.clampOpen = true;
    r.uart.connected = false;
    r.run(0.6);  // 臍帶逾時
    CHECK(!r.pad.rocketLinkOk());
    CHECK(r.pad.state() == PadState::RELEASED);
    r.in.load_N = -30.0;
    r.run(0.1);
    CHECK(r.pad.state() == PadState::RELEASED);
    r.in.load_N = 0.0;  // 回到空架帶 → 輔助判定成立
    r.step();
    CHECK(r.pad.state() == PadState::LIFTED_OFF);
  }
  {
    // 2a. 計時不預先累積（Issue #74 實測時序）：鬆夾持後夾持還沒開的 19 ms 荷重元為負，
    //     開到位那拍起讀值回到帶內 → 要從開到位那拍重新算滿 liftoffLoadHold_s（50 ms）。
    Rig r;
    releaseNowManualClamp(r, -30.0);
    r.run(0.019);
    CHECK(r.pad.state() == PadState::RELEASED);
    r.in.clampOpen = true;
    r.in.load_N = 0.1;
    for (int i = 0; i < 50; ++i) {  // 開到位那拍＋之後 49 拍（49 ms）還不算
      r.step();
      CHECK(r.pad.state() == PadState::RELEASED);
    }
    r.step();  // 開到位後 50 ms
    CHECK(r.pad.state() == PadState::LIFTED_OFF);
  }
  {
    // 2b. 夾持還沒開時讀值已在帶內（例如夾持動作中讀值剛好掉到 0 附近）也不累積：
    //     開到位前 40 ms 在帶內，開到位後仍要再滿 50 ms。修正前開到位後 10 ms 就會成立。
    Rig r;
    releaseNowManualClamp(r, 0.0);
    r.run(0.04);
    CHECK(r.pad.state() == PadState::RELEASED);
    r.in.clampOpen = true;
    for (int i = 0; i < 50; ++i) {
      r.step();
      CHECK(r.pad.state() == PadState::RELEASED);
    }
    r.step();
    CHECK(r.pad.state() == PadState::LIFTED_OFF);
  }
  {
    // 3. 開到位後在帶內（含帶內的負值 −0.3 N）持續 liftoffLoadHold_s → 備援成立。
    Rig r;
    releaseNowManualClamp(r, -30.0);
    r.run(0.02);
    r.in.clampOpen = true;
    r.in.load_N = -0.3;
    for (int i = 0; i < 50; ++i) {
      r.step();
      CHECK(r.pad.state() == PadState::RELEASED);
    }
    r.step();
    CHECK(r.pad.state() == PadState::LIFTED_OFF);
    CHECK(r.pad.lastReason() == PadReason::NONE);
  }
  {
    // 3b. 邊界不含：剛好 −0.5 N／+0.5 N 不算在帶內。
    Rig r;
    releaseNowManualClamp(r, 20.0);
    r.in.clampOpen = true;
    r.in.load_N = -0.5;
    r.run(0.2);
    CHECK(r.pad.state() == PadState::RELEASED);
    r.in.load_N = 0.5;
    r.run(0.2);
    CHECK(r.pad.state() == PadState::RELEASED);
  }
  {
    // 4. 離開空架帶的單拍突波會把計時歸零（負向、正向各一次）。
    Rig r;
    releaseNowManualClamp(r, -30.0);
    r.run(0.02);
    r.in.clampOpen = true;
    r.in.load_N = 0.1;
    r.run(0.04);  // 帶內 40 ms
    r.in.load_N = -5.0;  // 負向突波（夾持／導軌又拉了一下）
    r.step();
    r.in.load_N = 0.1;
    r.run(0.04);  // 重新算的 40 ms：還不夠
    CHECK(r.pad.state() == PadState::RELEASED);
    r.in.load_N = 5.0;  // 正向突波
    r.step();
    r.in.load_N = 0.1;
    for (int i = 0; i < 50; ++i) {
      r.step();
      CHECK(r.pad.state() == PadState::RELEASED);
    }
    r.step();
    CHECK(r.pad.state() == PadState::LIFTED_OFF);
  }
  {
    // 5. 參數檢查：空架帶要包住 0、要有限。
    PadParams d;
    CHECK(PadControllerCore::paramsValid(d));
    CHECK(d.liftoffLoadFloor_N == -0.5 && d.liftoffLoadMin_N == 0.5);
    PadParams b = d;
    b.liftoffLoadFloor_N = 0.0;
    CHECK(!PadControllerCore::paramsValid(b));
    b = d;
    b.liftoffLoadFloor_N = std::numeric_limits<double>::quiet_NaN();
    CHECK(!PadControllerCore::paramsValid(b));
    b = d;
    b.liftoffLoadMin_N = 0.0;
    CHECK(!PadControllerCore::paramsValid(b));
    b = d;
    b.liftoffLoadFloor_N = -std::numeric_limits<double>::infinity();
    CHECK(!PadControllerCore::paramsValid(b));
    // NaN 讀值不在帶內、不算離軌
    Rig r;
    releaseNowManualClamp(r, 20.0);
    r.in.clampOpen = true;
    r.in.load_N = std::numeric_limits<double>::quiet_NaN();
    r.run(0.2);
    CHECK(r.pad.state() == PadState::RELEASED);
  }
}

// 荷重元短暫掉下來（< liftoffLoadHold_s）不算離軌，之後恢復 → 照常走到 NO_LIFTOFF。
void testShortLoadDropNotLiftoff() {
  Rig r;
  releaseNow(r);
  r.run(0.03);
  r.in.load_N = 0.0;
  r.run(0.03);
  r.in.load_N = 20.0;
  r.step();
  r.in.load_N = 0.0;
  r.run(0.04);
  r.in.load_N = 20.0;
  r.run(0.1);
  CHECK(r.pad.state() == PadState::RELEASED);
  r.run(1.0);
  CHECK(r.pad.state() == PadState::NO_LIFTOFF);
  CHECK(r.pad.lastReason() == PadReason::NO_LIFTOFF);
}

// 夾持開到位回饋：鬆夾持命令後 clampOpenTimeout_s（0.1 s）內沒讀到 → NO_LIFTOFF／CLAMP_STUCK；
// 點火關、鬆夾持輸出維持 true（不會再夾回）。clampOpenTimeout_s ≤ 0＝不檢查。
void testClampStuck() {
  {
    Rig r;
    r.autoClamp = false;
    releaseNow(r);
    r.run(0.098);
    CHECK(r.pad.state() == PadState::RELEASED);
    r.run(0.002);
    CHECK(r.pad.state() == PadState::NO_LIFTOFF);
    CHECK(r.pad.lastReason() == PadReason::CLAMP_STUCK);
    CHECK(r.out.clampRelease && !r.out.igniterOn);
    r.run(1.0);
    CHECK(r.pad.state() == PadState::NO_LIFTOFF && !r.clampReleasedThenLocked);
    r.run(0.1);
    CHECK(r.rocket.lastPadStatus().lastReason == static_cast<std::uint8_t>(PadReason::CLAMP_STUCK));
  }
  {
    // 開到位在期限前讀到 → 不報卡住
    Rig r;
    r.clampLatencyTicks = 80;
    releaseNow(r);
    r.run(0.5);
    CHECK(r.pad.state() == PadState::RELEASED);
  }
  {
    // 沒裝開到位開關（clampOpenTimeout_s＝0）→ 不檢查，荷重元備援也不必等開到位
    Rig r;
    PadParams pp;
    pp.clampOpenTimeout_s = 0.0;
    CHECK(r.pad.configure(pp));
    r.autoClamp = false;
    releaseNow(r);
    r.run(0.5);
    CHECK(r.pad.state() == PadState::RELEASED);
    r.in.load_N = 0.0;
    r.run(0.06);
    CHECK(r.pad.state() == PadState::LIFTED_OFF);
  }
}

void testNoLiftoffAfterRelease() {
  Rig r;
  reachIgnition(r);
  r.in.thrustOk = true;
  r.run(0.2);
  CHECK(r.pad.state() == PadState::RELEASED);
  r.in.thrustOk = false;
  r.run(0.7);  // 鬆夾持後還不到 liftoffTimeout_s（1.0 s）
  CHECK(r.pad.state() == PadState::RELEASED);
  r.run(0.2);  // 超過 1.0 s，鬆了但沒離軌、臍帶也還在
  CHECK(r.pad.state() == PadState::NO_LIFTOFF);
  CHECK(r.out.clampRelease);  // 鬆了就不能再夾回
  CHECK(!r.clampReleasedThenLocked);
  CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::REJECTED);
  // ABORT 在 RELEASED 時拒絕（不能夾回）已在 handleCommand 註明；終態下 ABORT 視為已安全
  CHECK(r.send(PadCmdOp::ABORT) == PadCmdResult::ACCEPTED);
}

void testUmbilicalLinkReadyRules() {
  struct NullUart : IUmbilicalUart {
    bool ok = true;
    int write(const std::uint8_t*, std::size_t n) override { return ok ? static_cast<int>(n) : -1; }
  } u;
  UmbilicalLinkCore tx(u);
  CHECK(!tx.computeReady(0.0));  // 還沒有 BIT
  tx.setBit(kRocketBitHardMask, 0.0);
  CHECK(tx.computeReady(0.1));
  CHECK(!tx.computeReady(1.0));  // BIT 太舊
  tx.setBit(kRocketBitHardMask & static_cast<std::uint16_t>(~BIT_SERVO_NEUTRAL_OK), 1.0);
  CHECK(!tx.computeReady(1.0));  // 硬擋沒過
  tx.setBit(kRocketBitHardMask, 1.0);  // SD／遙測警告不擋
  CHECK(tx.computeReady(1.0));
  tx.setMode(2);  // LIFTOFF：已經不在架上
  CHECK(!tx.computeReady(1.0));
  // 起飛後臍帶斷：寫入失敗只計數
  u.ok = false;
  CHECK(tx.tick(2.0));
  CHECK(!tx.tick(2.05));  // 10 Hz 節流
  CHECK(tx.tick(2.1));
  CHECK(tx.writeFailures() == 2u);
}

// 方案 A：箭用 READY 否決 → 架退回 SAFE，箭從臍帶看得到退回原因
void testRocketVetoSeenByRocket() {
  Rig r;
  r.warmUp();
  CHECK(r.send(PadCmdOp::ARM) == PadCmdResult::ACCEPTED);
  CHECK(r.send(PadCmdOp::LAUNCH) == PadCmdResult::ACCEPTED);
  r.run(5.0);
  CHECK(r.pad.state() == PadState::COUNTDOWN);
  r.bit = static_cast<std::uint16_t>(kBitAllOk & ~BIT_IMU_OK);  // 箭上 IMU 硬擋失敗
  r.run(0.5);
  CHECK(r.pad.state() == PadState::SAFE);
  CHECK(r.pad.lastReason() == PadReason::ROCKET_NOT_READY);
  CHECK(!r.out.igniterOn && !r.out.clampRelease);
  CHECK(r.rocket.lastPadStatus().padState == static_cast<std::uint8_t>(PadState::SAFE));
  CHECK(r.rocket.lastPadStatus().lastReason ==
        static_cast<std::uint8_t>(PadReason::ROCKET_NOT_READY));
  // 箭修好也不會自己恢復倒數，要地面重走 ARM → LAUNCH
  r.bit = kBitAllOk;
  r.run(1.0);
  CHECK(r.pad.state() == PadState::SAFE);
}

// 上級斷線互鎖門檻：requireUsInterlock 與 setUsInterlockGo 的組合
void testUsInterlockRequireFlag() {
  struct NullUart : IUmbilicalUart {
    int write(const std::uint8_t*, std::size_t n) override { return static_cast<int>(n); }
  } u;

  // require=false（預設）、從未呼叫 setUsInterlockGo → 原本的 ready 判斷
  {
    UmbilicalLinkCore tx(u);
    UmbilicalLinkParams p;
    CHECK(!p.requireUsInterlock);
    tx.configure(p);
    tx.setBit(kRocketBitHardMask, 0.0);
    CHECK(tx.computeReady(0.1));
  }
  // require=false、呼叫過 GO → ready 不受影響
  {
    UmbilicalLinkCore tx(u);
    tx.setBit(kRocketBitHardMask, 0.0);
    tx.setUsInterlockGo(true, 0.0);
    CHECK(tx.computeReady(0.1));
    // 呼叫過 NO-GO → ready 撤掉
    tx.setUsInterlockGo(false, 0.1);
    CHECK(!tx.computeReady(0.2));
    // 再收到 GO → 恢復
    tx.setUsInterlockGo(true, 0.2);
    CHECK(tx.computeReady(0.3));
    // GO 結論過期（> usGoMaxAge_s）→ ready 撤掉
    tx.setBit(kRocketBitHardMask, 1.0);
    CHECK(!tx.computeReady(1.0));
  }
  // require=true、從未呼叫 → NO-GO（fail-safe）
  {
    UmbilicalLinkCore tx(u);
    UmbilicalLinkParams p;
    p.requireUsInterlock = true;
    tx.configure(p);
    tx.setBit(kRocketBitHardMask, 0.0);
    CHECK(!tx.computeReady(0.1));
    // 收到 GO → ready
    tx.setUsInterlockGo(true, 0.1);
    CHECK(tx.computeReady(0.2));
    // NO-GO → 撤掉
    tx.setUsInterlockGo(false, 0.2);
    CHECK(!tx.computeReady(0.3));
    // GO 但過期 → 撤掉
    tx.setUsInterlockGo(true, 0.3);
    tx.setBit(kRocketBitHardMask, 1.0);
    CHECK(!tx.computeReady(1.0));
  }
}

// 箭這端收：只收 PadToRocket、雜訊後重新同步、逾時標 padLinkOk=false
void testUmbilicalLinkRxRules() {
  struct NullUart : IUmbilicalUart {
    int write(const std::uint8_t*, std::size_t n) override { return static_cast<int>(n); }
  } u;
  UmbilicalLinkCore rx(u);
  CHECK(!rx.padLinkOk(0.0));
  // 自己的 RocketStatus 回音不能被當成架狀態
  RocketStatusMsg rs;
  std::uint8_t p[kRocketStatusBytes];
  packRocketStatus(rs, p, sizeof(p));
  std::uint8_t f[kMaxFrameBytes];
  std::size_t n = encodeFrame(PadMsgType::ROCKET_STATUS, 0, p, sizeof(p), f, sizeof(f));
  rx.onUmbilicalBytes(f, n, 0.0);
  CHECK(!rx.padLinkOk(0.0) && rx.rxFrames() == 0u);
  // 前面塞垃圾、分兩段餵
  PadControllerCore pad(nullptr, 5);
  n = pad.buildUmbilicalFrame(f, sizeof(f));
  const std::uint8_t junk[] = {0x00, 0xA5, 0x13, 0xFF};
  rx.onUmbilicalBytes(junk, sizeof(junk), 1.0);
  rx.onUmbilicalBytes(f, 3, 1.0);
  rx.onUmbilicalBytes(f + 3, n - 3, 1.0);
  CHECK(rx.padLinkOk(1.0) && rx.rxFrames() == 1u);
  CHECK(rx.lastPadStatus().padBootId == 5);
  // 壞 CRC 不更新
  f[n - 1] ^= 0x01u;
  rx.onUmbilicalBytes(f, n, 1.2);
  CHECK(rx.rxFrames() == 1u);
  // 逾時（padLinkTimeout_s＝1.0 s，#42 C3）
  CHECK(rx.padLinkOk(1.9));
  CHECK(!rx.padLinkOk(2.1));
}

}  // namespace

static int PadLinkLegacyMain() {
  testCodecRoundTripAndCrc();
  testEveryMessageFitsNrf24();
  testStreamDeframerResync();
  testCmdGate();
  testNominalLaunch();
  testArmRejectedWhenAnyRed();
  testNoGroundLinkNoArm();
  testLaunchNeedsArmFirst();
  testRedDuringCountdownNeedsFullRearm();
  testForgedDisarmDuringCountdownIgnored();
  testGroundLossDuringCountdownAborts();
  testHangFire();
  testLateThrustStart();
  testMissionTimeAxis();
  testGroundLossDuringIgnitionContinues();
  testAbortDuringIgnitionHoldsClamp();
  testKeyPulledDuringIgnition();
  testThrustConfirmExactTiming();
  testLateReleaseHoldsClamp();
  testReleaseAtConfirmPlusMargin();
  testThrustLostDuringMargin();
  testBadParamsRefuseArm();
  testTiltWindow();
  testOffRailAloneLiftsOff();
  testUmbilicalLossAloneNotLiftoff();
  testLoadCellLiftoff();
  testLoadCellBandIssue74();
  testShortLoadDropNotLiftoff();
  testClampStuck();
  testNoLiftoffAfterRelease();
  testUmbilicalLinkReadyRules();
  testRocketVetoSeenByRocket();
  testUsInterlockRequireFlag();
  testUmbilicalLinkRxRules();
  if (g_fail == 0) {
    std::printf("PadLinkHostTest: all 34 test groups passed\n");
    return 0;
  }
  std::printf("PadLinkHostTest: %d CHECK(s) FAILED\n", g_fail);
  return 1;
}

// 真 F´ UT（gtest，ctest 會跑）；-DHOST_TEST_MAIN 時仍可用舊的 run_host_tests.sh 快速自測
#ifdef HOST_TEST_MAIN
int main() { return PadLinkLegacyMain(); }
#else
#include <gtest/gtest.h>
TEST(Wireless, PadLinkHostSuite) { ASSERT_EQ(0, PadLinkLegacyMain()); }
#endif
