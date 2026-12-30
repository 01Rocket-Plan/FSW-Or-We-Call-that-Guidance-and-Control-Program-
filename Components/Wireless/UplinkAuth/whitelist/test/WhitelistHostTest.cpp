// Host tests for WhitelistGate (fake table only; no F´ / no keys).
#include "Components/Wireless/UplinkAuth/whitelist/WhitelistGate.hpp"
#include "Components/Wireless/UplinkAuth/whitelist/WhitelistSimTable.hpp"
#include "Components/Wireless/Framer/FramerCore.hpp"
#include "Components/Wireless/UplinkAuth/HmacSha256.hpp"
#include "Components/Wireless/UplinkAuth/RamAuthNvStore.hpp"
#include "Components/Wireless/UplinkAuth/UplinkAuthCore.hpp"
#include "Components/Wireless/UplinkAuth/UplinkPacketCodec.hpp"
#include "Components/Wireless/UplinkAuth/UplinkPipelineCore.hpp"

#include <cstdint>
#include <cstdio>
#include <cstdlib>

using namespace UplinkAuth::Whitelist;

namespace {

#define CHECK(cond)                                                                         \
  do {                                                                                      \
    if (!(cond)) {                                                                          \
      std::fprintf(stderr, "CHECK failed: %s (%s:%d)\n", #cond, __FILE__, __LINE__);        \
      std::abort();                                                                         \
    }                                                                                       \
  } while (0)

struct CmdRecorder : public ICmdSink {
  uint32_t n = 0;
  CmdView last{};
  void onCommand(const CmdView& cmd) override {
    n++;
    last = cmd;
  }
};

struct RejectRecorder : public IGateEventSink {
  uint32_t n = 0;
  DenyReason lastReason = DenyReason::None;
  uint16_t lastOpcode = 0;
  void onCmdRejected(const CmdView& cmd, DenyReason reason) override {
    n++;
    lastReason = reason;
    lastOpcode = cmd.opcode;
  }
};

struct SimFlightState {
  int modeVar = 7;
  int armVar = 0;
  uint32_t seq = 0;
};

void beInt16(int16_t v, uint8_t out[2]) {
  out[0] = static_cast<uint8_t>((static_cast<uint16_t>(v) >> 8) & 0xFF);
  out[1] = static_cast<uint8_t>(static_cast<uint16_t>(v) & 0xFF);
}

CmdView makeCmd(uint16_t opcode, FlightModeId mode, VehicleRole vehicle, bool auth,
                const uint8_t* args = nullptr, uint16_t argLen = 0) {
  CmdView c;
  c.opcode = opcode;
  c.mode = mode;
  c.vehicle = vehicle;
  c.args = args;
  c.argLen = argLen;
  c.authVerified = auth;
  return c;
}

void testUnknownOpcodeDenied(WhitelistGate& g, CmdRecorder& cmd, RejectRecorder& rej) {
  const uint32_t c0 = cmd.n;
  const uint32_t r0 = rej.n;
  const GateDecision d = g.handle(makeCmd(0xDEAD, FlightModeId::PAD_IDLE, VehicleRole::US, true));
  CHECK(d == GateDecision::DENY);
  CHECK(cmd.n == c0);
  CHECK(rej.n == r0 + 1);
  CHECK(rej.lastReason == DenyReason::UnknownOpcode);
  CHECK(rej.lastOpcode == 0xDEAD);
}

void testBoostParamDenied(WhitelistGate& g, CmdRecorder& cmd, RejectRecorder& rej,
                          SimFlightState& sim) {
  const SimFlightState snap = sim;
  uint8_t args[2];
  beInt16(0, args);
  const uint32_t c0 = cmd.n;
  const GateDecision d = g.handle(
      makeCmd(WhitelistSimTable::kOpcodeParam, FlightModeId::COAST, VehicleRole::DS,
              true, args, 2));
  CHECK(d == GateDecision::DENY);
  CHECK(cmd.n == c0);
  CHECK(rej.lastReason == DenyReason::ModeDenied);
  CHECK(sim.modeVar == snap.modeVar);
  CHECK(sim.armVar == snap.armVar);
  CHECK(sim.seq == snap.seq);
}

void testPadTestNeedsAuthThenAllow(WhitelistGate& g, CmdRecorder& cmd) {
  const uint32_t c0 = cmd.n;
  GateDecision d =
      g.handle(makeCmd(WhitelistSimTable::kOpcodeTest, FlightModeId::PAD_IDLE, VehicleRole::DS,
                       false));
  CHECK(d == GateDecision::AUTH_REQUIRED);
  CHECK(cmd.n == c0);

  d = g.handle(makeCmd(WhitelistSimTable::kOpcodeTest, FlightModeId::PAD_IDLE, VehicleRole::DS,
                       true));
  CHECK(d == GateDecision::ALLOW);
  CHECK(cmd.n == c0 + 1);
  CHECK(cmd.last.opcode == WhitelistSimTable::kOpcodeTest);
}

void testAuthDemoNotDirectlyForwarded(WhitelistGate& g, CmdRecorder& cmd) {
  const uint32_t c0 = cmd.n;
  const GateDecision d = g.handle(
      makeCmd(WhitelistSimTable::kOpcodeAuthDemo, FlightModeId::PAD_IDLE, VehicleRole::US, false));
  CHECK(d == GateDecision::AUTH_REQUIRED);
  CHECK(cmd.n == c0);
}

void testMalformedLength(WhitelistGate& g, CmdRecorder& cmd, RejectRecorder& rej) {
  const uint32_t c0 = cmd.n;
  uint8_t one = 0x00;
  GateDecision d = g.handle(
      makeCmd(WhitelistSimTable::kOpcodeParam, FlightModeId::PAD_IDLE, VehicleRole::DS, true, &one,
              1));
  CHECK(d == GateDecision::DENY);
  CHECK(cmd.n == c0);
  CHECK(rej.lastReason == DenyReason::MalformedLength);

  d = g.handle(
      makeCmd(WhitelistSimTable::kOpcodeParam, FlightModeId::PAD_IDLE, VehicleRole::DS, true,
              nullptr, 2));
  CHECK(d == GateDecision::DENY);
  CHECK(rej.lastReason == DenyReason::MalformedLength);
}

void testParamOutOfRange(WhitelistGate& g, CmdRecorder& cmd, RejectRecorder& rej) {
  uint8_t args[2];
  beInt16(101, args);
  const uint32_t c0 = cmd.n;
  const GateDecision d = g.handle(
      makeCmd(WhitelistSimTable::kOpcodeParam, FlightModeId::PAD_IDLE, VehicleRole::DS, true, args,
              2));
  CHECK(d == GateDecision::DENY);
  CHECK(cmd.n == c0);
  CHECK(rej.lastReason == DenyReason::ParamOutOfRange);
}

void testRemovedGimbalDeniedByWhitelist(WhitelistGate& g, CmdRecorder& cmd, RejectRecorder& rej) {
  WhitelistSimTable table;
  CHECK(table.find(0x0200) == nullptr);
  const int values[] = {-91, -90, 0, 45, 90, 91};
  for (const int value : values) {
    uint8_t args[2];
    beInt16(static_cast<int16_t>(value), args);
    for (const VehicleRole vehicle : {VehicleRole::DS, VehicleRole::US}) {
      for (const FlightModeId::T mode : {FlightModeId::PAD_IDLE, FlightModeId::COAST}) {
        for (const bool auth : {false, true}) {
          const uint32_t c0 = cmd.n;
          const uint32_t r0 = rej.n;
          const GateDecision d =
              g.handle(makeCmd(0x0200, FlightModeId(mode), vehicle, auth, args, 2));
          CHECK(d == GateDecision::DENY);
          CHECK(cmd.n == c0);
          CHECK(rej.n == r0 + 1);
          CHECK(rej.lastReason == DenyReason::UnknownOpcode);
          CHECK(rej.lastOpcode == 0x0200);
        }
      }
    }
  }
}

void testDefaultWhitelistHasNoHmacExemptions() {
  WhitelistSimTable table;
  uint32_t entries = 0;
  for (uint32_t opcode = 0; opcode <= 0xFFFFu; ++opcode) {
    const WhitelistEntry* e = table.find(static_cast<uint16_t>(opcode));
    if (e != nullptr) {
      ++entries;
      CHECK(!e->hmacExempt);
    }
  }
  CHECK(entries == 4u);
  CHECK(table.find(WhitelistSimTable::kOpcodeAbort) != nullptr);
  CHECK(table.find(WhitelistSimTable::kOpcodeParam) != nullptr);
  CHECK(table.find(WhitelistSimTable::kOpcodeTest) != nullptr);
  CHECK(table.find(WhitelistSimTable::kOpcodeAuthDemo) != nullptr);
}

}  // namespace

static void testModeClassMapping() {
  // 18 個 RocketTypes.FlightModeId → 粗分類（#37-2），逐一列出，新增值時這裡會提醒要歸類。
  struct Row {
    FlightModeId::T mode;
    ModeClass cls;
  };
  const Row rows[] = {
      {FlightModeId::PAD_IDLE, ModeClass::PAD},
      {FlightModeId::ARMED, ModeClass::PAD},
      {FlightModeId::LIFTOFF, ModeClass::AFTER_LIFTOFF},
      {FlightModeId::BOOST_PASSIVE, ModeClass::AFTER_LIFTOFF},
      {FlightModeId::BOOST_ACTIVE, ModeClass::AFTER_LIFTOFF},
      {FlightModeId::COAST, ModeClass::AFTER_LIFTOFF},
      {FlightModeId::SEPARATED, ModeClass::AFTER_LIFTOFF},
      {FlightModeId::LS_DESCENT, ModeClass::AFTER_LIFTOFF},
      {FlightModeId::LS_CHUTE, ModeClass::AFTER_LIFTOFF},
      {FlightModeId::LS_LANDED, ModeClass::AFTER_LIFTOFF},
      {FlightModeId::HANGFIRE, ModeClass::PAD},
      {FlightModeId::SEP_FAIL, ModeClass::AFTER_LIFTOFF},
      {FlightModeId::ABORT, ModeClass::AFTER_LIFTOFF},
      // US_WAIT＝上級分離前等待（墊上＋DS 推進／滑翔都在這個模式）→ fail-safe 當 AFTER_LIFTOFF
      {FlightModeId::US_WAIT, ModeClass::AFTER_LIFTOFF},
      {FlightModeId::US_COAST, ModeClass::AFTER_LIFTOFF},
      {FlightModeId::US_CHUTE, ModeClass::AFTER_LIFTOFF},
      {FlightModeId::US_LANDED, ModeClass::AFTER_LIFTOFF},
      {FlightModeId::US_CHUTE_INHIBIT, ModeClass::AFTER_LIFTOFF},
  };
  CHECK(sizeof(rows) / sizeof(rows[0]) == FlightModeId::NUM_CONSTANTS);
  for (const Row& r : rows) {
    CHECK(modeClassOf(FlightModeId(r.mode)) == r.cls);
  }
}

// US_WAIT 時（上級可能已在空中）墊上專用指令必須被擋。
static void testUsWaitBlocksPadOnlyCommands() {
  WhitelistSimTable table;
  CmdRecorder cmd;
  RejectRecorder rej;
  WhitelistGate g(table, cmd, rej);
  uint8_t args[2];
  beInt16(0, args);
  const GateDecision d = g.handle(makeCmd(WhitelistSimTable::kOpcodeParam, FlightModeId::US_WAIT,
                                          VehicleRole::US, true, args, 2));
  CHECK(d == GateDecision::DENY);
  CHECK(cmd.n == 0u);
}

namespace {

// End-to-end: pipeline + the same default tables used by the UplinkAuth component.
struct DefaultPipelineFixture final : public UplinkAuth::IUplinkPolicy,
                                      public UplinkAuth::IUplinkSink,
                                      public ICmdSink,
                                      public IGateEventSink {
  WhitelistSimTable table;
  WhitelistGate gate;
  UplinkAuth::RamAuthNvStore store;
  UplinkAuth::UplinkAuthCore auth;
  UplinkAuth::UplinkPipelineCore pipe;
  uint32_t executions = 0;
  uint32_t acks = 0;

  DefaultPipelineFixture() : gate(table, *this, *this), auth(store), pipe(auth, *this, *this) {}

  bool allowCommand(uint16_t opcode, uint8_t vehicleId, const uint8_t* args, uint16_t argLen,
                    bool authVerified) override {
    CmdView v{};
    v.opcode = opcode;
    v.mode = FlightModeId::PAD_IDLE;
    v.vehicle = vehicleId == 0x02 ? VehicleRole::US : VehicleRole::DS;
    v.args = args;
    v.argLen = argLen;
    v.authVerified = authVerified;
    return gate.handle(v) == GateDecision::ALLOW;
  }
  void onCommand(const UplinkAuth::Whitelist::CmdView&) override {}
  void onCmdRejected(const UplinkAuth::Whitelist::CmdView&, DenyReason) override {}
  void onAbort(uint32_t, bool) override { ++executions; }
  void onCommand(const UplinkAuth::Codec::DecodedCmd&) override { ++executions; }
  void onEmitAck(const uint8_t*, size_t) override { ++acks; }

  // signing: 0 = no HMAC, 1 = valid HMAC, 2 = wrong HMAC
  UplinkAuth::PipelineStatus send(uint32_t counter, uint16_t opcode, uint8_t vehicle,
                                  const uint8_t* args, uint16_t argLen, int signing) {
    // Obviously fake, test-only value.
    static const uint8_t fake[] = "FAKE_TEST_PSK_DO_NOT_USE_IN_FLIGHT!!";
    uint8_t msg[UplinkAuth::UplinkAuthCore::kMacHeaderBytes +
                UplinkAuth::UplinkAuthCore::kMaxArgsBytes];
    const size_t n = UplinkAuth::UplinkAuthCore::buildMacMessage(
        UplinkAuth::UplinkAuthCore::kDomainTag, UplinkAuth::UplinkAuthCore::kDomainTagLen,
        vehicle, counter, opcode, args, argLen, msg, sizeof(msg));
    CHECK(n != 0u);
    uint8_t tag[UplinkAuth::UplinkAuthCore::kTagBytes];
    UplinkAuth::hmacSha256(fake, sizeof(fake) - 1, msg, n, tag);
    if (signing == 2) {
      tag[0] ^= 0xFFu;
    }
    uint8_t payload[256];
    const size_t payloadLen = UplinkAuth::Codec::encodeCmd(
        counter, opcode, vehicle, args, argLen, signing == 0 ? nullptr : tag,
        signing == 0 ? 0 : static_cast<uint8_t>(sizeof(tag)), payload, sizeof(payload));
    CHECK(payloadLen != 0u);
    Components::FrameRequest req{};
    req.type = Components::FrameType::CMD;
    req.source = Components::FrameSource::GROUND;
    req.apid = UplinkAuth::Codec::kApidUplinkCmd;
    req.seq = counter;
    req.bootCount = 0;
    req.t_s = 1.0;
    req.valid = true;
    req.payload = payload;
    req.payloadLen = static_cast<uint16_t>(payloadLen);
    uint8_t frame[256];
    Components::FramerCore framer;
    const Components::FrameResult fr = framer.build(req, frame, sizeof(frame));
    CHECK(fr.ok);
    pipe.setVehicleId(vehicle);
    return pipe.processFrame(frame, fr.len, 1.0, 0);
  }
};

}  // namespace

static void testRemovedGimbalWithDefaultWhitelist() {
  const uint8_t fake[] = "FAKE_TEST_PSK_DO_NOT_USE_IN_FLIGHT!!";
  uint8_t angle[2];
  beInt16(45, angle);
  for (const uint8_t vehicle : {uint8_t{0x01}, uint8_t{0x02}}) {
    DefaultPipelineFixture f;
    f.store.setPsk(fake, sizeof(fake) - 1);
    CHECK(f.auth.init() == UplinkAuth::AuthStatus::Ok);

    CHECK(f.send(1, 0x0200, vehicle, angle, 2, 0) == UplinkAuth::PipelineStatus::MALFORMED_CMD);
    CHECK(f.send(1, 0x0200, vehicle, angle, 2, 2) == UplinkAuth::PipelineStatus::AUTH_FAIL);
    CHECK(f.auth.lastCmdCounter() == 0u);
    CHECK(f.executions == 0u && f.acks == 0u);

    // Even a correctly signed 0x0200 is denied because it is no longer whitelisted.
    CHECK(f.send(1, 0x0200, vehicle, angle, 2, 1) ==
          UplinkAuth::PipelineStatus::WHITELIST_DENIED);
    CHECK(f.executions == 0u && f.acks == 0u);

    // Control: a remaining whitelisted command still works when correctly signed.
    CHECK(f.send(2, WhitelistSimTable::kOpcodeTest, vehicle, nullptr, 0, 0) ==
          UplinkAuth::PipelineStatus::MALFORMED_CMD);
    CHECK(f.executions == 0u && f.acks == 0u);
    CHECK(f.send(2, WhitelistSimTable::kOpcodeTest, vehicle, nullptr, 0, 1) ==
          UplinkAuth::PipelineStatus::OK);
    CHECK(f.executions == 1u && f.acks == 1u);
  }
}


static int WhitelistLegacyMain() {
  testModeClassMapping();
  testRemovedGimbalWithDefaultWhitelist();
  testUsWaitBlocksPadOnlyCommands();
  WhitelistSimTable table;
  CmdRecorder cmd;
  RejectRecorder rej;
  SimFlightState sim;
  WhitelistGate gate(table, cmd, rej);

  testUnknownOpcodeDenied(gate, cmd, rej);
  testBoostParamDenied(gate, cmd, rej, sim);
  testPadTestNeedsAuthThenAllow(gate, cmd);
  testAuthDemoNotDirectlyForwarded(gate, cmd);
  testMalformedLength(gate, cmd, rej);
  testParamOutOfRange(gate, cmd, rej);
  testRemovedGimbalDeniedByWhitelist(gate, cmd, rej);
  testDefaultWhitelistHasNoHmacExemptions();

  CHECK(gate.allowedCount() == 1);
  CHECK(gate.deniedCount() >= 5);
  CHECK(gate.authRequiredCount() == 2);

  std::printf("WhitelistGate host tests: PASS\n");
  return 0;
}

// 真 F´ UT（gtest，ctest 會跑）；-DHOST_TEST_MAIN 時仍可用舊的 run_host_tests.sh 快速自測
#ifdef HOST_TEST_MAIN
int main() { return WhitelistLegacyMain(); }
#else
#include <gtest/gtest.h>
TEST(Wireless, WhitelistHostSuite) { ASSERT_EQ(0, WhitelistLegacyMain()); }
#endif
