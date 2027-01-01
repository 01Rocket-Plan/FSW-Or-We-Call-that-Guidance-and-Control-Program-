// Host & F´ UT tests for UplinkPipelineCore:
//   deframe -> HMAC-SHA256 + anti-replay -> whitelist -> idempotent abort -> ACK (type=0x05)
// Uses obviously-fake TEST PSK only (never real keys).
#include "Components/Wireless/Framer/FramerCore.hpp"
#include "Components/Wireless/Ports/LogicalPacket.hpp"
#include "Components/Wireless/UplinkAuth/HmacSha256.hpp"
#include "Components/Wireless/UplinkAuth/RamAuthNvStore.hpp"
#include "Components/Wireless/UplinkAuth/UplinkAuthCore.hpp"
#include "Components/Wireless/UplinkAuth/UplinkPacketCodec.hpp"
#include "Components/Wireless/UplinkAuth/UplinkPipelineCore.hpp"

#include <cstdio>
#include <cstring>

namespace {

int g_pipeFailures = 0;

#define PCHECK(cond)                                                                           \
  do {                                                                                         \
    if (!(cond)) {                                                                             \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                    \
      ++g_pipeFailures;                                                                        \
    }                                                                                          \
  } while (0)

const std::uint8_t kTestPsk[32] = {
    0x54, 0x45, 0x53, 0x54, 0x2D, 0x50, 0x53, 0x4B, 0x2D, 0x46, 0x41, 0x4B, 0x45, 0x2D, 0x30, 0x31,
    0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F,
};

struct TestPolicy final : public UplinkAuth::IUplinkPolicy {
  bool denyAll = false;
  std::uint16_t deniedOpcode = 0xFFFFu;
  bool allowCommand(std::uint16_t opcode, std::uint8_t, const std::uint8_t*,
                    std::uint16_t argLen, bool authVerified) override {
    if (denyAll || opcode == deniedOpcode) return false;
    if (opcode == UplinkAuth::OpcodeAuthTable::kProvisionalAbortOpcode) {
      return authVerified && argLen == 0;
    }
    return authVerified;
  }
};

struct TestSink final : public UplinkAuth::IUplinkSink {
  std::uint32_t abortFirstCount = 0;
  std::uint32_t abortRetryCount = 0;
  std::uint32_t cmdCount = 0;
  std::uint32_t ackCount = 0;
  std::uint32_t deframeErrCount = 0;
  std::uint32_t rejectCount = 0;
  std::uint8_t lastAckLogical[Components::WirelessPkt::kMaxBytes]{};
  std::size_t lastAckLogicalLen = 0;
  UplinkAuth::PipelineStatus lastReject = UplinkAuth::PipelineStatus::OK;

  void onAbort(std::uint32_t, bool firstExecution) override {
    if (firstExecution) {
      ++abortFirstCount;
    } else {
      ++abortRetryCount;
    }
  }
  void onCommand(const UplinkAuth::Codec::DecodedCmd&) override { ++cmdCount; }
  void onEmitAck(const std::uint8_t* logicalPkt, std::size_t len) override {
    ++ackCount;
    if (len <= sizeof(lastAckLogical)) {
      std::memcpy(lastAckLogical, logicalPkt, len);
      lastAckLogicalLen = len;
    }
  }
  void onDeframeError(Components::DeframeStatus, std::size_t) override { ++deframeErrCount; }
  void onRejected(UplinkAuth::PipelineStatus status, std::uint16_t, std::uint32_t) override {
    ++rejectCount;
    lastReject = status;
  }
};

std::size_t buildSignedCmdFrame(const std::uint8_t* psk, std::size_t pskLen,
                                std::uint32_t cmdCounter, std::uint16_t opcode,
                                std::uint8_t vehicleId, const std::uint8_t* args,
                                std::uint16_t argLen, std::uint8_t* outFrame,
                                std::size_t outCap, bool sign = true) {
  std::uint8_t tag[UplinkAuth::UplinkAuthCore::kTagBytes]{};
  std::uint8_t tagLen = 0;
  if (sign) {
    std::uint8_t macMsg[UplinkAuth::UplinkAuthCore::kMacHeaderBytes +
                        UplinkAuth::UplinkAuthCore::kMaxArgsBytes];
    const std::size_t macLen = UplinkAuth::UplinkAuthCore::buildMacMessage(
        UplinkAuth::UplinkAuthCore::kDomainTag, UplinkAuth::UplinkAuthCore::kDomainTagLen,
        vehicleId, cmdCounter, opcode, args, argLen, macMsg, sizeof(macMsg));
    UplinkAuth::hmacSha256(psk, pskLen, macMsg, macLen, tag);
    tagLen = static_cast<std::uint8_t>(UplinkAuth::UplinkAuthCore::kTagBytes);
  }
  std::uint8_t payload[256];
  const std::size_t payloadLen = UplinkAuth::Codec::encodeCmd(
      cmdCounter, opcode, vehicleId, args, argLen, sign ? tag : nullptr, tagLen,
      payload, sizeof(payload));
  if (payloadLen == 0) return 0;

  Components::FrameRequest req{};
  req.type = Components::FrameType::CMD;
  req.source = Components::FrameSource::GROUND;
  req.apid = UplinkAuth::Codec::kApidUplinkCmd;
  req.seq = cmdCounter;
  req.bootCount = 0;
  req.t_s = 12.5;
  req.valid = true;
  req.payload = payload;
  req.payloadLen = static_cast<std::uint16_t>(payloadLen);

  Components::FramerCore framer;
  const Components::FrameResult fr = framer.build(req, outFrame, outCap);
  return fr.ok ? fr.len : 0;
}

void testValidAbortAndIdempotentRetryAfterLostAck() {
  UplinkAuth::RamAuthNvStore store;
  store.setPsk(kTestPsk, sizeof(kTestPsk));
  UplinkAuth::UplinkAuthCore auth(store);
  PCHECK(auth.init() == UplinkAuth::AuthStatus::Ok);

  TestPolicy policy;
  TestSink sink;
  UplinkAuth::UplinkPipelineCore pipe(auth, policy, sink);
  pipe.setVehicleId(static_cast<std::uint8_t>(Components::FrameSource::DS));

  // 1) First authenticated abort (cmdCounter = 1) -> executes abort + emits ACK(OK)
  std::uint8_t frame1[256];
  const std::size_t len1 = buildSignedCmdFrame(
      kTestPsk, sizeof(kTestPsk), 1u, UplinkAuth::OpcodeAuthTable::kProvisionalAbortOpcode,
      static_cast<std::uint8_t>(Components::FrameSource::DS), nullptr, 0, frame1, sizeof(frame1));
  PCHECK(len1 == 72u);  // 30 B framer + 10 B cmd header + 32 B HMAC

  const auto st1 = pipe.processFrame(frame1, len1, 100.25, 1);
  PCHECK(st1 == UplinkAuth::PipelineStatus::OK);
  PCHECK(pipe.abortLatched());
  PCHECK(pipe.abortExecCount() == 1u);
  PCHECK(pipe.abortRetryCount() == 0u);
  PCHECK(sink.abortFirstCount == 1u);
  PCHECK(sink.abortRetryCount == 0u);
  PCHECK(sink.ackCount == 1u);

  // Decode emitted ACK LogicalPacket
  Components::WirelessPkt::Header lh{};
  const std::uint8_t* ackBytes = nullptr;
  std::size_t ackBytesLen = 0;
  PCHECK(Components::WirelessPkt::decode(sink.lastAckLogical, sink.lastAckLogicalLen,
                                         lh, ackBytes, ackBytesLen));
  PCHECK(lh.type == static_cast<std::uint8_t>(Components::FrameType::ACK));
  PCHECK(lh.source == static_cast<std::uint8_t>(Components::FrameSource::DS));
  PCHECK(lh.apid == UplinkAuth::Codec::kApidUplinkAck);
  PCHECK(lh.seq == 1u);
  PCHECK(lh.valid);

  UplinkAuth::Codec::AckPayload ack1{};
  PCHECK(UplinkAuth::Codec::decodeAck(ackBytes, ackBytesLen, ack1));
  PCHECK(ack1.ackedSeq == 1u);
  PCHECK(ack1.opcode == UplinkAuth::OpcodeAuthTable::kProvisionalAbortOpcode);
  PCHECK(ack1.status == UplinkAuth::Codec::AckStatus::OK);
  PCHECK((ack1.flags & UplinkAuth::Codec::kAckFlagAbortLatched) != 0u);
  PCHECK(ack1.vehicleId == static_cast<std::uint8_t>(Components::FrameSource::DS));

  // 2) Simulated lost ACK: ground increments cmdCounter = 2 and resends signed abort
  std::uint8_t frame2[256];
  const std::size_t len2 = buildSignedCmdFrame(
      kTestPsk, sizeof(kTestPsk), 2u, UplinkAuth::OpcodeAuthTable::kProvisionalAbortOpcode,
      static_cast<std::uint8_t>(Components::FrameSource::DS), nullptr, 0, frame2, sizeof(frame2));
  PCHECK(len2 == 72u);

  const auto st2 = pipe.processFrame(frame2, len2, 100.50, 1);
  PCHECK(st2 == UplinkAuth::PipelineStatus::OK);
  PCHECK(pipe.abortLatched());
  PCHECK(pipe.abortExecCount() == 1u);   // idempotent: NOT executed twice
  PCHECK(pipe.abortRetryCount() == 1u);
  PCHECK(sink.abortFirstCount == 1u);
  PCHECK(sink.abortRetryCount == 1u);
  PCHECK(sink.ackCount == 2u);

  PCHECK(Components::WirelessPkt::decode(sink.lastAckLogical, sink.lastAckLogicalLen,
                                         lh, ackBytes, ackBytesLen));
  UplinkAuth::Codec::AckPayload ack2{};
  PCHECK(UplinkAuth::Codec::decodeAck(ackBytes, ackBytesLen, ack2));
  PCHECK(ack2.ackedSeq == 2u);
  PCHECK(ack2.status == UplinkAuth::Codec::AckStatus::OK_ALREADY_ABORTED);
  PCHECK((ack2.flags & UplinkAuth::Codec::kAckFlagAbortLatched) != 0u);

  // 3) Replay of frame1 or frame2 must be rejected with NO ACK and NO abort
  PCHECK(pipe.processFrame(frame1, len1, 100.75, 1) == UplinkAuth::PipelineStatus::REPLAY);
  PCHECK(pipe.processFrame(frame2, len2, 100.80, 1) == UplinkAuth::PipelineStatus::REPLAY);
  PCHECK(pipe.replayCount() == 2u);
  PCHECK(sink.ackCount == 2u);
  PCHECK(auth.lastCmdCounter() == 2u);
}

void testTamperedBadHmacAndBadCrcRejectedNoAckNoAbort() {
  UplinkAuth::RamAuthNvStore store;
  store.setPsk(kTestPsk, sizeof(kTestPsk));
  UplinkAuth::UplinkAuthCore auth(store);
  PCHECK(auth.init() == UplinkAuth::AuthStatus::Ok);

  TestPolicy policy;
  TestSink sink;
  UplinkAuth::UplinkPipelineCore pipe(auth, policy, sink);

  std::uint8_t wrongPsk[32];
  std::memcpy(wrongPsk, kTestPsk, sizeof(wrongPsk));
  wrongPsk[0] ^= 0xFFu;

  // Wrong HMAC key (valid CRC, bad HMAC)
  std::uint8_t badHmacFrame[256];
  const std::size_t badHmacLen = buildSignedCmdFrame(
      wrongPsk, sizeof(wrongPsk), 1u, UplinkAuth::OpcodeAuthTable::kProvisionalAbortOpcode,
      static_cast<std::uint8_t>(Components::FrameSource::DS), nullptr, 0, badHmacFrame,
      sizeof(badHmacFrame));
  PCHECK(pipe.processFrame(badHmacFrame, badHmacLen, 10.0, 0) ==
         UplinkAuth::PipelineStatus::AUTH_FAIL);
  PCHECK(!pipe.abortLatched());
  PCHECK(sink.ackCount == 0u);
  PCHECK(pipe.authFailCount() == 1u);
  PCHECK(auth.lastCmdCounter() == 0u);  // anti-replay counter did NOT advance

  // Corrupted CRC
  std::uint8_t badCrcFrame[256];
  const std::size_t badCrcLen = buildSignedCmdFrame(
      kTestPsk, sizeof(kTestPsk), 1u, UplinkAuth::OpcodeAuthTable::kProvisionalAbortOpcode,
      static_cast<std::uint8_t>(Components::FrameSource::DS), nullptr, 0, badCrcFrame,
      sizeof(badCrcFrame));
  badCrcFrame[badCrcLen - 1] ^= 0x01u;
  PCHECK(pipe.processFrame(badCrcFrame, badCrcLen, 10.1, 0) ==
         UplinkAuth::PipelineStatus::DEFRAME_ERROR);
  PCHECK(!pipe.abortLatched());
  PCHECK(sink.ackCount == 0u);
  PCHECK(pipe.deframeErrorCount() == 1u);

  // Wrong vehicleId (US command sent to DS)
  std::uint8_t wrongVidFrame[256];
  const std::size_t wrongVidLen = buildSignedCmdFrame(
      kTestPsk, sizeof(kTestPsk), 1u, UplinkAuth::OpcodeAuthTable::kProvisionalAbortOpcode,
      static_cast<std::uint8_t>(Components::FrameSource::US), nullptr, 0, wrongVidFrame,
      sizeof(wrongVidFrame));
  PCHECK(pipe.processFrame(wrongVidFrame, wrongVidLen, 10.2, 0) ==
         UplinkAuth::PipelineStatus::VEHICLE_MISMATCH);
  PCHECK(!pipe.abortLatched());
  PCHECK(sink.ackCount == 0u);

  // Whitelist denied -> no ACK, no command execution
  policy.deniedOpcode = 0x0011u;
  std::uint8_t deniedFrame[256];
  const std::size_t deniedLen = buildSignedCmdFrame(
      kTestPsk, sizeof(kTestPsk), 1u, 0x0011u,
      static_cast<std::uint8_t>(Components::FrameSource::DS), nullptr, 0, deniedFrame,
      sizeof(deniedFrame));
  PCHECK(pipe.processFrame(deniedFrame, deniedLen, 10.3, 0) ==
         UplinkAuth::PipelineStatus::WHITELIST_DENIED);
  PCHECK(sink.cmdCount == 0u);
  PCHECK(sink.ackCount == 0u);
}

void testMissingKeyFailClosed() {
  UplinkAuth::RamAuthNvStore store;  // No PSK loaded
  UplinkAuth::UplinkAuthCore auth(store);
  PCHECK(auth.init() == UplinkAuth::AuthStatus::Ok);
  PCHECK(!auth.pskLoaded());

  TestPolicy policy;
  TestSink sink;
  UplinkAuth::UplinkPipelineCore pipe(auth, policy, sink);

  std::uint8_t frame[256];
  const std::size_t len = buildSignedCmdFrame(
      kTestPsk, sizeof(kTestPsk), 1u, UplinkAuth::OpcodeAuthTable::kProvisionalAbortOpcode,
      static_cast<std::uint8_t>(Components::FrameSource::DS), nullptr, 0, frame, sizeof(frame));
  PCHECK(pipe.processFrame(frame, len, 1.0, 0) == UplinkAuth::PipelineStatus::MISSING_KEY);
  PCHECK(!pipe.abortLatched());
  PCHECK(sink.ackCount == 0u);
}

void testEndToEndWithFramerAck() {
  // Verify the LogicalPacket emitted by UplinkPipelineCore frames cleanly into a 39 B ACK air frame
  // and parses back identically via FramerCore::parse + Codec::decodeAck.
  UplinkAuth::RamAuthNvStore store;
  store.setPsk(kTestPsk, sizeof(kTestPsk));
  UplinkAuth::UplinkAuthCore auth(store);
  PCHECK(auth.init() == UplinkAuth::AuthStatus::Ok);

  TestPolicy policy;
  TestSink sink;
  UplinkAuth::UplinkPipelineCore pipe(auth, policy, sink);

  std::uint8_t cmdFrame[256];
  const std::size_t cmdLen = buildSignedCmdFrame(
      kTestPsk, sizeof(kTestPsk), 7u, UplinkAuth::OpcodeAuthTable::kProvisionalAbortOpcode,
      static_cast<std::uint8_t>(Components::FrameSource::DS), nullptr, 0, cmdFrame,
      sizeof(cmdFrame));
  PCHECK(pipe.processFrame(cmdFrame, cmdLen, 42.5, 3) == UplinkAuth::PipelineStatus::OK);
  PCHECK(sink.ackCount == 1u);

  Components::WirelessPkt::Header lh{};
  const std::uint8_t* p = nullptr;
  std::size_t pLen = 0;
  PCHECK(Components::WirelessPkt::decode(sink.lastAckLogical, sink.lastAckLogicalLen, lh, p, pLen));

  Components::FrameRequest freq{};
  freq.type = static_cast<Components::FrameType>(lh.type);
  freq.source = static_cast<Components::FrameSource>(lh.source);
  freq.apid = lh.apid;
  freq.seq = lh.seq;
  freq.bootCount = lh.bootCount;
  freq.t_s = lh.t_s;
  freq.valid = lh.valid;
  freq.payload = p;
  freq.payloadLen = static_cast<std::uint16_t>(pLen);

  Components::FramerCore framer;
  std::uint8_t ackAir[128];
  const Components::FrameResult fr = framer.build(freq, ackAir, sizeof(ackAir));
  PCHECK(fr.ok);
  PCHECK(fr.len == 39u);  // 26 header + 9 ACK payload + 4 CRC

  Components::ParsedFrame pf{};
  PCHECK(Components::FramerCore::parse(ackAir, fr.len, pf) == Components::DeframeStatus::OK);
  PCHECK(pf.type == Components::FrameType::ACK);
  PCHECK(pf.apid == UplinkAuth::Codec::kApidUplinkAck);
  UplinkAuth::Codec::AckPayload ack{};
  PCHECK(UplinkAuth::Codec::decodeAck(pf.payload, pf.payloadLen, ack));
  PCHECK(ack.ackedSeq == 7u);
  PCHECK(ack.opcode == UplinkAuth::OpcodeAuthTable::kProvisionalAbortOpcode);
  PCHECK(ack.status == UplinkAuth::Codec::AckStatus::OK);
  PCHECK((ack.flags & UplinkAuth::Codec::kAckFlagAbortLatched) != 0u);
}

// Permissive policy: proves rejection comes from the authentication layer itself,
// independent of the removed whitelist entry.
struct PermissivePolicy final : public UplinkAuth::IUplinkPolicy {
  std::uint32_t calls = 0;
  bool allowCommand(std::uint16_t, std::uint8_t, const std::uint8_t*, std::uint16_t,
                    bool) override {
    ++calls;
    return true;
  }
};

void testRemovedGimbalUnauthenticatedRejectedNoExecutionNoAck() {
  constexpr std::uint16_t kRemoved = 0x0200;
  const std::uint8_t args[2] = {0x00, 0x2D};
  std::uint8_t wrongPsk[32];
  std::memcpy(wrongPsk, kTestPsk, sizeof(wrongPsk));
  wrongPsk[0] ^= 0xFFu;

  for (const Components::FrameSource vehicle :
       {Components::FrameSource::DS, Components::FrameSource::US}) {
    const std::uint8_t vid = static_cast<std::uint8_t>(vehicle);
    UplinkAuth::RamAuthNvStore store;
    store.setPsk(kTestPsk, sizeof(kTestPsk));
    UplinkAuth::UplinkAuthCore auth(store);
    PCHECK(auth.init() == UplinkAuth::AuthStatus::Ok);
    PermissivePolicy policy;
    TestSink sink;
    UplinkAuth::UplinkPipelineCore pipe(auth, policy, sink);
    pipe.setVehicleId(vid);

    std::uint8_t frame[256];
    std::size_t len = buildSignedCmdFrame(kTestPsk, sizeof(kTestPsk), 1u, kRemoved, vid, args, 2,
                                          frame, sizeof(frame), false);
    PCHECK(len == 42u);
    PCHECK(pipe.processFrame(frame, len, 1.0, 0) == UplinkAuth::PipelineStatus::MALFORMED_CMD);

    len = buildSignedCmdFrame(wrongPsk, sizeof(wrongPsk), 1u, kRemoved, vid, args, 2, frame,
                              sizeof(frame));
    PCHECK(len == 74u);
    PCHECK(pipe.processFrame(frame, len, 1.1, 0) == UplinkAuth::PipelineStatus::AUTH_FAIL);

    PCHECK(policy.calls == 0u);
    PCHECK(sink.rejectCount == 2u);
    PCHECK(sink.cmdCount == 0u);
    PCHECK(sink.abortFirstCount == 0u);
    PCHECK(sink.abortRetryCount == 0u);
    PCHECK(sink.ackCount == 0u);
    PCHECK(pipe.acceptedCount() == 0u);
    PCHECK(pipe.ackSentCount() == 0u);
    PCHECK(auth.lastCmdCounter() == 0u);
    PCHECK(auth.lastExemptCounter() == 0u);

    // Control: the same opcode and counter with a valid HMAC reaches this permissive
    // test policy, executes once and gets an ACK. The real whitelist denies it
    // (see testRemovedGimbalWithDefaultWhitelist in WhitelistHostTest.cpp).
    len = buildSignedCmdFrame(kTestPsk, sizeof(kTestPsk), 1u, kRemoved, vid, args, 2, frame,
                              sizeof(frame));
    PCHECK(pipe.processFrame(frame, len, 1.2, 0) == UplinkAuth::PipelineStatus::OK);
    PCHECK(sink.cmdCount == 1u);
    PCHECK(sink.ackCount == 1u);
  }

  UplinkAuth::RamAuthNvStore noKeyStore;
  UplinkAuth::UplinkAuthCore noKeyAuth(noKeyStore);
  PCHECK(noKeyAuth.init() == UplinkAuth::AuthStatus::Ok);
  PermissivePolicy policy;
  TestSink sink;
  UplinkAuth::UplinkPipelineCore pipe(noKeyAuth, policy, sink);
  const std::uint8_t vid = static_cast<std::uint8_t>(Components::FrameSource::US);
  pipe.setVehicleId(vid);
  std::uint8_t frame[256];
  for (const bool sign : {false, true}) {
    const std::size_t len = buildSignedCmdFrame(kTestPsk, sizeof(kTestPsk), 1u, kRemoved, vid,
                                                args, 2, frame, sizeof(frame), sign);
    PCHECK(len != 0u);
    PCHECK(pipe.processFrame(frame, len, 2.0, 0) == UplinkAuth::PipelineStatus::MISSING_KEY);
  }
  PCHECK(sink.cmdCount == 0u);
  PCHECK(sink.ackCount == 0u);
}

void testEveryRepresentativeOpcodeRequiresHmacInPipeline() {
  const std::uint16_t opcodes[] = {0x0000, 0x0001, 0x0010, 0x0011, 0x0012, 0x0200, 0xFFFF};
  UplinkAuth::RamAuthNvStore store;
  store.setPsk(kTestPsk, sizeof(kTestPsk));
  UplinkAuth::UplinkAuthCore auth(store);
  PCHECK(auth.init() == UplinkAuth::AuthStatus::Ok);
  PermissivePolicy policy;
  TestSink sink;
  UplinkAuth::UplinkPipelineCore pipe(auth, policy, sink);
  const std::uint8_t vid = static_cast<std::uint8_t>(Components::FrameSource::DS);

  for (const std::uint16_t opcode : opcodes) {
    std::uint8_t frame[256];
    const std::size_t len = buildSignedCmdFrame(kTestPsk, sizeof(kTestPsk), 1u, opcode, vid,
                                                nullptr, 0, frame, sizeof(frame), false);
    PCHECK(len != 0u);
    PCHECK(pipe.processFrame(frame, len, 1.0, 0) == UplinkAuth::PipelineStatus::MALFORMED_CMD);
  }
  PCHECK(policy.calls == 0u);
  PCHECK(sink.cmdCount == 0u);
  PCHECK(sink.abortFirstCount == 0u);
  PCHECK(sink.ackCount == 0u);
  PCHECK(!pipe.abortLatched());
}

int UplinkPipelineLegacyMain() {
  g_pipeFailures = 0;
  testValidAbortAndIdempotentRetryAfterLostAck();
  testTamperedBadHmacAndBadCrcRejectedNoAckNoAbort();
  testMissingKeyFailClosed();
  testEndToEndWithFramerAck();
  testRemovedGimbalUnauthenticatedRejectedNoExecutionNoAck();
  testEveryRepresentativeOpcodeRequiresHmacInPipeline();
  if (g_pipeFailures == 0) {
    std::printf("ALL UPLINK PIPELINE TESTS PASSED\n");
    return 0;
  }
  std::printf("%d PIPELINE CHECK(s) FAILED\n", g_pipeFailures);
  return 1;
}

}  // namespace

#ifdef HOST_TEST_MAIN
int main() { return UplinkPipelineLegacyMain(); }
#else
#include <gtest/gtest.h>
TEST(Wireless, UplinkPipelineHostSuite) { ASSERT_EQ(0, UplinkPipelineLegacyMain()); }
#endif
