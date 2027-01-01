// UplinkPacketCodec：上行 CMD 酬載與下行 ACK 酬載編解碼（大端、零動態配置）
// 搭配 FramerCore（type=0x04 CMD / type=0x05 ACK）與 WirelessPkt::LogicalPacket 使用。
#ifndef UPLINKAUTH_UPLINKPACKETCODEC_HPP
#define UPLINKAUTH_UPLINKPACKETCODEC_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace UplinkAuth {
namespace Codec {

//! 暫定 APID（待首席對照 Components/Recorder/TELEMETRY_EVENT_DICTIONARY.md 確認；11-bit）
static constexpr std::uint16_t kApidUplinkCmd = 0x004u;
static constexpr std::uint16_t kApidUplinkAck = 0x005u;

//! 上行 CMD 酬載固定標頭：
//!   [0..3] cmdCounter (U32 BE)
//!   [4..5] opcode     (U16 BE)
//!   [6]    vehicleId  (U8: 0x01=DS, 0x02=US)
//!   [7]    tagLen     (U8: 32=HMAC-SHA256, 0=no tag (rejected by default))
//!   [8..9] argLen     (U16 BE)
//!   [10 .. 10+argLen-1] args
//!   [10+argLen .. 10+argLen+tagLen-1] authTag
static constexpr std::size_t kCmdHeaderBytes = 10u;
static constexpr std::size_t kMaxTagBytes = 32u;
static constexpr std::size_t kMaxCmdArgsBytes = 180u;  // 預留 Framer 30 B + 標頭 10 B + Tag 32 B <= 255 B

//! 下行 ACK 酬載（type=0x05，固定 9 B）：
//!   [0..3] ackedSeq   (U32 BE — 已通過驗證的 cmdCounter)
//!   [4..5] opcode     (U16 BE)
//!   [6]    status     (U8 — AckStatus)
//!   [7]    flags      (U8 — bit0: abortLatched)
//!   [8]    vehicleId  (U8 — 0x01=DS, 0x02=US)
static constexpr std::size_t kAckPayloadBytes = 9u;
static constexpr std::uint8_t kAckFlagAbortLatched = 0x01u;

enum class AckStatus : std::uint8_t {
  OK = 0,
  OK_ALREADY_ABORTED = 1,
};

struct DecodedCmd {
  std::uint32_t cmdCounter = 0;
  std::uint16_t opcode = 0;
  std::uint8_t vehicleId = 0;
  std::uint8_t tagLen = 0;
  std::uint16_t argLen = 0;
  const std::uint8_t* args = nullptr;
  const std::uint8_t* authTag = nullptr;
};

struct AckPayload {
  std::uint32_t ackedSeq = 0;
  std::uint16_t opcode = 0;
  AckStatus status = AckStatus::OK;
  std::uint8_t flags = 0;
  std::uint8_t vehicleId = 0;
};

inline void putBe16(std::uint8_t* p, std::uint16_t v) {
  p[0] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
  p[1] = static_cast<std::uint8_t>(v & 0xFFu);
}

inline void putBe32(std::uint8_t* p, std::uint32_t v) {
  p[0] = static_cast<std::uint8_t>((v >> 24) & 0xFFu);
  p[1] = static_cast<std::uint8_t>((v >> 16) & 0xFFu);
  p[2] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
  p[3] = static_cast<std::uint8_t>(v & 0xFFu);
}

inline std::uint16_t getBe16(const std::uint8_t* p) {
  return static_cast<std::uint16_t>((static_cast<std::uint16_t>(p[0]) << 8) |
                                    static_cast<std::uint16_t>(p[1]));
}

inline std::uint32_t getBe32(const std::uint8_t* p) {
  return (static_cast<std::uint32_t>(p[0]) << 24) |
         (static_cast<std::uint32_t>(p[1]) << 16) |
         (static_cast<std::uint32_t>(p[2]) << 8) |
         static_cast<std::uint32_t>(p[3]);
}

inline std::size_t encodeCmd(std::uint32_t cmdCounter, std::uint16_t opcode,
                             std::uint8_t vehicleId, const std::uint8_t* args,
                             std::uint16_t argLen, const std::uint8_t* authTag,
                             std::uint8_t tagLen, std::uint8_t* out, std::size_t outCap) {
  if (argLen > kMaxCmdArgsBytes || tagLen > kMaxTagBytes) return 0;
  if (argLen > 0 && args == nullptr) return 0;
  if (tagLen > 0 && authTag == nullptr) return 0;
  const std::size_t total = kCmdHeaderBytes + static_cast<std::size_t>(argLen) +
                            static_cast<std::size_t>(tagLen);
  if (out == nullptr || outCap < total) return 0;
  putBe32(out + 0, cmdCounter);
  putBe16(out + 4, opcode);
  out[6] = vehicleId;
  out[7] = tagLen;
  putBe16(out + 8, argLen);
  if (argLen > 0) {
    std::memcpy(out + kCmdHeaderBytes, args, argLen);
  }
  if (tagLen > 0) {
    std::memcpy(out + kCmdHeaderBytes + argLen, authTag, tagLen);
  }
  return total;
}

inline bool decodeCmd(const std::uint8_t* in, std::size_t len, DecodedCmd& out) {
  out = DecodedCmd{};
  if (in == nullptr || len < kCmdHeaderBytes) return false;
  const std::uint32_t cmdCounter = getBe32(in + 0);
  const std::uint16_t opcode = getBe16(in + 4);
  const std::uint8_t vehicleId = in[6];
  const std::uint8_t tagLen = in[7];
  const std::uint16_t argLen = getBe16(in + 8);
  if (tagLen > kMaxTagBytes || argLen > kMaxCmdArgsBytes) return false;
  const std::size_t expected = kCmdHeaderBytes + static_cast<std::size_t>(argLen) +
                               static_cast<std::size_t>(tagLen);
  if (len != expected) return false;
  out.cmdCounter = cmdCounter;
  out.opcode = opcode;
  out.vehicleId = vehicleId;
  out.tagLen = tagLen;
  out.argLen = argLen;
  out.args = (argLen > 0) ? (in + kCmdHeaderBytes) : nullptr;
  out.authTag = (tagLen > 0) ? (in + kCmdHeaderBytes + argLen) : nullptr;
  return true;
}

inline std::size_t encodeAck(const AckPayload& ack, std::uint8_t* out, std::size_t outCap) {
  if (out == nullptr || outCap < kAckPayloadBytes) return 0;
  putBe32(out + 0, ack.ackedSeq);
  putBe16(out + 4, ack.opcode);
  out[6] = static_cast<std::uint8_t>(ack.status);
  out[7] = ack.flags;
  out[8] = ack.vehicleId;
  return kAckPayloadBytes;
}

inline bool decodeAck(const std::uint8_t* in, std::size_t len, AckPayload& out) {
  out = AckPayload{};
  if (in == nullptr || len != kAckPayloadBytes) return false;
  out.ackedSeq = getBe32(in + 0);
  out.opcode = getBe16(in + 4);
  out.status = static_cast<AckStatus>(in[6]);
  out.flags = in[7];
  out.vehicleId = in[8];
  return true;
}

}  // namespace Codec
}  // namespace UplinkAuth

#endif
