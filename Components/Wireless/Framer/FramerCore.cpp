#include "FramerCore.hpp"
#include <cstring>

namespace Components {

namespace {
inline void putU16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>((v >> 8) & 0xFF);
  p[1] = static_cast<uint8_t>(v & 0xFF);
}
inline void putU32(uint8_t* p, uint32_t v) {
  p[0] = static_cast<uint8_t>((v >> 24) & 0xFF);
  p[1] = static_cast<uint8_t>((v >> 16) & 0xFF);
  p[2] = static_cast<uint8_t>((v >> 8) & 0xFF);
  p[3] = static_cast<uint8_t>(v & 0xFF);
}
inline void putU64(uint8_t* p, uint64_t v) {
  for (int i = 0; i < 8; ++i) {
    p[i] = static_cast<uint8_t>((v >> (56 - 8 * i)) & 0xFF);
  }
}
inline uint16_t getU16(const uint8_t* p) {
  return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) |
                               static_cast<uint16_t>(p[1]));
}
inline uint32_t getU32(const uint8_t* p) {
  return (static_cast<uint32_t>(p[0]) << 24) |
         (static_cast<uint32_t>(p[1]) << 16) |
         (static_cast<uint32_t>(p[2]) << 8) |
         static_cast<uint32_t>(p[3]);
}
inline uint64_t getU64(const uint8_t* p) {
  uint64_t v = 0;
  for (int i = 0; i < 8; ++i) {
    v = (v << 8) | static_cast<uint64_t>(p[i]);
  }
  return v;
}
inline uint64_t f64ToBits(double d) {
  uint64_t u = 0;
  static_assert(sizeof(double) == sizeof(uint64_t), "F64 layout");
  std::memcpy(&u, &d, sizeof(u));
  return u;
}
inline double bitsToF64(uint64_t u) {
  double d = 0.0;
  static_assert(sizeof(double) == sizeof(uint64_t), "F64 layout");
  std::memcpy(&d, &u, sizeof(d));
  return d;
}
}  // namespace

uint32_t FramerCore::crc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint32_t>(data[i]);
    for (int b = 0; b < 8; ++b) {
      const uint32_t mask = 0u - (crc & 1u);
      crc = (crc >> 1) ^ (0xEDB88320u & mask);
    }
  }
  return crc ^ 0xFFFFFFFFu;
}

void FramerCore::setFrameMax(size_t frameMax_B) { m_frameMax = frameMax_B; }

void FramerCore::emitError(FramerError e, uint32_t detail) {
  if (m_events != nullptr) m_events->onFramerError(e, detail);
}

FrameResult FramerCore::build(const FrameRequest& req, uint8_t* out, size_t outCap) {
  FrameResult r{};
  if (req.payload == nullptr && req.payloadLen != 0) {
    emitError(FramerError::NULL_PAYLOAD, req.payloadLen);
    return r;
  }
  if ((req.apid & 0xF800u) != 0) {
    emitError(FramerError::BAD_APID, req.apid);
    return r;
  }
  const size_t total =
      FRAMER_HEADER_BYTES + static_cast<size_t>(req.payloadLen) + FRAMER_TRAILER_CRC;
  if (m_frameMax != 0 && total > m_frameMax) {
    emitError(FramerError::PAYLOAD_TOO_LARGE, static_cast<uint32_t>(total));
    return r;
  }
  if (out == nullptr || outCap < total) {
    emitError(FramerError::BUFFER_TOO_SMALL, static_cast<uint32_t>(outCap));
    return r;
  }

  putU32(out + FRAMER_OFF_SYNC, FRAMER_SYNC);
  putU32(out + FRAMER_OFF_LEN, static_cast<uint32_t>(req.payloadLen));
  out[FRAMER_OFF_VER_TYPE] = static_cast<uint8_t>(static_cast<uint8_t>(req.type) & 0x1Fu);
  out[FRAMER_OFF_SOURCE] = static_cast<uint8_t>(req.source);
  putU16(out + FRAMER_OFF_APID, static_cast<uint16_t>(req.apid & 0x07FFu));
  putU32(out + FRAMER_OFF_SEQ, req.seq);
  out[FRAMER_OFF_BOOT] = req.bootCount;
  putU64(out + FRAMER_OFF_TS, f64ToBits(req.t_s));
  out[FRAMER_OFF_VALID] = req.valid ? 1u : 0u;
  for (uint16_t i = 0; i < req.payloadLen; ++i) {
    out[FRAMER_OFF_PAYLOAD + i] = req.payload[i];
  }
  const size_t crcStart = FRAMER_OFF_LEN;
  const size_t crcLen = total - FRAMER_TRAILER_CRC - crcStart;
  const uint32_t c = crc32(out + crcStart, crcLen);
  putU32(out + total - FRAMER_TRAILER_CRC, c);

  r.data = out;
  r.len = total;
  r.ok = true;
  return r;
}

DeframeStatus FramerCore::parse(const uint8_t* data, size_t len, ParsedFrame& out) {
  out = ParsedFrame{};
  if (data == nullptr) {
    return DeframeStatus::NULL_INPUT;
  }
  if (len < FRAMER_HEADER_BYTES + FRAMER_TRAILER_CRC) {
    return DeframeStatus::TOO_SHORT;
  }
  if (getU32(data + FRAMER_OFF_SYNC) != FRAMER_SYNC) {
    return DeframeStatus::BAD_SYNC;
  }
  const uint32_t payloadLen = getU32(data + FRAMER_OFF_LEN);
  if (payloadLen > 0xFFFFu) {
    return DeframeStatus::LEN_MISMATCH;
  }
  const size_t expectedTotal =
      FRAMER_HEADER_BYTES + static_cast<size_t>(payloadLen) + FRAMER_TRAILER_CRC;
  if (expectedTotal != len) {
    return DeframeStatus::LEN_MISMATCH;
  }
  const uint8_t verType = data[FRAMER_OFF_VER_TYPE];
  if ((verType & 0xE0u) != 0u) {
    return DeframeStatus::BAD_VERSION;
  }
  const uint16_t apid = getU16(data + FRAMER_OFF_APID);
  if ((apid & 0xF800u) != 0u) {
    return DeframeStatus::BAD_APID;
  }
  const size_t crcStart = FRAMER_OFF_LEN;
  const size_t crcLen = len - FRAMER_TRAILER_CRC - crcStart;
  const uint32_t calcCrc = crc32(data + crcStart, crcLen);
  const uint32_t wireCrc = getU32(data + len - FRAMER_TRAILER_CRC);
  if (calcCrc != wireCrc) {
    return DeframeStatus::BAD_CRC;
  }

  out.type = static_cast<FrameType>(verType & 0x1Fu);
  out.source = static_cast<FrameSource>(data[FRAMER_OFF_SOURCE]);
  out.apid = apid;
  out.seq = getU32(data + FRAMER_OFF_SEQ);
  out.bootCount = data[FRAMER_OFF_BOOT];
  out.t_s = bitsToF64(getU64(data + FRAMER_OFF_TS));
  out.valid = (data[FRAMER_OFF_VALID] != 0u);
  out.payload = (payloadLen > 0u) ? (data + FRAMER_OFF_PAYLOAD) : nullptr;
  out.payloadLen = static_cast<uint16_t>(payloadLen);
  return DeframeStatus::OK;
}

}  // namespace Components
