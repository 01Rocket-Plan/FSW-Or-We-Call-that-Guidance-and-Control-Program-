// FramerTest：9 個測試，覆蓋 §12.2 framer 全部測試條件 + frameMax_B=255
// 1) 已知向量組幀後 CRC 正確
// 2) 超長酬載拒絕並發事件
// 3) 欄位偏移與長度與 §2 表一致
// 4) 同步字正確
// 5) 大端序可重現（黃金向量）
// 6) 緩衝不足拒絕並發事件
// 7) APID 超 11 位拒絕並發事件
// 8) 預設 frameMax_B=255（SX1278 單包上限）
// 9) 超過 255 Byte 拒絕；恰 255 通過
#include "Components/Wireless/Framer/FramerCore.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace Components;

namespace {
struct EvRecorder : IFramerEvents {
  int count = 0;
  FramerError last = FramerError::NONE;
  uint32_t lastDetail = 0;
  void onFramerError(FramerError code, uint32_t detail) override {
    ++count;
    last = code;
    lastDetail = detail;
  }
};

uint32_t readU32(const uint8_t* p) {
  return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]);
}
uint16_t readU16(const uint8_t* p) {
  return static_cast<uint16_t>((uint16_t(p[0]) << 8) | uint16_t(p[1]));
}
uint64_t readU64(const uint8_t* p) {
  uint64_t v = 0;
  for (int i = 0; i < 8; ++i) v = (v << 8) | p[i];
  return v;
}
}  // namespace

static int FramerLegacyMain() {
  // ---- Test 1: 已知向量 CRC 正確 ----
  {
    uint8_t payload[4] = {0x01, 0x02, 0x03, 0x04};
    FrameRequest req{};
    req.type = FrameType::TLM;
    req.source = FrameSource::DS;
    req.apid = 0x123;
    req.seq = 0x11223344u;
    req.bootCount = 7;
    req.t_s = 1000.5;
    req.valid = true;
    req.payload = payload;
    req.payloadLen = 4;

    uint8_t out[128];
    FramerCore core;
    FrameResult r = core.build(req, out, sizeof(out));
    assert(r.ok);
    const size_t expectLen = FRAMER_HEADER_BYTES + 4 + FRAMER_TRAILER_CRC;
    assert(r.len == expectLen);

    // 重算 CRC 應與尾端一致
    const size_t crcStart = FRAMER_OFF_LEN;
    const size_t crcLen = r.len - FRAMER_TRAILER_CRC - crcStart;
    uint32_t c = FramerCore::crc32(out + crcStart, crcLen);
    uint32_t tail = readU32(out + r.len - FRAMER_TRAILER_CRC);
    assert(c == tail);
    std::printf("Test1 CRC OK (0x%08X)\n", c);
  }

  // ---- Test 2: 超長酬載拒絕並發事件 ----
  {
    uint8_t payload[16] = {0};
    FrameRequest req{};
    req.apid = 1;
    req.payload = payload;
    req.payloadLen = 16;
    uint8_t out[256];
    EvRecorder ev;
    FramerCore core;
    core.setFrameMax(FRAMER_HEADER_BYTES + 4 + FRAMER_TRAILER_CRC);  // 允許 payload=4
    core.setEventSink(&ev);
    FrameResult r = core.build(req, out, sizeof(out));
    assert(!r.ok);
    assert(ev.count == 1);
    assert(ev.last == FramerError::PAYLOAD_TOO_LARGE);
    std::printf("Test2 PAYLOAD_TOO_LARGE OK (detail=%u)\n", ev.lastDetail);
  }

  // ---- Test 3: 欄位偏移與長度與 §2 一致 ----
  {
    assert(FRAMER_OFF_SYNC == 0);
    assert(FRAMER_OFF_LEN == 4);
    assert(FRAMER_OFF_VER_TYPE == 8);
    assert(FRAMER_OFF_SOURCE == 9);
    assert(FRAMER_OFF_APID == 10);
    assert(FRAMER_OFF_SEQ == 12);
    assert(FRAMER_OFF_BOOT == 16);
    assert(FRAMER_OFF_TS == 17);
    assert(FRAMER_OFF_VALID == 25);
    assert(FRAMER_OFF_PAYLOAD == 26);
    assert(FRAMER_HEADER_BYTES == 26);

    uint8_t payload[2] = {0xAA, 0xBB};
    FrameRequest req{};
    req.type = FrameType::EVT;
    req.source = FrameSource::US;
    req.apid = 0x0A5;
    req.seq = 0xCAFEBABEu;
    req.bootCount = 3;
    req.t_s = 42.25;
    req.valid = false;
    req.payload = payload;
    req.payloadLen = 2;
    uint8_t out[128];
    FramerCore core;
    FrameResult r = core.build(req, out, sizeof(out));
    assert(r.ok);
    assert(out[FRAMER_OFF_VER_TYPE] == static_cast<uint8_t>(FrameType::EVT));
    assert(out[FRAMER_OFF_SOURCE] == static_cast<uint8_t>(FrameSource::US));
    assert(readU16(out + FRAMER_OFF_APID) == 0x0A5);
    assert(readU32(out + FRAMER_OFF_SEQ) == 0xCAFEBABEu);
    assert(out[FRAMER_OFF_BOOT] == 3);
    assert(out[FRAMER_OFF_VALID] == 0);
    assert(readU32(out + FRAMER_OFF_LEN) == 2);
    std::printf("Test3 field offsets OK\n");
  }

  // ---- Test 4: 同步字正確 ----
  {
    uint8_t payload[1] = {0x00};
    FrameRequest req{};
    req.apid = 0;
    req.payload = payload;
    req.payloadLen = 1;
    uint8_t out[64];
    FramerCore core;
    FrameResult r = core.build(req, out, sizeof(out));
    assert(r.ok);
    assert(readU32(out + FRAMER_OFF_SYNC) == 0xDEADBEEFu);
    std::printf("Test4 SYNC OK\n");
  }

  // ---- Test 5: 大端序可重現（黃金向量） ----
  {
    uint8_t payload[2] = {0xDE, 0xAD};
    FrameRequest req{};
    req.type = FrameType::CMD;
    req.source = FrameSource::GROUND;
    req.apid = 0x7FF;
    req.seq = 1;
    req.bootCount = 0;
    req.t_s = 1.0;
    req.valid = true;
    req.payload = payload;
    req.payloadLen = 2;
    uint8_t a[64], b[64];
    FramerCore core;
    core.setFrameMax(64);
    FrameResult ra = core.build(req, a, sizeof(a));
    FrameResult rb = core.build(req, b, sizeof(b));
    assert(ra.ok && rb.ok);
    assert(ra.len == rb.len);
    for (size_t i = 0; i < ra.len; ++i) assert(a[i] == b[i]);
    // 檢查已知欄位大端
    assert(readU32(a + FRAMER_OFF_SYNC) == 0xDEADBEEFu);
    assert(a[FRAMER_OFF_VER_TYPE] == 0x04);
    assert(a[FRAMER_OFF_SOURCE] == 0x10);
    assert(readU16(a + FRAMER_OFF_APID) == 0x07FF);
    assert(readU64(a + FRAMER_OFF_TS) == 0x3FF0000000000000ull);
    std::printf("Test5 golden vector stable OK\n");
  }

  // ---- Test 6: 緩衝不足拒絕並發事件 ----
  {
    uint8_t payload[4] = {1, 2, 3, 4};
    FrameRequest req{};
    req.apid = 1;
    req.payload = payload;
    req.payloadLen = 4;
    uint8_t out[8];
    EvRecorder ev;
    FramerCore core;
    core.setEventSink(&ev);
    FrameResult r = core.build(req, out, sizeof(out));
    assert(!r.ok);
    assert(ev.count == 1);
    assert(ev.last == FramerError::BUFFER_TOO_SMALL);
    std::printf("Test6 BUFFER_TOO_SMALL OK\n");
  }

  // ---- Test 7: APID 超 11 位拒絕並發事件 ----
  {
    uint8_t payload[1] = {0};
    FrameRequest req{};
    req.apid = 0x0800;  // 第 12 位
    req.payload = payload;
    req.payloadLen = 1;
    uint8_t out[64];
    EvRecorder ev;
    FramerCore core;
    core.setEventSink(&ev);
    FrameResult r = core.build(req, out, sizeof(out));
    assert(!r.ok);
    assert(ev.count == 1);
    assert(ev.last == FramerError::BAD_APID);
    assert(ev.lastDetail == 0x0800u);
    std::printf("Test7 BAD_APID OK\n");
  }

  // ---- Test 8: 預設 frameMax_B = 255（LoRa Ra-02／SX1278 單包上限）----
  {
    FramerCore core;
    assert(core.frameMax() == 255);
    std::printf("Test8 default frameMax_B=255 OK\n");
  }

  // ---- Test 9: 總長超過 255 拒絕（SX1278 單包上限）----
  {
    // header 26 + trailer 4 = 30；payload 需 > 225 才讓 total > 255
    uint8_t payload[226];
    for (int i = 0; i < 226; ++i) payload[i] = static_cast<uint8_t>(i);
    FrameRequest req{};
    req.apid = 1;
    req.payload = payload;
    req.payloadLen = 226;  // total = 26+226+4 = 256 > 255
    uint8_t out[512];
    EvRecorder ev;
    FramerCore core;  // default 255
    core.setEventSink(&ev);
    FrameResult r = core.build(req, out, sizeof(out));
    assert(!r.ok);
    assert(ev.count == 1);
    assert(ev.last == FramerError::PAYLOAD_TOO_LARGE);
    // 邊界：225 → total 255 應成功
    req.payloadLen = 225;
    ev.count = 0;
    r = core.build(req, out, sizeof(out));
    assert(r.ok);
    assert(r.len == 255);
    assert(ev.count == 0);
    std::printf("Test9 frameMax 255 boundary OK\n");
  }

  // ---- Test 10: parse() 對稱解幀往返驗證 ----
  {
    uint8_t payload[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60};
    FrameRequest req{};
    req.type = FrameType::CMD;
    req.source = FrameSource::GROUND;
    req.apid = 0x004;
    req.seq = 0x0000002Au;
    req.bootCount = 2;
    req.t_s = 123.75;
    req.valid = true;
    req.payload = payload;
    req.payloadLen = 6;
    uint8_t out[128];
    FramerCore core;
    FrameResult r = core.build(req, out, sizeof(out));
    assert(r.ok);

    ParsedFrame pf{};
    assert(FramerCore::parse(out, r.len, pf) == DeframeStatus::OK);
    assert(pf.type == FrameType::CMD);
    assert(pf.source == FrameSource::GROUND);
    assert(pf.apid == 0x004);
    assert(pf.seq == 0x0000002Au);
    assert(pf.bootCount == 2);
    assert(pf.t_s == 123.75);
    assert(pf.valid);
    assert(pf.payloadLen == 6);
    assert(pf.payload != nullptr);
    assert(std::memcmp(pf.payload, payload, 6) == 0);
    std::printf("Test10 parse round-trip OK\n");
  }

  // ---- Test 11: parse() 錯誤幀拒絕（null／過短／同步字／長度／版本／APID／CRC）----
  {
    uint8_t payload[4] = {0xAA, 0xBB, 0xCC, 0xDD};
    FrameRequest req{};
    req.type = FrameType::ACK;
    req.source = FrameSource::DS;
    req.apid = 0x005;
    req.seq = 7;
    req.payload = payload;
    req.payloadLen = 4;
    uint8_t out[128];
    FramerCore core;
    FrameResult r = core.build(req, out, sizeof(out));
    assert(r.ok);

    ParsedFrame pf{};
    assert(FramerCore::parse(nullptr, r.len, pf) == DeframeStatus::NULL_INPUT);
    assert(FramerCore::parse(out, FRAMER_HEADER_BYTES + FRAMER_TRAILER_CRC - 1, pf) == DeframeStatus::TOO_SHORT);

    uint8_t bad[128];
    std::memcpy(bad, out, r.len);
    bad[0] ^= 0x01;
    assert(FramerCore::parse(bad, r.len, pf) == DeframeStatus::BAD_SYNC);

    assert(FramerCore::parse(out, r.len - 1, pf) == DeframeStatus::LEN_MISMATCH);

    std::memcpy(bad, out, r.len);
    bad[FRAMER_OFF_VER_TYPE] |= 0x20;
    assert(FramerCore::parse(bad, r.len, pf) == DeframeStatus::BAD_VERSION);

    std::memcpy(bad, out, r.len);
    bad[FRAMER_OFF_APID] |= 0x08;
    assert(FramerCore::parse(bad, r.len, pf) == DeframeStatus::BAD_APID);

    std::memcpy(bad, out, r.len);
    bad[FRAMER_OFF_PAYLOAD + 1] ^= 0xFF;
    assert(FramerCore::parse(bad, r.len, pf) == DeframeStatus::BAD_CRC);
    std::printf("Test11 parse negative checks OK\n");
  }

  std::printf("ALL FRAMER TESTS PASSED\n");
  return 0;
}

// 真 F´ UT（gtest，ctest 會跑）；-DHOST_TEST_MAIN 時仍可用舊的 run_host_tests.sh 快速自測
#ifdef HOST_TEST_MAIN
int main() { return FramerLegacyMain(); }
#else
#include <gtest/gtest.h>
TEST(Wireless, FramerHostSuite) { ASSERT_EQ(0, FramerLegacyMain()); }
#endif
