#include "Components/Wireless/TlmSend/TlmSendCore.hpp"
#include "Components/Wireless/TlmSend/CorePackCodec.hpp"
#include "Components/Wireless/RfDriver/LoraTimeOnAir.hpp"
#include <cassert>
#include <cmath>
#include <limits>
#include <cstdio>
#include <vector>

using namespace Components;

namespace {

class FakeTime : public ITlmTimeSource {
 public:
  double t = 0.0;
  double now_s() override { return t; }
};

class FakeProvider : public ITlmChannelProvider {
 public:
  explicit FakeProvider(bool hasData = true) : m_has(hasData) {}
  uint16_t sample(uint16_t apid, uint8_t* buf, uint16_t cap) override {
    if (!m_has) return 0;
    if (cap < 4) return 0;
    buf[0] = static_cast<uint8_t>(apid & 0xFF);
    buf[1] = static_cast<uint8_t>((apid >> 8) & 0xFF);
    buf[2] = 0xAB;
    buf[3] = 0xCD;
    return 4;
  }
  void setHasData(bool h) { m_has = h; }
 private:
  bool m_has;
};

class CollectSink : public ITlmSink {
 public:
  std::vector<TlmPacket> pkts;
  void onPacket(const TlmPacket& p) override { pkts.push_back(p); }
};

struct EvRec : ITlmSendEvents {
  int nonmono = 0;
  void onTimeNonMonotonic(uint16_t, double, double) override { ++nonmono; }
};

void test_rate_10hz() {
  TlmSendCore core;
  FakeTime time;
  CollectSink sink;
  FakeProvider prov;
  core.setTimeSource(&time);
  core.setSink(&sink);
  core.setProvider(&prov);
  assert(core.addChannel(0x010, 10));
  for (int i = 0; i < 100; ++i) {
    time.t = i * 0.01;
    core.tick();
  }
  assert(sink.pkts.size() >= 9 && sink.pkts.size() <= 11);
}

void test_seq_contiguous() {
  TlmSendCore core;
  FakeTime time;
  CollectSink sink;
  FakeProvider prov;
  core.setTimeSource(&time);
  core.setSink(&sink);
  core.setProvider(&prov);
  assert(core.addChannel(200, 5));
  for (int i = 0; i < 50; ++i) {
    time.t = i * 0.01;
    core.tick();
  }
  uint32_t expect = 0;
  for (const auto& p : sink.pkts) {
    assert(p.hdr.seq == expect);
    expect++;
  }
  assert(core.seqOf(200) == expect);
}

void test_ts_monotonic() {
  TlmSendCore core;
  FakeTime time;
  CollectSink sink;
  FakeProvider prov;
  core.setTimeSource(&time);
  core.setSink(&sink);
  core.setProvider(&prov);
  assert(core.addChannel(300, 3));
  for (int i = 0; i < 40; ++i) {
    time.t = i * 0.01;
    core.tick();
  }
  double prev = -1.0;
  for (const auto& p : sink.pkts) {
    assert(p.hdr.t_s >= prev);
    prev = p.hdr.t_s;
  }
}

void test_disable_channel() {
  TlmSendCore core;
  FakeTime time;
  CollectSink sink;
  FakeProvider prov;
  core.setTimeSource(&time);
  core.setSink(&sink);
  core.setProvider(&prov);
  assert(core.addChannel(400, 2));
  for (int i = 0; i < 10; ++i) {
    time.t = i * 0.01;
    core.tick();
  }
  size_t before = sink.pkts.size();
  assert(core.setEnabled(400, false));
  for (int i = 10; i < 30; ++i) {
    time.t = i * 0.01;
    core.tick();
  }
  assert(sink.pkts.size() == before);
}

void test_no_data() {
  TlmSendCore core;
  FakeTime time;
  CollectSink sink;
  FakeProvider prov(false);
  core.setTimeSource(&time);
  core.setSink(&sink);
  core.setProvider(&prov);
  assert(core.addChannel(500, 2));
  for (int i = 0; i < 20; ++i) {
    time.t = i * 0.01;
    core.tick();
  }
  assert(sink.pkts.empty());
  assert(core.seqOf(500) == 0u);
  prov.setHasData(true);
  for (int i = 20; i < 40; ++i) {
    time.t = i * 0.01;
    core.tick();
  }
  assert(!sink.pkts.empty());
  assert(sink.pkts.front().hdr.seq == 0u);
}

void test_multi_apid_seq() {
  TlmSendCore core;
  FakeTime time;
  CollectSink sink;
  FakeProvider prov;
  core.setTimeSource(&time);
  core.setSink(&sink);
  core.setProvider(&prov);
  assert(core.addChannel(600, 2));
  assert(core.addChannel(601, 4));
  for (int i = 0; i < 40; ++i) {
    time.t = i * 0.01;
    core.tick();
  }
  uint32_t a = 0, b = 0;
  for (const auto& p : sink.pkts) {
    if (p.apid == 600) a++;
    if (p.apid == 601) b++;
  }
  assert(core.seqOf(600) == a);
  assert(core.seqOf(601) == b);
  assert(a > b);
}

void test_dup_and_fields() {
  TlmSendCore core;
  FakeTime time;
  CollectSink sink;
  FakeProvider prov;
  core.setTimeSource(&time);
  core.setSink(&sink);
  core.setProvider(&prov);
  core.setSource(TlmSource::US);
  core.setBootCount(7);
  assert(core.addChannel(700, 1));
  assert(!core.addChannel(700, 1));
  time.t = 1.0;
  core.tick();
  assert(!sink.pkts.empty());
  const TlmPacket& p = sink.pkts.front();
  assert(p.src == TlmSource::US);
  assert(p.bootCount == 7);
  assert(p.type == TlmPktType::TLM);
  assert(static_cast<uint8_t>(p.type) == 0x01);
}

void test_time_nonmonotonic_event() {
  TlmSendCore core;
  FakeTime time;
  CollectSink sink;
  FakeProvider prov;
  EvRec ev;
  core.setTimeSource(&time);
  core.setSink(&sink);
  core.setProvider(&prov);
  core.setEventSink(&ev);
  assert(core.addChannel(0x010, 1));
  time.t = 10.0;
  core.tick();
  time.t = 9.0;  // go backwards
  core.tick();
  assert(ev.nonmono == 1);
  assert(core.timeNonMonoCount() == 1);
  assert(sink.pkts.size() == 2);
  // 仍送出實際（倒退的）時間
  assert(sink.pkts[1].hdr.t_s == 9.0);
  assert(sink.pkts[1].hdr.seq == 1);
}

// ---- 新測試（Issue #64 §2.3）----

//! 模擬 F´ 外殼的 sample()：CorePack 18 B、GPS 16 B、其他 4 B
class PackProvider : public ITlmChannelProvider {
 public:
  uint16_t sample(uint16_t apid, uint8_t* buf, uint16_t cap) override {
    if (apid == 0x011) {
      CorePack::Pack p{};
      return static_cast<uint16_t>(CorePack::encode(p, buf, cap));
    }
    if (apid == 0x012) {
      GpsPack::Pack p{};
      return static_cast<uint16_t>(GpsPack::encode(p, buf, cap));
    }
    if (cap < 4) return 0;
    buf[0] = 0;
    buf[1] = 0;
    buf[2] = 0;
    buf[3] = 0;
    return 4;
  }
};

void test_corepack_5hz_60s() {
  TlmSendCore core;
  FakeTime time;
  CollectSink sink;
  PackProvider prov;
  core.setTimeSource(&time);
  core.setSink(&sink);
  core.setProvider(&prov);
  assert(core.addChannel(0x011, 20));  // 5 Hz @ rg100Hz
  // 60 s @ 10 ms ＝ 6000 拍
  for (int i = 0; i < 6000; ++i) {
    time.t = i * 0.01;
    core.tick();
  }
  uint32_t n = 0;
  for (const auto& p : sink.pkts) {
    if (p.apid == 0x011) {
      ++n;
      assert(p.payloadLen == CorePack::kPayloadBytes);
    }
  }
  assert(n == 300u);
}

void test_gps_1hz_60s() {
  TlmSendCore core;
  FakeTime time;
  CollectSink sink;
  PackProvider prov;
  core.setTimeSource(&time);
  core.setSink(&sink);
  core.setProvider(&prov);
  assert(core.addChannel(0x012, 100));  // 1 Hz @ rg100Hz
  for (int i = 0; i < 6000; ++i) {
    time.t = i * 0.01;
    core.tick();
  }
  uint32_t n = 0;
  for (const auto& p : sink.pkts) {
    if (p.apid == 0x012) {
      ++n;
      assert(p.payloadLen == GpsPack::kPayloadBytes);
    }
  }
  assert(n == 60u);
}

void test_corepack_codec_roundtrip() {
  CorePack::Pack p;
  p.pulse_us[0] = 1000;
  p.pulse_us[1] = 1500;
  p.pulse_us[2] = 2000;
  p.pulse_us[3] = 65535;
  p.quat[0] = 1.0;
  p.quat[1] = 0.0;
  p.quat[2] = -1.0;
  p.quat[3] = 0.5;
  p.aligned = true;
  p.locked = false;
  uint8_t buf[CorePack::kPayloadBytes];
  const size_t n = CorePack::encode(p, buf, sizeof(buf));
  assert(n == CorePack::kPayloadBytes);
  assert(n == 18u);
  CorePack::Pack q;
  assert(CorePack::decode(buf, n, q));
  for (int i = 0; i < 4; ++i) assert(q.pulse_us[i] == p.pulse_us[i]);
  assert(std::fabs(q.quat[0] - 1.0) < 1e-3);
  assert(std::fabs(q.quat[1] - 0.0) < 1e-3);
  assert(std::fabs(q.quat[2] - (-1.0)) < 1e-3);
  assert(std::fabs(q.quat[3] - 0.5) < 1e-3);
  assert(q.aligned == true);
  assert(q.locked == false);
  // 保留位元組為 0
  assert(buf[17] == 0);
}

void test_corepack_codec_clamp() {
  CorePack::Pack p;
  p.quat[0] = 2.0;   // 夾到 1.0
  p.quat[1] = -3.0;  // 夾到 -1.0
  p.quat[2] = 0.0;
  p.quat[3] = 0.0;
  uint8_t buf[CorePack::kPayloadBytes];
  assert(CorePack::encode(p, buf, sizeof(buf)) == CorePack::kPayloadBytes);
  CorePack::Pack q;
  assert(CorePack::decode(buf, sizeof(buf), q));
  assert(std::fabs(q.quat[0] - 1.0) < 1e-3);
  assert(std::fabs(q.quat[1] - (-1.0)) < 1e-3);
}

void test_gps_codec_roundtrip() {
  GpsPack::Pack p;
  p.lat_1e7 = 250000000;   // 25.0°
  p.lon_1e7 = -1210000000; // -121.0°
  p.alt_mm = 123456;
  p.fixType = 3;
  p.sats = 12;
  p.hdop_x100 = 250;
  uint8_t buf[GpsPack::kPayloadBytes];
  const size_t n = GpsPack::encode(p, buf, sizeof(buf));
  assert(n == GpsPack::kPayloadBytes);
  assert(n == 16u);
  GpsPack::Pack q;
  assert(GpsPack::decode(buf, n, q));
  assert(q.lat_1e7 == p.lat_1e7);
  assert(q.lon_1e7 == p.lon_1e7);
  assert(q.alt_mm == p.alt_mm);
  assert(q.fixType == p.fixType);
  assert(q.sats == p.sats);
  assert(q.hdop_x100 == p.hdop_x100);
}

void test_rate_div_zero_disables() {
  TlmSendCore core;
  FakeTime time;
  CollectSink sink;
  FakeProvider prov;
  core.setTimeSource(&time);
  core.setSink(&sink);
  core.setProvider(&prov);
  // addChannel(rateDiv=0) → 停用
  assert(core.addChannel(800, 0));
  for (int i = 0; i < 50; ++i) {
    time.t = i * 0.01;
    core.tick();
  }
  assert(sink.pkts.empty());
  // setRateDiv(0) → 停用
  assert(core.setRateDiv(800, 5));
  for (int i = 50; i < 100; ++i) {
    time.t = i * 0.01;
    core.tick();
  }
  assert(!sink.pkts.empty());
  const size_t before = sink.pkts.size();
  assert(core.setRateDiv(800, 0));
  for (int i = 100; i < 200; ++i) {
    time.t = i * 0.01;
    core.tick();
  }
  assert(sink.pkts.size() == before);
}

void test_airtime_ticks() {
  // SF7／125 kHz／4:5、前導 8、顯式標頭、CRC 開；tick 10 ms
  LoraModemConfig cfg;
  cfg.sf = 7;
  cfg.bw_Hz = 125000;
  cfg.cr = 1;
  cfg.preambleLen = 8;
  cfg.explicitHeader = true;
  cfg.crcOn = true;
  cfg.ldro = LoraLdro::AUTO;
  // CorePack 空中幀 ＝ 26＋18＋4 ＝ 48 B → 10 拍
  assert(loraAirtimeTicks(cfg, 48, 10000) == 10u);
  // GPS 空中幀 ＝ 26＋16＋4 ＝ 46 B → 10 拍
  assert(loraAirtimeTicks(cfg, 46, 10000) == 10u);
}

}  // namespace

// 編譯期檢查（不靠 sanitizer）：NaN 分量必須是 0。quatToI16 是 constexpr；
// 若把 NaN 防護拿掉，常數求值會碰到 double→int16 未定義轉型，這行會編譯失敗。
static_assert(CorePack::quatToI16(std::numeric_limits<double>::quiet_NaN()) == 0, "NaN 四元數分量必須輸出 0");
static_assert(CorePack::quatToI16(-std::numeric_limits<double>::quiet_NaN()) == 0, "負 NaN 也必須輸出 0");

// 執行期：直接檢查輸出位元組（4 個分量全 NaN → 位元組 8..15 全為 0；旗標與其他欄位不受影響）
void test_review_nan_quat_bytes() {
  CorePack::Pack p;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  volatile double vnan = nan;  // 避免編譯器常數折疊
  for (int i = 0; i < 4; ++i) p.quat[i] = vnan;
  p.pulse_us[0] = 1500;
  p.aligned = true;
  uint8_t buf[CorePack::kPayloadBytes];
  for (size_t i = 0; i < sizeof(buf); ++i) buf[i] = 0xAA;  // 預填非 0：確認真的有寫 0
  assert(CorePack::encode(p, buf, sizeof(buf)) == CorePack::kPayloadBytes);
  for (size_t i = 8; i < 16; ++i) assert(buf[i] == 0x00);
  assert(buf[0] == 0x05 && buf[1] == 0xDC);  // 1500 = 0x05DC
  assert(buf[16] == CorePack::kFlagAligned);
  assert(buf[17] == 0x00);
  // 單一分量 NaN，其餘正常：只有該分量為 0
  p.quat[0] = 0.5;
  p.quat[1] = vnan;
  p.quat[2] = -0.5;
  p.quat[3] = 1.0;
  assert(CorePack::encode(p, buf, sizeof(buf)) == CorePack::kPayloadBytes);
  assert(buf[8] == 0x40 && buf[9] == 0x00);    // 0.5×32767 四捨五入 16384 = 0x4000
  assert(buf[10] == 0x00 && buf[11] == 0x00);  // NaN → 0
  assert(buf[12] == 0xC0 && buf[13] == 0x00);  // −16384 = 0xC000
  assert(buf[14] == 0x7F && buf[15] == 0xFF);  // 1.0 → 32767
}

// Review #64：NaN／Inf 四元數不可觸發 double→int16 未定義轉型
void test_review_nan_quat() {
  CorePack::Pack p;
  p.quat[0] = std::nan("");
  p.quat[1] = std::numeric_limits<double>::infinity();
  p.quat[2] = -std::numeric_limits<double>::infinity();
  p.quat[3] = 0.5;
  uint8_t buf[CorePack::kPayloadBytes]{};
  assert(CorePack::encode(p, buf, sizeof(buf)) == CorePack::kPayloadBytes);
  CorePack::Pack q;
  assert(CorePack::decode(buf, sizeof(buf), q));
  assert(q.quat[0] == 0.0);
  assert(q.quat[1] > 0.999);
  assert(q.quat[2] < -0.999);
}

// Review #64：參數重載（setRateDiv）不可把 SET_ENABLED 關掉的頻道又打開
void test_review_rate_reload_keeps_disable() {
  TlmSendCore core;
  FakeTime time;
  CollectSink sink;
  FakeProvider prov;
  core.setTimeSource(&time);
  core.setSink(&sink);
  core.setProvider(&prov);
  assert(core.addChannel(900, 5));
  assert(core.setEnabled(900, false));
  assert(core.setRateDiv(900, 5));  // 模擬參數重載
  for (int i = 0; i < 100; ++i) {
    time.t = i * 0.01;
    core.tick();
  }
  assert(sink.pkts.empty());
}


// UsMcu 設定檔：TlmSource::US、CorePack 停用（rateDiv=0）、GPS 1 Hz＋P3 1 Hz＋P4 0.5 Hz
void test_usmcu_profile_source_and_rates() {
  TlmSendCore core;
  FakeTime time;
  CollectSink sink;
  FakeProvider prov;
  core.setTimeSource(&time);
  core.setSink(&sink);
  core.setProvider(&prov);
  core.setSource(TlmSource::US);
  assert(core.source() == TlmSource::US);
  assert(core.addChannel(0x011, 20));   // CorePack
  assert(core.addChannel(0x012, 100));  // GPS 1 Hz
  assert(core.addChannel(0x030, 100));  // P3 1 Hz
  assert(core.addChannel(0x040, 200));  // P4 0.5 Hz
  // UsMcu 停用 CorePack
  assert(core.setRateDiv(0x011, 0));
  for (int i = 0; i < 600; ++i) {  // 6 s @ rg100Hz
    time.t = i * 0.01;
    core.tick();
  }
  int cntCore = 0, cntGps = 0, cntP3 = 0, cntP4 = 0;
  for (const auto& p : sink.pkts) {
    assert(p.src == TlmSource::US);
    if (p.apid == 0x011) ++cntCore;
    else if (p.apid == 0x012) ++cntGps;
    else if (p.apid == 0x030) ++cntP3;
    else if (p.apid == 0x040) ++cntP4;
  }
  assert(cntCore == 0);
  assert(cntGps == 6);
  assert(cntP3 == 6);
  assert(cntP4 == 3);
}

// GpsPack::fromRadAndMeters：正常轉換（弧度→1e-7°、公尺→mm、hdop×100）
void test_gps_from_rad_and_meters() {
  constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
  const GpsPack::Pack p = GpsPack::fromRadAndMeters(25.0330 * kDegToRad, 121.5654 * kDegToRad, 123.456f, 2u, 11u, 1.25f);
  assert(p.lat_1e7 == 250330000);
  assert(p.lon_1e7 == 1215654000);
  assert(p.alt_mm >= 123455 && p.alt_mm <= 123457);
  assert(p.fixType == 2u);
  assert(p.sats == 11u);
  assert(p.hdop_x100 == 125u);
  uint8_t buf[GpsPack::kPayloadBytes]{};
  assert(GpsPack::encode(p, buf, sizeof(buf)) == GpsPack::kPayloadBytes);
  GpsPack::Pack q{};
  assert(GpsPack::decode(buf, sizeof(buf), q));
  assert(q.lat_1e7 == p.lat_1e7 && q.lon_1e7 == p.lon_1e7 && q.alt_mm == p.alt_mm);
  assert(q.fixType == p.fixType && q.sats == p.sats && q.hdop_x100 == p.hdop_x100);
}

// GpsPack::fromRadAndMeters：NaN／無窮大／超界夾住，無 UB
void test_gps_from_rad_and_meters_nan_and_clamp() {
  const GpsPack::Pack nanP =
      GpsPack::fromRadAndMeters(std::nan(""), std::nan(""), std::nanf(""), 0u, 0u, std::nanf(""));
  assert(nanP.lat_1e7 == 0 && nanP.lon_1e7 == 0 && nanP.alt_mm == 0 && nanP.hdop_x100 == 0);
  const GpsPack::Pack hiP = GpsPack::fromRadAndMeters(100.0, -100.0, 1e12f, 2u, 20u, 9999.0f);
  assert(hiP.lat_1e7 == 900000000);
  assert(hiP.lon_1e7 == -1800000000);
  assert(hiP.alt_mm == 2000000000);
  assert(hiP.hdop_x100 == 65535u);
  const GpsPack::Pack negHdop = GpsPack::fromRadAndMeters(0.0, 0.0, -50.0f, 1u, 4u, -2.5f);
  assert(negHdop.alt_mm == -50000);
  assert(negHdop.hdop_x100 == 0u);
}

static int TlmSendLegacyMain() {
  test_rate_10hz();
  test_seq_contiguous();
  test_ts_monotonic();
  test_disable_channel();
  test_no_data();
  test_multi_apid_seq();
  test_dup_and_fields();
  test_time_nonmonotonic_event();
  test_corepack_5hz_60s();
  test_gps_1hz_60s();
  test_corepack_codec_roundtrip();
  test_corepack_codec_clamp();
  test_gps_codec_roundtrip();
  test_rate_div_zero_disables();
  test_airtime_ticks();
  test_review_nan_quat();
  test_review_nan_quat_bytes();
  test_review_rate_reload_keeps_disable();
  test_usmcu_profile_source_and_rates();
  test_gps_from_rad_and_meters();
  test_gps_from_rad_and_meters_nan_and_clamp();
  std::printf("TlmSendHostTest: all 21 tests passed\n");
  return 0;
}

// 真 F´ UT（gtest，ctest 會跑）；-DHOST_TEST_MAIN 時仍可用舊的 run_host_tests.sh 快速自測
#ifdef HOST_TEST_MAIN
int main() { return TlmSendLegacyMain(); }
#else
#include <gtest/gtest.h>
TEST(Wireless, TlmSendHostSuite) { ASSERT_EQ(0, TlmSendLegacyMain()); }
#endif
