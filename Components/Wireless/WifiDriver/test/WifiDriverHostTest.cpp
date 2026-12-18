// WifiDriverHostTest：RfDriverCore（原封不動）＋WifiLinkCore＋WifiHalSim。
// 驗證：握手、未關聯不 FAULT、UDP 一幀一包迴路、忙碌續送、斷線、溢位、
//       空 HAL／無 WiFi 型號、憑證缺失、usesLoraAirtime、參數夾取、SoftAP。
// 測試憑證是明顯假值（TEST-WIFI-SSID／test-wifi-pass-fake），不是飛行用字串。
#include "Components/Wireless/RfDriver/RfDriverCore.hpp"
#include "Components/Wireless/WifiDriver/WifiLinkCore.hpp"
#include "Components/Wireless/WifiDriverSim/WifiHalSim.hpp"

#include <cstdio>
#include <cstring>
#include <vector>

using namespace Components;

namespace {

int g_fail = 0;
#define CHECK(c)                                                         \
  do {                                                                   \
    if (!(c)) {                                                          \
      std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);         \
      ++g_fail;                                                          \
    }                                                                    \
  } while (0)

// TEST 假憑證：只存在於本測試檔，不進 WifiCredStore.hpp。
class FakeCredStore final : public IWifiCredStore {
 public:
  bool getSsid(char* buf, std::size_t maxLen) override {
    if (buf == nullptr || maxLen == 0) return false;
    std::strncpy(buf, "TEST-WIFI-SSID", maxLen - 1);
    buf[maxLen - 1] = '\0';
    return true;
  }
  bool getPassword(char* buf, std::size_t maxLen) override {
    if (buf == nullptr || maxLen == 0) return false;
    std::strncpy(buf, "test-wifi-pass-fake", maxLen - 1);
    buf[maxLen - 1] = '\0';
    return true;
  }
};

class Sink final : public IRfSink {
 public:
  void onStateChange(DrvState, DrvState to) override { states.push_back(to); }
  void onEvent(RfEvent ev, uint32_t) override { events.push_back(ev); }
  void onUplink(const uint8_t* d, uint32_t n) override { uplink.insert(uplink.end(), d, d + n); }
  void onComStatus(bool r) override { comReady = r; }
  bool has(RfEvent e) const {
    for (RfEvent x : events)
      if (x == e) return true;
    return false;
  }
  std::vector<DrvState> states;
  std::vector<RfEvent> events;
  std::vector<uint8_t> uplink;
  bool comReady = false;
};

class Txq final : public IRfTxQueue {
 public:
  WifiLinkCore* link = nullptr;
  uint32_t popFrame(uint8_t* buf, uint32_t maxLen) override {
    if (link != nullptr && link->txPending()) return 0;
    if (frames.empty()) return 0;
    std::vector<uint8_t> f = frames.front();
    frames.erase(frames.begin());
    if (f.size() > maxLen) return 0;
    for (size_t i = 0; i < f.size(); ++i) buf[i] = f[i];
    return static_cast<uint32_t>(f.size());
  }
  std::vector<std::vector<uint8_t>> frames;
};

std::vector<uint8_t> pattern(uint32_t n, uint8_t seed) {
  std::vector<uint8_t> v(n);
  for (uint32_t i = 0; i < n; ++i) v[i] = static_cast<uint8_t>(seed + i * 7u);
  return v;
}

struct Rig {
  WifiHalSim hal;
  FakeCredStore creds;
  WifiLinkCore link;
  Sink sink;
  Txq txq;
  RfDriverCore drv;
  double t = 0.0;
  explicit Rig(const WifiRadioConfig& c = WifiRadioConfig{})
      : link(hal, creds), drv(link, sink, txq) {
    txq.link = &link;
    link.configure(c);
    drv.setTxDoneSource(&link);
    drv.configure(RfParams{});
    drv.start();
  }
  void step(int n = 1) {
    for (int i = 0; i < n; ++i) {
      hal.advance();
      link.service();
      drv.tick(t);
      t += 0.01;
    }
  }
};

void test_sta_loopback() {
  Rig r;
  r.hal.setAssociated(true);
  r.hal.setPeerAvailable(true);
  r.hal.setLoopback(true);
  r.step(5);
  CHECK(r.drv.state() == DrvState::READY);
  const std::vector<uint8_t> f = pattern(16, 3);
  r.txq.frames.push_back(f);
  r.step(3);
  CHECK(r.hal.sentCount() == 1u);
  CHECK(r.hal.lastSentLen() == f.size());
  CHECK(std::memcmp(r.hal.lastSent(), f.data(), f.size()) == 0);
  CHECK(r.drv.sentFrames() == 1u);
  CHECK(r.link.rxFrames() == 1u);
  CHECK(r.sink.uplink.size() == f.size());
  CHECK(std::memcmp(r.sink.uplink.data(), f.data(), f.size()) == 0);
}

void test_ready_without_link_never_faults() {
  Rig r;
  r.step(5);
  CHECK(r.drv.state() == DrvState::READY);
  CHECK(!r.link.linkUp());
  CHECK(r.link.ready());
  for (int i = 0; i < 10; ++i) r.txq.frames.push_back(pattern(40, 1));
  r.step(800);
  CHECK(r.drv.state() == DrvState::READY);
  CHECK(r.link.noLinkDrops() == 10u);
  CHECK(r.drv.txDroppedCount() == 10u);
  CHECK(r.hal.sentCount() == 0u);
}

void test_busy_retry_and_reject() {
  Rig r;
  r.hal.setAssociated(true);
  r.hal.setPeerAvailable(true);
  r.hal.setSendSlotsPerTick(0);
  r.step(5);
  const std::vector<uint8_t> f = pattern(8, 9);
  r.txq.frames.push_back(f);
  r.step(1);
  CHECK(r.link.txPending());
  CHECK(r.hal.sentCount() == 0u);
  CHECK(r.drv.sentFrames() == 0u);
  // 上一幀還沒送完：佇列下一幀不得被當成已送
  r.txq.frames.push_back(pattern(8, 11));
  r.step(1);
  CHECK(r.link.txPending());
  CHECK(r.txq.frames.size() == 1u);
  CHECK(r.hal.sentCount() == 0u);
  // 恢復槽數後續送第一幀（同一拍 Core 也可能接著送出佇列裡的第二幀）
  r.hal.setSendSlotsPerTick(4);
  r.step(2);
  CHECK(!r.link.txPending());
  CHECK(r.hal.sentCount() >= 1u);
  CHECK(r.drv.sentFrames() >= 1u);
  CHECK(r.txq.frames.empty());
}

void test_direct_busy_drop() {
  WifiHalSim hal;
  FakeCredStore creds;
  WifiLinkCore core(hal, creds);
  CHECK(core.init());
  hal.setAssociated(true);
  hal.setPeerAvailable(true);
  hal.setSendSlotsPerTick(0);
  core.service();
  uint8_t a[4] = {1, 2, 3, 4};
  CHECK(core.writeFrame(a, sizeof(a)) == static_cast<int32_t>(sizeof(a)));
  CHECK(core.txPending());
  uint8_t b[4] = {5, 6, 7, 8};
  CHECK(core.writeFrame(b, sizeof(b)) == 0);
  CHECK(core.busyDrops() == 1u);
}

void test_disconnect_aborts_tx() {
  Rig r;
  r.hal.setAssociated(true);
  r.hal.setPeerAvailable(true);
  r.hal.setSendSlotsPerTick(0);
  r.step(5);
  r.txq.frames.push_back(pattern(8, 2));
  r.step(1);
  CHECK(r.link.txPending());
  r.hal.setAssociated(false);
  r.step(2);
  CHECK(!r.link.txPending());
  CHECK(r.link.linkDownCount() >= 1u);
  CHECK(r.link.txAbortedOnLinkLoss() >= 1u);
  CHECK(r.drv.state() == DrvState::READY);
}

void test_overflow() {
  WifiHalSim hal;
  FakeCredStore creds;
  WifiLinkCore core(hal, creds);
  CHECK(core.init());
  hal.setAssociated(true);
  hal.setPeerAvailable(true);
  core.service();
  uint8_t big[kWifiMaxFrame + 10];
  std::memset(big, 0xAA, sizeof(big));
  hal.injectRx(big, static_cast<uint32_t>(sizeof(big)));
  core.service();
  CHECK(core.rxOverflowDrops() == 1u);
  CHECK(core.rxFrames() == 0u);
  uint8_t rx[kWifiMaxFrame];
  CHECK(core.readBytes(rx, sizeof(rx)) == 0);
}

void test_unsupported_and_empty_hal() {
  WifiHalSim hal;
  FakeCredStore creds;
  WifiLinkCore core(hal, creds);
  WifiRadioConfig c;
  c.hwModel = WifiHwKind::UNSUPPORTED;
  core.configure(c);
  CHECK(!core.init());
  CHECK(!core.ready());

  WifiHalSim hal2;
  WifiLinkCore core2(hal2, creds);
  hal2.setStackStartOk(false);
  CHECK(!core2.init());

  // 經 RfDriverCore：INIT 失敗 → FAULT
  Rig r;
  r.hal.setStackStartOk(false);
  r.step(3);
  CHECK(r.drv.state() == DrvState::FAULT);
  CHECK(r.sink.has(RfEvent::FAULT));
}

void test_missing_creds() {
  WifiHalSim hal;
  EmptyWifiCredStore creds;
  WifiLinkCore core(hal, creds);
  CHECK(!core.init());
  CHECK(!core.ready());
}

void test_airtime_txdone() {
  WifiHalSim hal;
  FakeCredStore creds;
  WifiLinkCore core(hal, creds);
  CHECK(!core.usesLoraAirtime());
  Rig r;
  r.hal.setAssociated(true);
  r.hal.setPeerAvailable(true);
  r.step(5);
  r.txq.frames.push_back(pattern(12, 4));
  r.step(2);
  CHECK(r.drv.sentFrames() == 1u);
  CHECK(r.drv.lastTxAirtimeUs() == 0u);
}

void test_clamp() {
  CHECK(WifiLinkCore::clampChannel(0, WifiHalMode::STA) == 0);
  CHECK(WifiLinkCore::clampChannel(20, WifiHalMode::STA) == 13);
  CHECK(WifiLinkCore::clampChannel(0, WifiHalMode::SOFT_AP) == 1);
  CHECK(WifiLinkCore::clampChannel(20, WifiHalMode::SOFT_AP) == 13);
  CHECK(WifiLinkCore::clampChannel(6, WifiHalMode::SOFT_AP) == 6);
  CHECK(WifiLinkCore::clampTxPower(0) == kWifiTxPowerMinEsp32_dBm);
  CHECK(WifiLinkCore::clampTxPower(30) == kWifiTxPowerMaxEsp32_dBm);
  CHECK(WifiLinkCore::clampTxPower(15) == 15);

  WifiRadioConfig c;
  c.channel = 99;
  c.txPower_dBm = 1;
  c.mode = WifiHalMode::SOFT_AP;
  c.hwModel = static_cast<WifiHwKind>(9);
  WifiRadioConfig o = clampWifiConfig(c);
  CHECK(o.hwModel == WifiHwKind::UNSUPPORTED);
  CHECK(o.channel == 13);
  CHECK(o.txPower_dBm == kWifiTxPowerMinEsp32_dBm);
}

void test_softap_loopback() {
  WifiRadioConfig c;
  c.mode = WifiHalMode::SOFT_AP;
  c.channel = 6;
  Rig r(c);
  CHECK(r.link.channel() == 6);
  r.hal.setAssociated(true);
  r.hal.setPeerAvailable(true);
  r.hal.setLoopback(true);
  r.step(5);
  const std::vector<uint8_t> f = {1, 2, 3, 4};
  r.txq.frames.push_back(f);
  r.step(3);
  CHECK(r.hal.sentCount() == 1u);
  CHECK(r.sink.uplink == f);
  CHECK(r.drv.sentFrames() == 1u);
}

void test_learn_peer_from_rx() {
  WifiRadioConfig c;
  c.learnPeerFromRx = true;
  WifiHalSim hal;
  FakeCredStore creds;
  WifiLinkCore core(hal, creds);
  core.configure(c);
  CHECK(core.init());
  CHECK(hal.lastConfig().learnPeerFromRx);
  hal.setAssociated(true);
  hal.setPeerAvailable(false);
  core.service();
  CHECK(!core.linkUp());
  uint8_t f[4] = {9, 8, 7, 6};
  hal.injectRx(f, sizeof(f));
  core.service();
  CHECK(hal.learnedPeer());
  CHECK(core.linkUp());
  CHECK(core.rxFrames() == 1u);
}


void test_uplink_512b_no_truncation() {
  Rig r;
  r.hal.setAssociated(true);
  r.hal.setPeerAvailable(true);
  r.drv.start();
  r.step(3);
  CHECK(r.drv.state() == DrvState::READY);

  // 300 B (>256 B, <=512 B) 經 WifiLinkCore + RfDriverCore::stepRx() 整幀送達，不截斷
  std::vector<uint8_t> pkt300(300u);
  for (std::size_t i = 0; i < pkt300.size(); ++i) pkt300[i] = static_cast<uint8_t>((i * 7u + 3u) & 0xFFu);
  r.sink.uplink.clear();
  r.hal.injectRx(pkt300.data(), static_cast<uint32_t>(pkt300.size()));
  r.step(1);
  CHECK(r.sink.uplink.size() == 300u);
  CHECK(r.sink.uplink == pkt300);

  // 512 B 滿上限不截斷
  std::vector<uint8_t> pkt512(512u);
  for (std::size_t i = 0; i < pkt512.size(); ++i) pkt512[i] = static_cast<uint8_t>((i * 13u + 1u) & 0xFFu);
  r.sink.uplink.clear();
  r.hal.injectRx(pkt512.data(), static_cast<uint32_t>(pkt512.size()));
  r.step(1);
  CHECK(r.sink.uplink.size() == 512u);
  CHECK(r.sink.uplink == pkt512);

  // 513 B 超過上限：整包丟、計溢位、不交半幀
  std::vector<uint8_t> pkt513(513u, 0xAAu);
  r.sink.uplink.clear();
  const uint32_t dropsBefore = r.link.rxOverflowDrops();
  r.hal.injectRx(pkt513.data(), static_cast<uint32_t>(pkt513.size()));
  r.step(1);
  CHECK(r.sink.uplink.empty());
  CHECK(r.link.rxOverflowDrops() == dropsBefore + 1u);
}

void test_static_ip_and_dhcp_config() {
  // 靜態 IP（DsMcu 暫定：192.168.4.11，遮罩 255.255.255.0，閘道 192.168.4.1）
  {
    WifiRadioConfig c;
    c.mode = WifiHalMode::STA;
    c.staticIp = 0xC0A8040Bu;
    c.subnetMask = 0xFFFFFF00u;
    c.gatewayIp = 0xC0A80401u;
    c.peerIp = 0xC0A80401u;
    c.localPort = 4211u;
    c.peerPort = 4211u;
    WifiHalSim hal;
    FakeCredStore creds;
    WifiLinkCore core(hal, creds);
    core.configure(c);
    CHECK(core.init());
    CHECK(hal.lastConfig().staticIp == 0xC0A8040Bu);
    CHECK(hal.lastConfig().subnetMask == 0xFFFFFF00u);
    CHECK(hal.lastConfig().gatewayIp == 0xC0A80401u);
    CHECK(hal.lastConfig().peerIp == 0xC0A80401u);
    CHECK(hal.lastConfig().peerPort == 4211u);
  }
  // staticIp == 0 維持 DHCP
  {
    WifiRadioConfig c;
    c.mode = WifiHalMode::STA;
    c.staticIp = 0u;
    WifiHalSim hal;
    FakeCredStore creds;
    WifiLinkCore core(hal, creds);
    core.configure(c);
    CHECK(core.init());
    CHECK(hal.lastConfig().staticIp == 0u);
  }
}

void test_distinct_node_udp_ports() {
  // 三個 STA 客戶端各有獨立地面 UDP 埠（DsMcu 4211 / UsMcu 4212 / ESP32-CAM 4213）
  const uint16_t ports[3] = {4211u, 4212u, 4213u};
  const uint32_t ips[3] = {0xC0A8040Bu, 0xC0A8040Cu, 0xC0A8040Du};
  WifiHalSim hals[3];
  FakeCredStore creds;
  for (int i = 0; i < 3; ++i) {
    WifiRadioConfig c;
    c.staticIp = ips[i];
    c.peerIp = 0xC0A80401u;
    c.localPort = ports[i];
    c.peerPort = ports[i];
    WifiLinkCore core(hals[i], creds);
    core.configure(c);
    CHECK(core.init());
    CHECK(hals[i].lastConfig().staticIp == ips[i]);
    CHECK(hals[i].lastConfig().peerPort == ports[i]);
  }
  CHECK(hals[0].lastConfig().peerPort != hals[1].lastConfig().peerPort);
  CHECK(hals[1].lastConfig().peerPort != hals[2].lastConfig().peerPort);
  CHECK(hals[0].lastConfig().peerPort != hals[2].lastConfig().peerPort);
}

void test_nonblocking_reconnect_backoff() {
  WifiHalSim hal;
  FakeCredStore creds;
  WifiLinkCore core(hal, creds);
  WifiRadioConfig c;
  c.mode = WifiHalMode::STA;
  core.configure(c);

  WifiReconnectConfig rc;
  rc.initialBackoff_ms = 500u;
  rc.maxBackoff_ms = 5000u;
  core.configureReconnect(rc);

  CHECK(core.init());
  hal.setPeerAvailable(true);
  hal.setAssociated(true);
  core.service(1000u);
  CHECK(core.linkUp());
  CHECK(core.reconnectCount() == 0u);

  // 斷線：不阻塞，500 ms 前不觸發重連
  hal.setAssociated(false);
  core.service(1100u);  // 排程在 1100 + 500 = 1600 ms
  CHECK(!core.linkUp());
  CHECK(core.reconnectLogic().pending());
  CHECK(core.reconnectLogic().backoffMs() == 500u);
  CHECK(hal.reconnectRequests() == 0u);

  core.service(1599u);
  CHECK(hal.reconnectRequests() == 0u);

  // 第 1 次重連 @ 1600 ms → 下次退避 1000 ms (2600 ms)
  core.service(1600u);
  CHECK(hal.reconnectRequests() == 1u);
  CHECK(core.reconnectCount() == 1u);
  CHECK(core.reconnectLogic().backoffMs() == 1000u);

  // 第 2 次 @ 2600 ms → 退避 2000 ms (4600 ms)
  core.service(2600u);
  CHECK(hal.reconnectRequests() == 2u);
  CHECK(core.reconnectLogic().backoffMs() == 2000u);

  // 第 3 次 @ 4600 ms → 退避 4000 ms (8600 ms)
  core.service(4600u);
  CHECK(hal.reconnectRequests() == 3u);
  CHECK(core.reconnectLogic().backoffMs() == 4000u);

  // 第 4 次 @ 8600 ms → 退避夾在上限 5000 ms (13600 ms)
  core.service(8600u);
  CHECK(hal.reconnectRequests() == 4u);
  CHECK(core.reconnectLogic().backoffMs() == 5000u);

  // 模擬連回來：清除 pending 並重設退避
  hal.setAutoReconnectOnRequest(true);
  core.service(13600u);
  CHECK(core.linkUp());
  CHECK(!core.reconnectLogic().pending());
  CHECK(core.reconnectLogic().backoffMs() == 0u);
  CHECK(core.reconnectCount() == 5u);
}

void test_hal_sim_auto_link_cycle() {
  WifiHalSim hal;
  FakeCredStore creds;
  WifiLinkCore core(hal, creds);
  CHECK(core.init());
  hal.setAssociated(true);
  hal.setPeerAvailable(true);
  hal.setAutoLink(3u, 2u);  // 每 3 拍斷線、斷線後 2 拍自動重連
  core.service(0u);
  CHECK(core.linkUp());
  hal.advance();
  hal.advance();
  hal.advance();
  core.service(30u);
  CHECK(!core.linkUp());
  hal.advance();
  hal.advance();
  core.service(50u);
  CHECK(core.linkUp());
}

}  // namespace

int WifiDriverLegacyMain() {
  g_fail = 0;
  struct T {
    const char* name;
    void (*fn)();
  } tests[] = {
      {"sta_loopback", test_sta_loopback},
      {"ready_without_link_never_faults", test_ready_without_link_never_faults},
      {"busy_retry_and_reject", test_busy_retry_and_reject},
      {"direct_busy_drop", test_direct_busy_drop},
      {"disconnect_aborts_tx", test_disconnect_aborts_tx},
      {"overflow", test_overflow},
      {"unsupported_and_empty_hal", test_unsupported_and_empty_hal},
      {"missing_creds", test_missing_creds},
      {"airtime_txdone", test_airtime_txdone},
      {"clamp", test_clamp},
      {"softap_loopback", test_softap_loopback},
      {"learn_peer_from_rx", test_learn_peer_from_rx},
      {"uplink_512b_no_truncation", test_uplink_512b_no_truncation},
      {"static_ip_and_dhcp_config", test_static_ip_and_dhcp_config},
      {"distinct_node_udp_ports", test_distinct_node_udp_ports},
      {"nonblocking_reconnect_backoff", test_nonblocking_reconnect_backoff},
      {"hal_sim_auto_link_cycle", test_hal_sim_auto_link_cycle},
  };
  for (const T& t : tests) {
    const int before = g_fail;
    t.fn();
    std::printf("[%s] %s\n", (g_fail == before) ? "PASS" : "FAIL", t.name);
  }
  std::printf("WifiDriver host: %d failure(s)\n", g_fail);
  return g_fail == 0 ? 0 : 1;
}

#ifdef HOST_TEST_MAIN
int main() { return WifiDriverLegacyMain(); }
#else
#include <gtest/gtest.h>
TEST(Wireless, WifiDriverHostSuite) { ASSERT_EQ(0, WifiDriverLegacyMain()); }
#endif
