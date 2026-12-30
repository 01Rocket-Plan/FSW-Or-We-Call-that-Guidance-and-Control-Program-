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
  void onUplink(const uint8_t* d, uint32_t n) override {
    uplink.insert(uplink.end(), d, d + n);
    uplinkFrames.emplace_back(d, d + n);
  }
  void onComStatus(bool r) override { comReady = r; }
  bool has(RfEvent e) const {
    for (RfEvent x : events)
      if (x == e) return true;
    return false;
  }
  std::vector<DrvState> states;
  std::vector<RfEvent> events;
  std::vector<uint8_t> uplink;
  std::vector<std::vector<uint8_t>> uplinkFrames;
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
  // 四個 STA 客戶端各有獨立地面 UDP 埠（DsMcu 4211 / UsMcu 4212 / DsCam 4213 / UsCam 4214）
  const uint16_t ports[4] = {4211u, 4212u, 4213u, 4214u};
  const uint32_t ips[4] = {0xC0A8040Bu, 0xC0A8040Cu, 0xC0A8040Du, 0xC0A8040Eu};
  WifiHalSim hals[4];
  FakeCredStore creds;
  for (int i = 0; i < 4; ++i) {
    WifiRadioConfig c;
    c.staticIp = ips[i];
    c.subnetMask = 0xFFFFFF00u;
    c.gatewayIp = 0xC0A80401u;
    c.peerIp = 0xC0A80401u;
    c.localPort = ports[i];
    c.peerPort = ports[i];
    WifiLinkCore core(hals[i], creds);
    CHECK(core.configure(c));
    CHECK(core.init());
    CHECK(hals[i].lastConfig().staticIp == ips[i]);
    CHECK(hals[i].lastConfig().localPort == ports[i]);
    CHECK(hals[i].lastConfig().peerPort == ports[i]);
  }
  for (int i = 0; i < 4; ++i) {
    CHECK(hals[i].lastConfig().staticIp != 0xC0A80401u);  // 不與地面 AP 重複
    for (int j = i + 1; j < 4; ++j) {
      CHECK(hals[i].lastConfig().peerPort != hals[j].lastConfig().peerPort);
      CHECK(hals[i].lastConfig().localPort != hals[j].lastConfig().localPort);
      CHECK(hals[i].lastConfig().staticIp != hals[j].lastConfig().staticIp);
    }
  }
}

void test_uscam_static_ip_and_port() {
  // 第四個節點 UsCam：192.168.4.14/24，閘道與地面 AP 192.168.4.1，UDP 4214
  const uint32_t usCamIp = (192u << 24) | (168u << 16) | (4u << 8) | 14u;
  CHECK(usCamIp == 0xC0A8040Eu);
  CHECK(isValidStaticIpConfig(usCamIp, 0xFFFFFF00u, 0xC0A80401u));
  CHECK(isValidStaticIpConfig(usCamIp, 0xFFFFFF00u, 0u));
  CHECK(!isValidStaticIpConfig(usCamIp, 0u, 0xC0A80401u));             // 零遮罩
  CHECK(!isValidStaticIpConfig(usCamIp, 0xFF00FF00u, 0xC0A80401u));    // 非連續遮罩
  CHECK(!isValidStaticIpConfig(usCamIp, 0xFFFFFF00u, usCamIp));        // staticIp == gatewayIp
  CHECK(!isValidStaticIpConfig(usCamIp, 0xFFFFFF00u, 0xC0A80501u));    // 閘道不同子網

  WifiHalSim hal;
  FakeCredStore creds;
  WifiLinkCore core(hal, creds);
  WifiRadioConfig c;
  c.mode = WifiHalMode::STA;
  c.staticIp = usCamIp;
  c.subnetMask = 0xFFFFFF00u;
  c.gatewayIp = 0xC0A80401u;
  c.peerIp = 0xC0A80401u;
  c.localPort = 4214u;
  c.peerPort = 4214u;
  CHECK(core.configure(c));

  WifiRadioConfig bad = c;
  bad.gatewayIp = 0xC0A80501u;
  CHECK(!core.configure(bad));
  CHECK(core.config().staticIp == usCamIp);
  CHECK(core.config().gatewayIp == 0xC0A80401u);
  CHECK(core.config().peerPort == 4214u);

  CHECK(core.init());
  CHECK(hal.lastConfig().staticIp == 0xC0A8040Eu);
  CHECK(hal.lastConfig().subnetMask == 0xFFFFFF00u);
  CHECK(hal.lastConfig().gatewayIp == 0xC0A80401u);
  CHECK(hal.lastConfig().peerIp == 0xC0A80401u);
  CHECK(hal.lastConfig().localPort == 4214u);
  CHECK(hal.lastConfig().peerPort == 4214u);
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


void test_rx_datagram_boundary_and_ring_overflow() {
  // 紅隊測試 1：連灌 3 包小資料報，stepRx() → onUplink() 必須逐包交付，不可黏包
  {
    Rig r;
    r.hal.setAssociated(true);
    r.hal.setPeerAvailable(true);
    r.drv.start();
    r.step(3);
    CHECK(r.drv.state() == DrvState::READY);

    const std::vector<uint8_t> d1 = {0x11u, 0x22u, 0x33u};
    const std::vector<uint8_t> d2 = {0xAAu, 0xBBu, 0xCCu, 0xDDu, 0xEEu};
    const std::vector<uint8_t> d3 = {0x42u};
    r.sink.uplink.clear();
    r.sink.uplinkFrames.clear();
    r.hal.injectRx(d1.data(), static_cast<uint32_t>(d1.size()));
    r.hal.injectRx(d2.data(), static_cast<uint32_t>(d2.size()));
    r.hal.injectRx(d3.data(), static_cast<uint32_t>(d3.size()));

    // 第 1 拍：pollRx 把 3 包各自進 3 個槽，stepRx 只能彈出第 1 包 d1
    r.step(1);
    CHECK(r.sink.uplinkFrames.size() == 1u);
    CHECK(r.sink.uplinkFrames[0] == d1);

    // 第 2 拍：彈出第 2 包 d2
    r.step(1);
    CHECK(r.sink.uplinkFrames.size() == 2u);
    CHECK(r.sink.uplinkFrames[1] == d2);

    // 第 3 拍：彈出第 3 包 d3
    r.step(1);
    CHECK(r.sink.uplinkFrames.size() == 3u);
    CHECK(r.sink.uplinkFrames[2] == d3);

    // 第 4 拍：槽空，無多餘資料
    r.step(1);
    CHECK(r.sink.uplinkFrames.size() == 3u);
  }

  // 紅隊測試 2：RX 槽環溢位（灌入 kRxSlotCount + 2 包）→ 超出部分整包丟棄並計數，前面排隊的完整無損
  {
    WifiHalSim hal;
    FakeCredStore creds;
    WifiLinkCore core(hal, creds);
    CHECK(core.init());
    hal.setAssociated(true);
    hal.setPeerAvailable(true);
    core.service();

    const uint32_t total = WifiLinkCore::kRxSlotCount + 2u;
    std::vector<std::vector<uint8_t>> sent;
    for (uint32_t i = 0; i < total; ++i) {
      std::vector<uint8_t> pkt = pattern(10u + i, static_cast<uint8_t>(i + 1u));
      sent.push_back(pkt);
      hal.injectRx(pkt.data(), static_cast<uint32_t>(pkt.size()));
    }
    core.service();
    CHECK(core.rxQueuedFrames() == WifiLinkCore::kRxSlotCount);
    CHECK(core.rxOverflowDrops() == 2u);

    uint8_t out[kWifiMaxFrame];
    for (uint32_t i = 0; i < WifiLinkCore::kRxSlotCount; ++i) {
      const int32_t n = core.readBytes(out, sizeof(out));
      CHECK(n == static_cast<int32_t>(sent[i].size()));
      CHECK(std::memcmp(out, sent[i].data(), sent[i].size()) == 0);
    }
    CHECK(core.readBytes(out, sizeof(out)) == 0);

    // 呼叫端緩衝小於該包長度：安全丟棄該包並計數，不破壞下一包
    const std::vector<uint8_t> big = pattern(40u, 5u);
    const std::vector<uint8_t> small = pattern(8u, 9u);
    hal.injectRx(big.data(), static_cast<uint32_t>(big.size()));
    hal.injectRx(small.data(), static_cast<uint32_t>(small.size()));
    core.service();
    const uint32_t dropsBefore = core.rxOverflowDrops();
    uint8_t tinyBuf[16];
    CHECK(core.readBytes(tinyBuf, sizeof(tinyBuf)) == 0);
    CHECK(core.rxOverflowDrops() == dropsBefore + 1u);
    const int32_t nSmall = core.readBytes(tinyBuf, sizeof(tinyBuf));
    CHECK(nSmall == static_cast<int32_t>(small.size()));
    CHECK(std::memcmp(tinyBuf, small.data(), small.size()) == 0);
  }
}

void test_reconnect_failure_does_not_advance_backoff() {
  WifiHalSim hal;
  FakeCredStore creds;
  WifiLinkCore core(hal, creds);
  WifiRadioConfig c;
  c.mode = WifiHalMode::STA;
  CHECK(core.configure(c));

  WifiReconnectConfig rc;
  rc.initialBackoff_ms = 500u;
  rc.maxBackoff_ms = 5000u;
  core.configureReconnect(rc);

  CHECK(core.init());
  hal.setPeerAvailable(true);
  hal.setAssociated(true);
  core.service(1000u);
  CHECK(core.linkUp());

  // 斷線且 HAL 的 requestReconnect() 回傳 false：ReconnectCount 不遞增、退避不推進
  hal.setAssociated(false);
  hal.setReconnectOk(false);
  core.service(1100u);  // 排程 1600 ms
  CHECK(core.reconnectLogic().backoffMs() == 500u);

  core.service(1600u);
  CHECK(core.reconnectCount() == 0u);
  CHECK(hal.reconnectRequests() == 0u);
  CHECK(core.reconnectLogic().backoffMs() == 500u);

  core.service(2500u);
  CHECK(core.reconnectCount() == 0u);
  CHECK(core.reconnectLogic().backoffMs() == 500u);

  // HAL 恢復接受重連（回傳 true）：ReconnectCount 遞增為 1、退避推進至 1000 ms
  hal.setReconnectOk(true);
  core.service(2600u);
  CHECK(core.reconnectCount() == 1u);
  CHECK(hal.reconnectRequests() == 1u);
  CHECK(core.reconnectLogic().backoffMs() == 1000u);
}

void test_static_ip_validation() {
  // 合法案例
  CHECK(isValidStaticIpConfig(0u, 0u, 0u));                                          // DHCP
  CHECK(isValidStaticIpConfig(0xC0A8040Bu, 0xFFFFFF00u, 0xC0A80401u));               // 192.168.4.11/24 gw .1
  CHECK(isValidStaticIpConfig(0xC0A8040Cu, 0xFFFFFF00u, 0xC0A80401u));               // 192.168.4.12/24 UsMcu
  CHECK(isValidStaticIpConfig(0xC0A8040Du, 0xFFFFFF00u, 0xC0A80401u));               // 192.168.4.13/24 DsCam
  CHECK(isValidStaticIpConfig(0xC0A8040Eu, 0xFFFFFF00u, 0xC0A80401u));               // 192.168.4.14/24 UsCam
  CHECK(isValidStaticIpConfig(0xC0A8040Bu, 0xFFFFFF00u, 0u));                        // 合法靜態 IP、不設閘道

  // 不合法案例
  CHECK(!isValidStaticIpConfig(0xC0A8040Bu, 0u, 0xC0A80401u));                       // 零遮罩
  CHECK(!isValidStaticIpConfig(0xC0A8040Bu, 0xFF00FF00u, 0xC0A80401u));              // 非連續遮罩
  CHECK(!isValidStaticIpConfig(0xC0A8040Bu, 0xFFFFFFFFu, 0u));                       // /32
  CHECK(!isValidStaticIpConfig(0xC0A8040Bu, 0xFFFFFFFEu, 0u));                       // /31
  CHECK(!isValidStaticIpConfig(0xC0A80400u, 0xFFFFFF00u, 0xC0A80401u));              // 網段位址 .0
  CHECK(!isValidStaticIpConfig(0xC0A804FFu, 0xFFFFFF00u, 0xC0A80401u));              // 廣播位址 .255
  CHECK(!isValidStaticIpConfig(0xC0A80401u, 0xFFFFFF00u, 0xC0A80401u));              // staticIp == gatewayIp
  CHECK(!isValidStaticIpConfig(0xC0A8040Bu, 0xFFFFFF00u, 0xC0A80501u));              // 閘道不同子網
  CHECK(!isValidStaticIpConfig(0xC0A8040Bu, 0xFFFFFF00u, 0xC0A80400u));              // 閘道為網段位址
  CHECK(!isValidStaticIpConfig(0xC0A8040Bu, 0xFFFFFF00u, 0xC0A804FFu));              // 閘道為廣播位址

  // configure() 拒絕不合法靜態 IP，且保留原本安全設定
  WifiHalSim hal;
  FakeCredStore creds;
  WifiLinkCore core(hal, creds);
  WifiRadioConfig good;
  good.staticIp = 0xC0A8040Bu;
  good.subnetMask = 0xFFFFFF00u;
  good.gatewayIp = 0xC0A80401u;
  CHECK(core.configure(good));

  WifiRadioConfig bad = good;
  bad.gatewayIp = 0xC0A80501u;  // 跨子網閘道
  CHECK(!core.configure(bad));
  CHECK(core.config().staticIp == 0xC0A8040Bu);
  CHECK(core.config().gatewayIp == 0xC0A80401u);

  // 空密碼（Open WiFi）仍被拒絕
  class OpenWifiCredStore final : public IWifiCredStore {
   public:
    bool getSsid(char* buf, std::size_t maxLen) override {
      if (buf == nullptr || maxLen < 5u) return false;
      std::strcpy(buf, "OPEN");
      return true;
    }
    bool getPassword(char* buf, std::size_t maxLen) override {
      if (buf == nullptr || maxLen == 0u) return false;
      buf[0] = '\0';
      return true;
    }
  } openCreds;
  WifiLinkCore openCore(hal, openCreds);
  CHECK(!openCore.init());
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
      {"rx_datagram_boundary_and_ring_overflow", test_rx_datagram_boundary_and_ring_overflow},
      {"reconnect_failure_does_not_advance_backoff", test_reconnect_failure_does_not_advance_backoff},
      {"static_ip_validation", test_static_ip_validation},
      {"uscam_static_ip_and_port", test_uscam_static_ip_and_port},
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
