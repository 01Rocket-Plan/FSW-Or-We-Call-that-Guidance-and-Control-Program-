// ======================================================================
// \title  WifiDriverSim.cpp
// \brief  WiFi 傳輸 Sim F´ 外殼：每拍 WifiHalSim.advance() → WifiLinkCore.service() → LinkDriverCore.tick()。
// ======================================================================
#include "Components/Wireless/WifiDriverSim/WifiDriverSim.hpp"

#include <cstring>
#include <new>

#include "Components/Wireless/LinkDriverCore/LinkDriverCore.hpp"
#include "Components/Wireless/WifiDriver/WifiCredStore.hpp"
#include "Components/Wireless/WifiDriver/WifiLinkCore.hpp"
#include "Components/Wireless/WifiDriverSim/WifiHalSim.hpp"

namespace Components {

namespace {
RocketTypes::DrvState toFpp(DrvState s) { return static_cast<RocketTypes::DrvState::T>(static_cast<U8>(s)); }

//! 僅供 SIL 模擬用的明顯假憑證（真機由平台從 NVS／外部設定實作 IWifiCredStore）
class SimWifiCredStore final : public IWifiCredStore {
 public:
  bool getSsid(char* buf, std::size_t maxLen) override {
    static const char kFakeSsid[] = "SIM-WIFI-SSID";
    if (buf == nullptr || maxLen < sizeof(kFakeSsid)) return false;
    std::memcpy(buf, kFakeSsid, sizeof(kFakeSsid));
    return true;
  }
  bool getPassword(char* buf, std::size_t maxLen) override {
    static const char kFakePass[] = "sim-wifi-pass-fake";
    if (buf == nullptr || maxLen < sizeof(kFakePass)) return false;
    std::memcpy(buf, kFakePass, sizeof(kFakePass));
    return true;
  }
};
}  // namespace

class WifiDriverSimImpl final : public ILinkSink, public ILinkTxQueue {
 public:
  static constexpr U32 kTxQueueDepth = 4;

  explicit WifiDriverSimImpl(WifiDriverSim& owner)
      : m_owner(owner),
        m_hal(),
        m_creds(),
        m_link(m_hal, m_creds),
        m_core(m_link, *this, *this),
        m_txFrames{},
        m_txLens{},
        m_txRd(0),
        m_txCount(0),
        m_queueDrops(0),
        m_rxBuf{} {
    // 非同步 TX 完成來源：UDP 送出成功才算送完
    m_core.setTxDoneSource(&m_link);
    // SIL 預設視為已連上地面 AP 且對端可用（可由測試 API 或 sim 參數注入斷線）
    m_hal.setAssociated(true);
    m_hal.setPeerAvailable(true);
  }

  void offer(const U8* src, U32 n) {
    if (src == nullptr || n == 0u || n > kWifiMaxFrame || m_txCount >= kTxQueueDepth) {
      ++m_queueDrops;
      return;
    }
    const U32 slot = (m_txRd + m_txCount) % kTxQueueDepth;
    for (U32 i = 0; i < n; ++i) {
      m_txFrames[slot][i] = src[i];
    }
    m_txLens[slot] = n;
    ++m_txCount;
  }

  uint32_t popFrame(uint8_t* buf, uint32_t maxLen) override {
    if (m_link.txPending() || m_txCount == 0u) {
      return 0u;
    }
    const U32 n = m_txLens[m_txRd];
    const U32 slot = m_txRd;
    m_txRd = (m_txRd + 1u) % kTxQueueDepth;
    --m_txCount;
    if (n > maxLen) {
      ++m_queueDrops;
      return 0u;
    }
    for (U32 i = 0; i < n; ++i) {
      buf[i] = m_txFrames[slot][i];
    }
    return n;
  }

  void onStateChange(DrvState from, DrvState to) override {
    if (to == DrvState::FAULT) {
      m_owner.m_faultSince_s = m_owner.nowSeconds();
    }
    m_owner.log_ACTIVITY_HI_RfState(toFpp(from), toFpp(to));
    if (m_owner.isConnected_healthOut_OutputPort(0)) {
      m_owner.healthOut_out(0, toFpp(to));
    }
  }

  void onEvent(LinkEvent ev, uint32_t detail) override {
    if (ev == LinkEvent::FAULT) {
      m_owner.log_WARNING_HI_RfFault(detail);
    }
  }

  void onUplink(const uint8_t* data, uint32_t len) override {
    if (!m_owner.isConnected_dataOut_OutputPort(0) || len == 0u) {
      return;
    }
    const U32 n = (len > sizeof(m_rxBuf)) ? static_cast<U32>(sizeof(m_rxBuf)) : len;
    for (U32 i = 0; i < n; ++i) {
      m_rxBuf[i] = data[i];
    }
    Fw::Buffer b(m_rxBuf, static_cast<Fw::Buffer::SizeType>(n));
    ComCfg::FrameContext ctx;
    m_owner.dataOut_out(0, b, ctx);
  }

  void onComStatus(bool ready) override {
    if (m_owner.isConnected_comStatusOut_OutputPort(0)) {
      Fw::Success s = ready ? Fw::Success::SUCCESS : Fw::Success::FAILURE;
      m_owner.comStatusOut_out(0, s);
    }
  }

  WifiDriverSim& m_owner;
  WifiHalSim m_hal;
  SimWifiCredStore m_creds;
  WifiLinkCore m_link;
  LinkDriverCore m_core;

  U8 m_txFrames[kTxQueueDepth][kWifiMaxFrame];
  U32 m_txLens[kTxQueueDepth];
  U32 m_txRd;
  U32 m_txCount;
  U32 m_queueDrops;

  //! 上行暫存對齊驅動幀上限 512 B（kWifiMaxFrame）
  U8 m_rxBuf[kWifiMaxFrame];
};

static_assert(sizeof(WifiDriverSimImpl) <= WifiDriverSim::kImplBytes, "increase WifiDriverSim::kImplBytes");
static_assert(alignof(WifiDriverSimImpl) <= alignof(std::max_align_t), "alignment mismatch");

WifiDriverSimImpl& WifiDriverSim::impl() { return *reinterpret_cast<WifiDriverSimImpl*>(m_implStorage); }
const WifiDriverSimImpl& WifiDriverSim::impl() const {
  return *reinterpret_cast<const WifiDriverSimImpl*>(m_implStorage);
}

WifiHalSim& WifiDriverSim::hal() { return impl().m_hal; }
const WifiHalSim& WifiDriverSim::hal() const { return impl().m_hal; }

WifiDriverSim::WifiDriverSim(const char* compName)
    : WifiDriverSimComponentBase(compName),
      m_implStorage{},
      m_started(false),
      m_paramsLoaded(false),
      m_lastLinkUp(false),
      m_tlmDiv(0),
      m_restartCount(0),
      m_faultSince_s(0.0),
      m_faultRetry_s(5.0),
      m_defaultStaticIp(0xC0A8040Bu),
      m_defaultLocalPort(4211u),
      m_defaultPeerPort(4211u),
      m_defaultPeerIp(0xC0A80401u),
      m_defaultSubnetMask(0xFFFFFF00u),
      m_defaultGatewayIp(0xC0A80401u) {
  new (m_implStorage) WifiDriverSimImpl(*this);
}

void WifiDriverSim::setNodeDefaults(U32 staticIp, U16 localPort, U16 peerPort, U32 peerIp, U32 subnetMask,
                                    U32 gatewayIp) {
  m_defaultStaticIp = staticIp;
  m_defaultLocalPort = localPort;
  m_defaultPeerPort = peerPort;
  m_defaultPeerIp = peerIp;
  m_defaultSubnetMask = subnetMask;
  m_defaultGatewayIp = gatewayIp;
}

U32 WifiDriverSim::sentFrames() const { return impl().m_core.sentFrames(); }
U32 WifiDriverSim::txDroppedCount() const { return impl().m_core.txDroppedCount() + impl().m_queueDrops; }
bool WifiDriverSim::linkUp() const { return impl().m_link.linkUp(); }
U32 WifiDriverSim::staticIp() const { return impl().m_link.config().staticIp; }
U16 WifiDriverSim::localPort() const { return impl().m_link.config().localPort; }
U16 WifiDriverSim::peerPort() const { return impl().m_link.config().peerPort; }

WifiDriverSim::~WifiDriverSim() { impl().~WifiDriverSimImpl(); }

F64 WifiDriverSim::nowSeconds() {
  const Fw::Time now = this->getTime();
  return static_cast<F64>(now.getSeconds()) + static_cast<F64>(now.getUSeconds()) * 1e-6;
}

void WifiDriverSim::parameterUpdated(FwPrmIdType) {
  if (m_paramsLoaded) {
    loadParams();
  }
}

void WifiDriverSim::parametersLoaded() {
  m_paramsLoaded = true;
  loadParams();
}

void WifiDriverSim::loadParams() {
  Fw::ParamValid v;
  WifiDriverSimImpl& im = impl();
  WifiRadioConfig c;
  c.hwModel = WifiHwKind::ESP32_INTERNAL_WIFI;
  c.mode = WifiHalMode::STA;
  const U16 lp = this->paramGet_localPort(v);
  c.localPort = (v == Fw::ParamValid::VALID) ? lp : m_defaultLocalPort;
  const U32 pip = this->paramGet_peerIp(v);
  c.peerIp = (v == Fw::ParamValid::VALID) ? pip : m_defaultPeerIp;
  const U16 pp = this->paramGet_peerPort(v);
  c.peerPort = (v == Fw::ParamValid::VALID) ? pp : m_defaultPeerPort;
  const U32 sip = this->paramGet_staticIp(v);
  c.staticIp = (v == Fw::ParamValid::VALID) ? sip : m_defaultStaticIp;
  const U32 mask = this->paramGet_subnetMask(v);
  c.subnetMask = (v == Fw::ParamValid::VALID) ? mask : m_defaultSubnetMask;
  const U32 gw = this->paramGet_gatewayIp(v);
  c.gatewayIp = (v == Fw::ParamValid::VALID) ? gw : m_defaultGatewayIp;
  im.m_link.configure(c);

  WifiReconnectConfig rc;
  rc.initialBackoff_ms = this->paramGet_reconnectInitMs(v);
  rc.maxBackoff_ms = this->paramGet_reconnectMaxMs(v);
  im.m_link.configureReconnect(rc);

  LinkParams p;
  p.txTimeout_s = this->paramGet_txTimeout_s(v);
  p.initDeadline_s = this->paramGet_initDeadline_s(v);
  p.selftestDeadline_s = this->paramGet_selftestDeadline_s(v);
  p.readyDeadline_s = this->paramGet_readyDeadline_s(v);
  p.txTimeoutLimit = this->paramGet_txTimeoutLimit(v);
  im.m_core.configure(p);

  const U32 slots = this->paramGet_simTxSlotsPerTick(v);
  im.m_hal.setSendSlotsPerTick(static_cast<int>(slots));
  im.m_hal.setAutoLink(this->paramGet_simLinkDropEveryTicks(v), this->paramGet_simReconnectAfterTicks(v));
  m_faultRetry_s = this->paramGet_faultRetry_s(v);
}

void WifiDriverSim::run_handler(FwIndexType, U32) {
  WifiDriverSimImpl& im = impl();
  const F64 now = nowSeconds();
  const uint64_t now_ms = (now > 0.0) ? static_cast<uint64_t>(now * 1000.0) : 0u;
  if (!m_started) {
    if (!m_paramsLoaded) {
      loadParams();  // prmDb 沒接（SIL）→ 用 FPP 預設值
    }
    m_started = true;
    im.m_core.start();
  }
  im.m_hal.advance();
  im.m_link.service(now_ms);
  const bool up = im.m_link.linkUp();
  if (up != m_lastLinkUp) {
    m_lastLinkUp = up;
    if (up) {
      this->log_ACTIVITY_LO_WifiLinkUp();
    } else {
      this->log_WARNING_LO_WifiLinkDown(im.m_link.linkDownCount());
    }
  }
  im.m_core.tick(now);

  if (im.m_core.state() == DrvState::FAULT && m_faultRetry_s > 0.0 && (now - m_faultSince_s) >= m_faultRetry_s) {
    ++m_restartCount;
    this->log_ACTIVITY_HI_WifiRestart(m_restartCount);
    im.m_core.start();
  }

  if (++m_tlmDiv >= kTlmEveryTicks) {
    m_tlmDiv = 0;
    writeTlm();
  }
}

void WifiDriverSim::dataIn_handler(FwIndexType, Fw::Buffer& data, const ComCfg::FrameContext&) {
  impl().offer(data.getData(), static_cast<U32>(data.getSize()));
}

void WifiDriverSim::writeTlm() {
  const WifiDriverSimImpl& im = impl();
  this->tlmWrite_State(toFpp(im.m_core.state()));
  this->tlmWrite_TxDroppedCount(im.m_core.txDroppedCount() + im.m_queueDrops);
  this->tlmWrite_SentFrames(im.m_core.sentFrames());
  this->tlmWrite_LinkUp(im.m_link.linkUp());
  this->tlmWrite_LinkDownCount(im.m_link.linkDownCount());
  this->tlmWrite_ReconnectCount(im.m_link.reconnectCount());
}

}  // namespace Components
