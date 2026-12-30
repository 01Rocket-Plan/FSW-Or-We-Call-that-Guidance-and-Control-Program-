// LinkDriverCoreHostTest：載體中性鏈路驅動共用核心單元測試
#include "Components/Wireless/LinkDriverCore/LinkDriverCore.hpp"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace Components;

namespace {

class MockLinkBus final : public ILinkBus, public ILinkTxDoneSource {
 public:
  bool init() override { return initOk; }
  bool selftestLoopback() override { return selftestOk; }
  bool ready() override { return busReady; }

  int32_t writeFrame(const uint8_t* data, uint32_t len) override {
    if (!writeOk || len == 0) return 0;
    writtenFrames.emplace_back(data, data + len);
    return static_cast<int32_t>(len);
  }

  int32_t readBytes(uint8_t* data, uint32_t maxLen) override {
    if (uplinkQueue.empty()) return 0;
    const std::vector<uint8_t> pkt = uplinkQueue.front();
    uplinkQueue.erase(uplinkQueue.begin());
    const uint32_t n = (pkt.size() > maxLen) ? maxLen : static_cast<uint32_t>(pkt.size());
    std::memcpy(data, pkt.data(), n);
    return static_cast<int32_t>(n);
  }

  bool takeTxDone() override {
    if (!txDoneFlag) return false;
    txDoneFlag = false;
    return true;
  }

  bool takeTxAborted() override {
    if (!txAbortedFlag) return false;
    txAbortedFlag = false;
    return true;
  }

  void abortTx() override { ++abortCount; }

  bool initOk = true;
  bool selftestOk = true;
  bool busReady = true;
  bool writeOk = true;
  bool txDoneFlag = false;
  bool txAbortedFlag = false;
  uint32_t abortCount = 0;
  std::vector<std::vector<uint8_t>> writtenFrames;
  std::vector<std::vector<uint8_t>> uplinkQueue;
};

class TestSink final : public ILinkSink {
 public:
  void onStateChange(DrvState, DrvState to) override { stateChanges.push_back(to); }
  void onEvent(LinkEvent ev, uint32_t detail) override {
    events.push_back(ev);
    details.push_back(detail);
  }
  void onUplink(const uint8_t* data, uint32_t len) override {
    uplinks.emplace_back(data, data + len);
  }
  void onComStatus(bool ready) override { lastComReady = ready; }

  bool hasEvent(LinkEvent e) const {
    for (LinkEvent x : events) {
      if (x == e) return true;
    }
    return false;
  }

  std::vector<DrvState> stateChanges;
  std::vector<LinkEvent> events;
  std::vector<uint32_t> details;
  std::vector<std::vector<uint8_t>> uplinks;
  bool lastComReady = false;
};

class TestTxQueue final : public ILinkTxQueue {
 public:
  uint32_t popFrame(uint8_t* buf, uint32_t maxLen) override {
    if (frames.empty()) return 0;
    const auto f = frames.front();
    frames.erase(frames.begin());
    if (f.size() > maxLen) return 0;
    std::memcpy(buf, f.data(), f.size());
    return static_cast<uint32_t>(f.size());
  }
  void push(const std::vector<uint8_t>& f) { frames.push_back(f); }
  std::vector<std::vector<uint8_t>> frames;
};

void advanceToReady(LinkDriverCore& drv, double& t) {
  for (int i = 0; i < 10; ++i) {
    drv.tick(t);
    t += 0.001;
    if (drv.state() == DrvState::READY) return;
  }
}

void test_handshake_and_phase_timeout() {
  MockLinkBus bus;
  TestSink sink;
  TestTxQueue txq;
  LinkDriverCore drv(bus, sink, txq);
  drv.configure(LinkParams{});
  drv.start();
  double t = 0.0;
  advanceToReady(drv, t);
  assert(drv.state() == DrvState::READY);
  assert(sink.hasEvent(LinkEvent::INIT_OK));
  assert(sink.hasEvent(LinkEvent::SELFTEST_OK));
  assert(sink.hasEvent(LinkEvent::READY));
  assert(sink.lastComReady);

  // ready() 持續為 false 超過 readyDeadline_s → PHASE_TIMEOUT + FAULT
  bus.busReady = false;
  LinkParams p2;
  p2.readyDeadline_s = 0.01;
  LinkDriverCore drv2(bus, sink, txq);
  drv2.configure(p2);
  drv2.start();
  double t2 = 0.0;
  for (int i = 0; i < 30; ++i) {
    drv2.tick(t2);
    t2 += 0.001;
  }
  assert(drv2.state() == DrvState::FAULT);
  assert(sink.hasEvent(LinkEvent::PHASE_TIMEOUT));
}

void test_selftest_fail() {
  MockLinkBus bus;
  bus.selftestOk = false;
  TestSink sink;
  TestTxQueue txq;
  LinkDriverCore drv(bus, sink, txq);
  drv.start();
  double t = 0.0;
  for (int i = 0; i < 10; ++i) {
    drv.tick(t);
    t += 0.001;
  }
  assert(drv.state() == DrvState::FAULT);
  assert(sink.hasEvent(LinkEvent::SELFTEST_FAIL));
}

void test_init_fail_and_deadline() {
  // init() 回傳 false → FAULT
  {
    MockLinkBus bus;
    bus.initOk = false;
    TestSink sink;
    TestTxQueue txq;
    LinkDriverCore drv(bus, sink, txq);
    drv.start();
    drv.tick(0.0);
    assert(drv.state() == DrvState::FAULT);
    assert(sink.hasEvent(LinkEvent::FAULT));
  }
  // selftestDeadline_s 逾時 → PHASE_TIMEOUT + FAULT
  {
    MockLinkBus bus;
    bus.selftestOk = false;
    TestSink sink;
    TestTxQueue txq;
    LinkDriverCore drv(bus, sink, txq);
    LinkParams p;
    p.selftestDeadline_s = 0.01;
    drv.configure(p);
    drv.start();
    drv.tick(0.0);   // INIT -> SELFTEST (stateEnter=0.0)
    drv.tick(0.05);  // 超過 selftestDeadline_s
    assert(drv.state() == DrvState::FAULT);
    assert(sink.hasEvent(LinkEvent::PHASE_TIMEOUT));
  }
}

void test_tx_timeout_and_abort_callback() {
  MockLinkBus bus;
  TestSink sink;
  TestTxQueue txq;
  LinkDriverCore drv(bus, sink, txq);
  drv.setTxDoneSource(&bus);
  LinkParams p;
  p.txTimeout_s = 0.05;
  p.txTimeoutLimit = 10;
  drv.configure(p);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, t);

  txq.push({0x01, 0x02, 0x03, 0x04});
  drv.tick(t);  // writeFrame
  assert(drv.txInFlight());
  assert(!sink.lastComReady);

  t += 0.02;  // 尚未逾時
  drv.tick(t);
  assert(drv.txInFlight());
  assert(drv.txTimeoutCount() == 0u);

  t += 0.05;  // 超過 txTimeout_s
  drv.tick(t);
  assert(!drv.txInFlight());
  assert(drv.txTimeoutCount() == 1u);
  assert(drv.txDroppedCount() == 1u);
  assert(bus.abortCount == 1u);
  assert(sink.hasEvent(LinkEvent::TX_TIMEOUT));
  assert(sink.lastComReady);
}

void test_consec_tx_timeout_fault() {
  MockLinkBus bus;
  TestSink sink;
  TestTxQueue txq;
  LinkDriverCore drv(bus, sink, txq);
  drv.setTxDoneSource(&bus);
  LinkParams p;
  p.txTimeout_s = 0.01;
  p.txTimeoutLimit = 3;
  drv.configure(p);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, t);

  for (int i = 0; i < 3; ++i) {
    txq.push({0xAA});
    drv.tick(t);
    t += 0.05;
    drv.tick(t);
    t += 0.001;
  }
  assert(drv.state() == DrvState::FAULT);
  assert(drv.consecutiveTxTimeouts() == 3u);
  assert(bus.abortCount == 3u);
}

void test_tx_aborted_by_transport() {
  MockLinkBus bus;
  TestSink sink;
  TestTxQueue txq;
  LinkDriverCore drv(bus, sink, txq);
  drv.setTxDoneSource(&bus);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, t);

  txq.push({0xDE, 0xAD});
  drv.tick(t);
  assert(drv.txInFlight());

  bus.txAbortedFlag = true;
  t += 0.001;
  drv.tick(t);
  assert(!drv.txInFlight());
  assert(drv.txDroppedCount() == 1u);
  assert(drv.txTimeoutCount() == 0u);
  assert(drv.consecutiveTxTimeouts() == 0u);
  assert(sink.hasEvent(LinkEvent::TX_FAIL));
}

void test_interface_and_uplink_512b() {
  MockLinkBus bus;
  TestSink sink;
  TestTxQueue txq;
  ILinkBus& busRef = bus;
  ILinkSink& sinkRef = sink;
  ILinkTxQueue& txqRef = txq;
  LinkDriverCore drv(busRef, sinkRef, txqRef);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, t);

  std::vector<uint8_t> big(400u, 0x5Au);
  bus.uplinkQueue.push_back(big);
  drv.tick(t);
  assert(sink.uplinks.size() == 1u);
  assert(sink.uplinks[0].size() == 400u);
  assert(sink.uplinks[0][0] == 0x5Au && sink.uplinks[0][399] == 0x5Au);
}

void test_sent_frames_async_and_sync() {
  // 非同步完成（接 ILinkTxDoneSource）
  {
    MockLinkBus bus;
    TestSink sink;
    TestTxQueue txq;
    LinkDriverCore drv(bus, sink, txq);
    drv.setTxDoneSource(&bus);
    drv.start();
    double t = 0.0;
    advanceToReady(drv, t);

    for (uint32_t i = 0; i < 5; ++i) {
      txq.push({0x10, static_cast<uint8_t>(i)});
      drv.tick(t);
      t += 0.001;
      bus.txDoneFlag = true;
      drv.tick(t);
      t += 0.001;
    }
    assert(drv.sentFrames() == 5u);
    assert(bus.writtenFrames.size() == 5u);
  }
  // 同步完成（不接 ILinkTxDoneSource）
  {
    MockLinkBus bus;
    TestSink sink;
    TestTxQueue txq;
    LinkDriverCore drv(bus, sink, txq);
    drv.start();
    double t = 0.0;
    advanceToReady(drv, t);

    for (uint32_t i = 0; i < 3; ++i) {
      txq.push({0x20, static_cast<uint8_t>(i)});
      drv.tick(t);
      t += 0.001;
      drv.tick(t);  // 下一拍視為完成
      t += 0.001;
    }
    assert(drv.sentFrames() == 3u);
    assert(bus.writtenFrames.size() == 3u);
  }
}

void test_invalid_params_fault() {
  MockLinkBus bus;
  TestSink sink;
  TestTxQueue txq;
  LinkDriverCore drv(bus, sink, txq);
  LinkParams bad;
  bad.txTimeoutLimit = 0;
  drv.configure(bad);
  drv.start();
  assert(drv.state() == DrvState::FAULT);
  assert(!sink.details.empty() && sink.details[0] == 5u);

  LinkParams bad2;
  bad2.txTimeout_s = -1.0;
  assert(!linkParamsValid(bad2));
}

int LinkDriverCoreLegacyMain() {
  test_handshake_and_phase_timeout();
  test_selftest_fail();
  test_init_fail_and_deadline();
  test_tx_timeout_and_abort_callback();
  test_consec_tx_timeout_fault();
  test_tx_aborted_by_transport();
  test_interface_and_uplink_512b();
  test_sent_frames_async_and_sync();
  test_invalid_params_fault();
  std::printf("LinkDriverCoreHostTest: all 9 tests passed\n");
  return 0;
}

}  // namespace

#ifdef HOST_TEST_MAIN
int main() { return LinkDriverCoreLegacyMain(); }
#else
#include <gtest/gtest.h>
TEST(Wireless, LinkDriverCoreHostSuite) { ASSERT_EQ(0, LinkDriverCoreLegacyMain()); }
#endif
