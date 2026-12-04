// RfDriverHostTest：§12.1 測試條件
#include "Components/Wireless/RfDriver/RfDriverCore.hpp"
#include "Components/Wireless/RfDriverSim/RfDriverSimDevice.hpp"
#include <cassert>
#include <cstdio>
#include <vector>

using namespace Components;

namespace {

class TestSink : public IRfSink {
 public:
  void onStateChange(DrvState, DrvState to) override { stateChanges.push_back((int)to); }
  void onEvent(RfEvent ev, uint32_t) override { events.push_back((int)ev); }
  void onUplink(const uint8_t*, uint32_t len) override { uplinkLen += len; }
  void onComStatus(bool ready) override { lastComReady = ready; }
  std::vector<int> stateChanges;
  std::vector<int> events;
  uint32_t uplinkLen = 0;
  bool lastComReady = false;
};

class TestTxQueue : public IRfTxQueue {
 public:
  uint32_t popFrame(uint8_t* buf, uint32_t maxLen) override {
    if (frames.empty()) return 0;
    auto f = frames.front();
    frames.erase(frames.begin());
    if (f.size() > maxLen) return 0;
    for (size_t i = 0; i < f.size(); ++i) buf[i] = f[i];
    return (uint32_t)f.size();
  }
  void push(const std::vector<uint8_t>& f) { frames.push_back(f); }
  void clear() { frames.clear(); }
  bool empty() const { return frames.empty(); }
  std::vector<std::vector<uint8_t>> frames;
};

bool hasEvent(const std::vector<int>& v, RfEvent e) {
  for (int x : v) if (x == (int)e) return true;
  return false;
}

int countEvent(const std::vector<int>& v, RfEvent e) {
  int n = 0;
  for (int x : v) if (x == (int)e) ++n;
  return n;
}

void advanceToReady(RfDriverCore& drv, RfDriverSimDevice& bus, double& t) {
  for (int i = 0; i < 20; ++i) {
    bus.advance();
    drv.tick(t);
    t += 0.001;
    if (drv.state() == DrvState::READY) return;
  }
}

void test_handshake_and_phase_timeout() {
  RfDriverSimDevice bus;
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  drv.configure(RfParams{});
  drv.start();
  double t = 0.0;
  advanceToReady(drv, bus, t);
  assert(drv.state() == DrvState::READY);
  assert(hasEvent(sink.events, RfEvent::READY));

  // NOT_READY past readyDeadline → FAULT
  RfDriverSimDevice bus2;
  bus2.setFault(RfSimFault::NOT_READY);
  TestSink sink2;
  TestTxQueue txq2;
  RfDriverCore drv2(bus2, sink2, txq2);
  RfParams p2;
  p2.readyDeadline_s = 0.01;
  drv2.configure(p2);
  drv2.start();
  double t2 = 0.0;
  for (int i = 0; i < 40; ++i) {
    bus2.advance();
    drv2.tick(t2);
    t2 += 0.001;
  }
  assert(drv2.state() == DrvState::FAULT);
  assert(hasEvent(sink2.events, RfEvent::PHASE_TIMEOUT));
}

void test_selftest_ok() {
  RfDriverSimDevice bus;
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, bus, t);
  assert(hasEvent(sink.events, RfEvent::SELFTEST_OK));
  assert(hasEvent(sink.events, RfEvent::INIT_OK));
}

void test_selftest_fail() {
  RfDriverSimDevice bus;
  bus.setFault(RfSimFault::SELFTEST_FAIL);
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  drv.start();
  double t = 0.0;
  for (int i = 0; i < 10; ++i) {
    bus.advance();
    drv.tick(t);
    t += 0.001;
  }
  assert(drv.state() == DrvState::FAULT);
  assert(hasEvent(sink.events, RfEvent::SELFTEST_FAIL));
}

void test_tx_timeout() {
  RfDriverSimDevice bus;
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  RfParams p;
  p.txTimeout_s = 0.002;
  p.txTimeoutLimit = 100;  // don't FAULT yet
  drv.configure(p);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, bus, t);
  txq.push({0x01, 0x02, 0x03, 0x04});
  bus.advance();
  drv.tick(t);  // start TX（4 B 預設參數 = 30.976 ms → 佔 4 tick）
  // 只過 1 tick、時間卻跳過「空中時間 + txTimeout_s」→ 逾時（issue #60：逾時從空中時間之後算）
  t += 1.0;
  bus.advance();
  drv.tick(t);
  assert(drv.txTimeoutCount() >= 1);
  assert(hasEvent(sink.events, RfEvent::TX_TIMEOUT));
}

void test_consec_tx_timeout_fault() {
  RfDriverSimDevice bus;
  // sim 一個 tick 設成 1 s：每包在 sim 只佔 1 tick，下一包前就空出來（不會撞佔線）。
  // Core 用預設 10 ms tick（1 B = 25.856 ms → 3 tick）：只過 1 tick 但時間跳 1 s → 逾時
  bus.setTickPeriodUs(1000000);
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  RfParams p;
  p.txTimeout_s = 0.001;
  p.txTimeoutLimit = 3;
  drv.configure(p);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, bus, t);
  for (int i = 0; i < 3; ++i) {
    txq.push({0xAA});
    bus.advance();
    drv.tick(t);
    t += 1.0;  // 超過「空中時間 + txTimeout_s」
    bus.advance();
    drv.tick(t);
    t += 0.001;
  }
  assert(drv.state() == DrvState::FAULT);
  assert(drv.consecutiveTxTimeouts() >= 3);
  assert(bus.framesRejectedBusy() == 0u);
}

void test_sim_drop_rate() {
  RfDriverSimDevice bus;
  // Core 與 sim 同一份參數，一個 tick 設成 1 s（≥ 這裡任何一包的空中時間）：每包佔 1 tick；
  // 本測試驗的是計數／掉包，空中時間行為另見 test_airtime_*
  bus.setDropRate(0.5);
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  RfParams p;
  p.txTimeout_s = 100.0;
  p.tickPeriod_us = 1000000;
  bus.configureFrom(p);
  drv.configure(p);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, bus, t);
  const int N = 2000;
  for (int i = 0; i < N; ++i) {
    txq.push({0xAA});
    bus.advance();
    drv.tick(t);
    t += 0.0001;
    // complete in-flight
    bus.advance();
    drv.tick(t);
    t += 0.0001;
  }
  const double total = (double)bus.framesWritten() + (double)bus.framesDropped();
  assert(total > 0.0);
  const double observed = (double)bus.framesDropped() / total;
  double err = observed - 0.5;
  if (err < 0) err = -err;
  assert(err < 0.05);
  assert(bus.framesRejectedBusy() == 0u);
}

void test_interface_and_uplink() {
  RfDriverSimDevice bus;
  TestSink sink;
  TestTxQueue txq;
  IRfBus& busRef = bus;
  IRfSink& sinkRef = sink;
  IRfTxQueue& txqRef = txq;
  RfDriverCore drv(busRef, sinkRef, txqRef);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, bus, t);
  uint8_t up[3] = {0x11, 0x22, 0x33};
  bus.pushUplink(up, 3);
  bus.advance();
  drv.tick(t);
  assert(sink.uplinkLen == 3);
}

void test_sent_frames() {
  RfDriverSimDevice bus;
  // Core 與 sim 同一份參數，一個 tick 設成 1 s：每包佔 1 tick（空中時間行為另見 test_airtime_*）
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  RfParams p;
  p.txTimeout_s = 100.0;
  p.tickPeriod_us = 1000000;
  bus.configureFrom(p);
  drv.configure(p);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, bus, t);
  const uint32_t K = 5;
  for (uint32_t i = 0; i < K; ++i) {
    txq.push({0xDE, 0xAD, 0xBE, 0xEF, (uint8_t)i});
    bus.advance();
    drv.tick(t);
    t += 0.001;
    bus.advance();
    drv.tick(t);  // complete
    t += 0.001;
  }
  assert(drv.sentFrames() == K);
  assert(bus.framesWritten() == K);
  assert(bus.framesRejectedBusy() == 0u);
}

// LoRa 空中時間（issue #60）：Core 等這一包的空中時間（4 tick）才送下一包 → sim 不會拒收
void test_airtime_core_waits() {
  RfDriverSimDevice bus;  // 預設 SF7／125 kHz／4:5／CRC 開、10 ms tick；5 B 一包 = 30.976 ms → 4 tick
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  RfParams p;
  p.txTimeout_s = 100.0;
  bus.configureFrom(p);
  drv.configure(p);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, bus, t);
  assert(bus.airtimeTicks(5) == 4u);
  txq.push({1, 2, 3, 4, 5});
  txq.push({6, 7, 8, 9, 10});
  bus.advance(); drv.tick(t); t += 0.01;  // tick 0：送第 1 包
  assert(drv.lastTxAirtimeTicks() == 4u);
  for (int k = 1; k < 4; ++k) {          // tick 1..3：還在空中
    bus.advance(); drv.tick(t); t += 0.01;
    assert(drv.txInFlight());
    assert(drv.sentFrames() == 0u);
    assert(!sink.lastComReady);
  }
  bus.advance(); drv.tick(t); t += 0.01;  // tick 4：第 1 包完成，同一 tick 送第 2 包
  assert(drv.sentFrames() == 1u);
  assert(bus.framesWritten() == 2u);
  assert(bus.framesRejectedBusy() == 0u);
  assert(drv.txDroppedCount() == 0u);
  assert(!hasEvent(sink.events, RfEvent::TX_FAIL));
  assert(drv.state() == DrvState::READY);
}

// 無效 LoRa 組合（SF6＋顯式標頭）→ start() 直接 FAULT
void test_invalid_lora_params_fault() {
  RfDriverSimDevice bus;
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  RfParams p;
  p.spreadingFactor = 6;
  drv.configure(p);
  drv.start();
  assert(drv.state() == DrvState::FAULT);
}

void test_init_deadline() {
  // init always succeeds quickly with sim; use INIT_FAIL
  RfDriverSimDevice bus;
  bus.setFault(RfSimFault::INIT_FAIL);
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  drv.start();
  double t = 0.0;
  bus.advance();
  drv.tick(t);
  assert(drv.state() == DrvState::FAULT);
}

// ---- 空中時間預算（issue #64 §2.5）----
//
// 精度說明：視窗切成 kBudgetBuckets=100 個環形桶，桶化量化誤差 ±1 桶（±1%）。
// 實際有效視窗在 (N−1) 桶～N 桶之間，一個視窗內可能少算約 1 幀。
// 因此下列測試的容許誤差＝手算值 ±1 幀（換算成千分比）＋四捨五入。

// 以 48 B 幀跑 60 s：每幀 97.5 ms（10 tick），dutyPermille 與手算相符
// 手算：SF7／125 kHz／4:5／前導 8／顯式標頭／CRC 開，48 B → 97.5 ms。
//   視窗 1000 tick＝10 s；每幀 10 tick → 10 s 內最多 100 幀。
//   100 幀 × 97.5 ms = 9.75 s → 975‰。
//   桶化誤差 ±1 幀（±9.75‰）＋四捨五入 → 容許 955..985。
void test_budget_duty_48b() {
  RfDriverSimDevice bus;
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  RfParams p;
  p.txTimeout_s = 100.0;
  p.budgetWindow_ticks = 1000;   // 10 s
  p.maxDutyPermille = 0;         // 關閉檢查，只驗 dutyPermille
  bus.configureFrom(p);
  drv.configure(p);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, bus, t);
  // 48 B 幀：空中時間 97.5 ms → 10 tick
  std::vector<uint8_t> frame48(48, 0x5A);
  // 60 s @ 10 ms tick = 6000 tick；每幀 10 tick → 最多 600 幀
  const int kTicks = 6000;
  for (int i = 0; i < kTicks; ++i) {
    txq.push(frame48);
    bus.advance();
    drv.tick(t);
    t += 0.01;
  }
  const uint32_t permille = drv.dutyPermille();
  // 手算 975‰；桶化誤差 ±1 幀（±9.75‰）＋四捨五入 → 955..985
  assert(permille >= 955u && permille <= 985u);
  // 6000 tick / 10 tick 每幀 = 600 幀；桶化誤差 ±1 幀 → 599..600
  assert(drv.sentFrames() >= 599u && drv.sentFrames() <= 600u);
  assert(drv.budgetOverCount() == 0u);  // 檢查關閉
}

// 以 46 B 幀跑 60 s：每幀 92.4 ms（10 tick），dutyPermille 與手算相符
// 手算：46 B → 92.4 ms。視窗 1000 tick＝10 s；每幀 10 tick → 10 s 內最多 100 幀。
//   100 幀 × 92.4 ms = 9.24 s → 924‰。
//   桶化誤差 ±1 幀（±9.24‰）＋四捨五入 → 容許 905..935。
void test_budget_duty_46b() {
  RfDriverSimDevice bus;
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  RfParams p;
  p.txTimeout_s = 100.0;
  p.budgetWindow_ticks = 1000;
  p.maxDutyPermille = 0;
  bus.configureFrom(p);
  drv.configure(p);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, bus, t);
  std::vector<uint8_t> frame46(46, 0xA5);
  const int kTicks = 6000;
  for (int i = 0; i < kTicks; ++i) {
    txq.push(frame46);
    bus.advance();
    drv.tick(t);
    t += 0.01;
  }
  const uint32_t permille = drv.dutyPermille();
  // 手算 924‰；桶化誤差 ±1 幀（±9.24‰）＋四捨五入 → 905..935
  assert(permille >= 905u && permille <= 935u);
  assert(drv.sentFrames() >= 599u && drv.sentFrames() <= 600u);
}

// 超過 maxDutyPermille：只計數＋發一次事件，幀不丟
void test_budget_over_counts_only() {
  RfDriverSimDevice bus;
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  RfParams p;
  p.txTimeout_s = 100.0;
  p.budgetWindow_ticks = 1000;   // 10 s
  p.maxDutyPermille = 500;       // 50% 門檻
  bus.configureFrom(p);
  drv.configure(p);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, bus, t);
  std::vector<uint8_t> frame48(48, 0x5A);
  const int kTicks = 6000;
  for (int i = 0; i < kTicks; ++i) {
    txq.push(frame48);
    bus.advance();
    drv.tick(t);
    t += 0.01;
  }
  // 幀不丟：sentFrames 應接近 600（每幀 10 tick，6000 tick → 600 幀；桶化誤差 ±1 幀）
  assert(drv.sentFrames() >= 599u && drv.sentFrames() <= 600u);
  assert(drv.txDroppedCount() == 0u);
  // 超標只計數一次（節流：進入超標狀態發一次，之後不再發）
  assert(drv.budgetOverCount() == 1u);
  assert(countEvent(sink.events, RfEvent::BUDGET_OVER) == 1);
  // dutyPermille 仍反映真實佔用（手算 975‰；桶化誤差 ±1 幀 → 955..985）
  assert(drv.dutyPermille() >= 955u && drv.dutyPermille() <= 985u);
}

// 回到門檻以下再重新武裝：超標 → 停送 → 視窗清空 → 再超標 → 第二次事件
// 視窗＝100 tick（1 s）；每桶 1 tick（100/100）。
// 第一輪：灌 100 tick，每幀 10 tick → 10 幀 = 975 ms 空中時間 → 超標。
// 停送：先清空 txq（否則積壓幀會繼續送出，duty 不會歸零），再空跑 200 tick（2 s）→ 視窗清空。
// 第二輪：再灌 100 tick → 第二次超標。
void test_budget_rearm() {
  RfDriverSimDevice bus;
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  RfParams p;
  p.txTimeout_s = 100.0;
  p.budgetWindow_ticks = 100;    // 1 s 視窗（短，方便測試）
  p.maxDutyPermille = 500;       // 50%
  bus.configureFrom(p);
  drv.configure(p);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, bus, t);
  std::vector<uint8_t> frame48(48, 0x5A);
  // 第一輪：灌滿 1 s 視窗（100 tick，每幀 10 tick → 10 幀 = 975 ms 空中時間 → 超標）
  for (int i = 0; i < 100; ++i) {
    txq.push(frame48);
    bus.advance();
    drv.tick(t);
    t += 0.01;
  }
  assert(drv.budgetOverCount() == 1u);
  // 停送前先清空佇列：前一輪每 tick push 一幀、但每幀要 10 tick，佇列積壓約 90 幀；
  // 不清空的話「停送」階段其實還在把積壓幀送出，duty 不會歸零。
  txq.clear();
  // 停送 2 s（200 tick）：視窗清空，dutyPermille 回到 0
  for (int i = 0; i < 200; ++i) {
    bus.advance();
    drv.tick(t);
    t += 0.01;
  }
  assert(drv.dutyPermille() == 0u);
  // 第二輪：再灌滿 → 第二次超標事件
  for (int i = 0; i < 100; ++i) {
    txq.push(frame48);
    bus.advance();
    drv.tick(t);
    t += 0.01;
  }
  assert(drv.budgetOverCount() == 2u);
  assert(countEvent(sink.events, RfEvent::BUDGET_OVER) == 2);
}

// 非 LoRa 傳輸層（usesLoraAirtime()==false）不計入預算
namespace {
class NonLoraTxDone : public IRfTxDoneSource {
 public:
  bool takeTxDone() override { return true; }  // 立即完成
  bool usesLoraAirtime() const override { return false; }
};
}  // namespace

// 非 LoRa：NonLoraTxDone 立即完成，但模擬匯流排（RfDriverSimDevice）每幀仍需約 10 tick
// 才會讓出下一次傳送（與 usesLoraAirtime 無關），所以節奏約 1 幀／10 tick，
// 200 tick 約 20 幀。斷言用寬鬆區間 15..25，避免依賴 sim 內部節奏細節而脆弱。
void test_budget_non_lora_not_counted() {
  RfDriverSimDevice bus;
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  NonLoraTxDone txdone;
  drv.setTxDoneSource(&txdone);
  RfParams p;
  p.txTimeout_s = 100.0;
  p.budgetWindow_ticks = 100;
  p.maxDutyPermille = 500;
  bus.configureFrom(p);
  drv.configure(p);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, bus, t);
  std::vector<uint8_t> frame48(48, 0x5A);
  for (int i = 0; i < 200; ++i) {
    txq.push(frame48);
    bus.advance();
    drv.tick(t);
    t += 0.01;
  }
  // 非 LoRa：空中時間不計入 → dutyPermille 0、無超標事件
  assert(drv.dutyPermille() == 0u);
  assert(drv.budgetOverCount() == 0u);
  assert(!hasEvent(sink.events, RfEvent::BUDGET_OVER));
  // 節奏來源：模擬匯流排每幀約 10 tick 才讓出下一次傳送 → 200 tick 約 20 幀；
  // 用 15..25 的寬鬆區間，不綁死 sim 內部節奏。
  assert(drv.sentFrames() >= 15u && drv.sentFrames() <= 25u);
}

}  // namespace

// Review #64：budgetWindow_ticks 小於桶數（50 拍）時，實際視窗是 100 拍；佔用率要用實際視窗算
// 48 B 幀連續送：手算 975‰（±1 幀）。舊算法用 50 拍當分母會算到 1000‰ 封頂。
void test_review_budget_small_window() {
  RfDriverSimDevice bus;
  TestSink sink;
  TestTxQueue txq;
  RfDriverCore drv(bus, sink, txq);
  RfParams p;
  p.txTimeout_s = 100.0;
  p.budgetWindow_ticks = 50;
  p.maxDutyPermille = 0;
  bus.configureFrom(p);
  drv.configure(p);
  drv.start();
  double t = 0.0;
  advanceToReady(drv, bus, t);
  std::vector<uint8_t> frame48(48, 0x5A);
  for (int i = 0; i < 3000; ++i) {
    txq.push(frame48);
    bus.advance();
    drv.tick(t);
    t += 0.01;
  }
  const uint32_t permille = drv.dutyPermille();
  assert(permille >= 945u && permille <= 985u);
}

static int RfDriverLegacyMain() {
  test_handshake_and_phase_timeout();
  test_selftest_ok();
  test_selftest_fail();
  test_tx_timeout();
  test_consec_tx_timeout_fault();
  test_sim_drop_rate();
  test_interface_and_uplink();
  test_sent_frames();
  test_init_deadline();
  test_airtime_core_waits();
  test_invalid_lora_params_fault();
  // issue #64 §2.5：空中時間預算
  test_budget_duty_48b();
  test_budget_duty_46b();
  test_budget_over_counts_only();
  test_budget_rearm();
  test_budget_non_lora_not_counted();
  test_review_budget_small_window();
  std::printf("RfDriverHostTest: all 17 tests passed\n");
  return 0;
}

// 真 F´ UT（gtest，ctest 會跑）；-DHOST_TEST_MAIN 時仍可用舊的 run_host_tests.sh 快速自測
#ifdef HOST_TEST_MAIN
int main() { return RfDriverLegacyMain(); }
#else
#include <gtest/gtest.h>
TEST(Wireless, RfDriverHostSuite) { ASSERT_EQ(0, RfDriverLegacyMain()); }
#endif
