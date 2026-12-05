// ComQueueHostTest：§12.3 + maxPktsPerRun + guarded mutex 模擬
// Issue #64：分層排程（configureTiers）驗收測試附加在後，舊測試保持原樣。
// Issue #64 §2.4：逐 apid 丟包事件（onApidDrop／lastDropApid／lastDropCount）測試附加在後。
// Issue #64 後續 F-4：tier1 內份額（configureTierShares）驗收測試附加在最後（ComQueueShareMain）。
#include "Components/Wireless/ComQueue/ComQueueCore.hpp"
#include <atomic>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

using namespace Components;

namespace {

struct DropRec : IComQueueEvents {
  int emits = 0;
  uint32_t lastCount = 0;
  ComPriority lastPri = ComPriority::P0;
  // 逐 apid 丟包事件
  int apidEmits = 0;
  uint16_t apidLastApid = 0xFFFF;
  uint32_t apidLastDropped = 0;
  uint32_t apidLastRejected = 0;
  void onQueueFullDrop(ComPriority p, uint32_t dropCount) override {
    ++emits;
    lastPri = p;
    lastCount = dropCount;
  }
  // 時槽設定被拒絕
  int tierRejEmits = 0;
  uint8_t tierRejA = 0xFF;
  uint8_t tierRejB = 0xFF;
  void onTierConfigRejected(uint8_t a, uint8_t b) override {
    ++tierRejEmits;
    tierRejA = a;
    tierRejB = b;
  }
  void onApidDrop(uint16_t apid, uint32_t dropped, uint32_t rejected) override {
    ++apidEmits;
    apidLastApid = apid;
    apidLastDropped = dropped;
    apidLastRejected = rejected;
  }
  // 份額設定被拒絕（Issue #64 後續 F-4）
  int shareRejEmits = 0;
  uint8_t shareRejA = 0xFF;
  uint8_t shareRejB = 0xFF;
  uint8_t shareRejC = 0xFF;
  void onShareConfigRejected(uint8_t a, uint8_t b, uint8_t c) override {
    ++shareRejEmits;
    shareRejA = a;
    shareRejB = b;
    shareRejC = c;
  }
};

ComFrame mk(uint32_t len) {
  ComFrame f{};
  f.type = 0x01;
  f.apid = 1;
  f.len = len;
  f.data[0] = static_cast<uint8_t>(len & 0xFF);
  return f;
}

void test_fifo_same_tier() {
  ComQueueCore q;
  q.setDepth(ComPriority::P1, 4);
  assert(q.enqueue(ComPriority::P1, mk(1)));
  assert(q.enqueue(ComPriority::P1, mk(2)));
  ComFrame out{};
  assert(q.dequeue(out) && out.len == 1);
  assert(q.dequeue(out) && out.len == 2);
  assert(!q.dequeue(out));
}

void test_cross_priority() {
  ComQueueCore q;
  q.setDepth(ComPriority::P0, 4);
  q.setDepth(ComPriority::P1, 4);
  q.enqueue(ComPriority::P1, mk(10));
  q.enqueue(ComPriority::P0, mk(20));
  ComFrame out{};
  assert(q.dequeue(out) && out.len == 20);
  assert(q.dequeue(out) && out.len == 10);
}

// P0 放關鍵事件：滿了丟最新，先發生的事件（例如 IMU 失效）要保住
void test_p0_drop_newest_keeps_earliest() {
  ComQueueCore q;
  DropRec dr;
  q.setEventSink(&dr);
  q.setDepth(ComPriority::P0, 2);
  assert(q.enqueue(ComPriority::P0, mk(1)));
  assert(q.enqueue(ComPriority::P0, mk(2)));
  assert(!q.enqueue(ComPriority::P0, mk(3)));
  assert(q.dropCount(ComPriority::P0) == 1);
  assert(dr.emits == 1);
  ComFrame out{};
  assert(q.dequeue(out) && out.len == 1);
  assert(q.dequeue(out) && out.len == 2);
  assert(!q.dequeue(out));
}

ComFrame mkApid(uint16_t apid, uint32_t len) {
  ComFrame f = mk(len);
  f.apid = apid;
  return f;
}

// GNSS fix 在 P0 只留最新：舊座標被覆蓋、保留排隊位置、不算丟包
void test_p0_gnss_latest_only() {
  constexpr uint16_t kGnss = 0x20;  // 測試用 apid（實際值待拓樸定）
  constexpr uint16_t kEvt = 0x10;
  ComQueueCore q;
  DropRec dr;
  q.setEventSink(&dr);
  q.setDepth(ComPriority::P0, 4);
  assert(q.setLatestOnly(ComPriority::P0, kGnss));
  assert(q.enqueue(ComPriority::P0, mkApid(kEvt, 1)));   // 事件 A
  assert(q.enqueue(ComPriority::P0, mkApid(kGnss, 2)));  // fix #1
  assert(q.enqueue(ComPriority::P0, mkApid(kEvt, 3)));   // 事件 B
  assert(q.enqueue(ComPriority::P0, mkApid(kGnss, 4)));  // fix #2 覆蓋 #1
  assert(q.enqueue(ComPriority::P0, mkApid(kGnss, 5)));  // fix #3 覆蓋 #2
  assert(q.count(ComPriority::P0) == 3);
  assert(q.coalesceCount(ComPriority::P0) == 2);
  assert(q.dropCount(ComPriority::P0) == 0);
  assert(dr.emits == 0);
  ComFrame out{};
  assert(q.dequeue(out) && out.len == 1);  // 事件 A
  assert(q.dequeue(out) && out.len == 5 && out.apid == kGnss);  // 最新 fix，在 fix #1 的位置
  assert(q.dequeue(out) && out.len == 3);  // 事件 B
  assert(!q.dequeue(out));
  // 已送出後再來的 fix 是新幀，正常入列
  assert(q.enqueue(ComPriority::P0, mkApid(kGnss, 6)));
  assert(q.count(ComPriority::P0) == 1);
}

// P0 被事件塞滿時：已排隊的 fix 照樣覆蓋；事件仍丟最新；沒排隊的 fix 進不來（事件優先）
void test_p0_full_events_vs_gnss() {
  constexpr uint16_t kGnss = 0x20;
  constexpr uint16_t kEvt = 0x10;
  ComQueueCore q;
  q.setDepth(ComPriority::P0, 2);
  assert(q.setLatestOnly(ComPriority::P0, kGnss));
  assert(!q.isLatestOnly(ComPriority::P1, kGnss));
  assert(q.enqueue(ComPriority::P0, mkApid(kEvt, 1)));
  assert(q.enqueue(ComPriority::P0, mkApid(kGnss, 2)));
  assert(q.enqueue(ComPriority::P0, mkApid(kGnss, 3)));   // 滿了仍可覆蓋
  assert(!q.enqueue(ComPriority::P0, mkApid(kEvt, 4)));   // 事件丟最新
  assert(q.dropCount(ComPriority::P0) == 1);
  ComFrame out{};
  assert(q.dequeue(out) && out.len == 1);
  assert(q.dequeue(out) && out.len == 3);
  ComQueueCore q2;
  q2.setDepth(ComPriority::P0, 1);
  assert(q2.setLatestOnly(ComPriority::P0, kGnss));
  assert(q2.enqueue(ComPriority::P0, mkApid(kEvt, 1)));
  assert(!q2.enqueue(ComPriority::P0, mkApid(kGnss, 2)));  // 不擠掉事件
  assert(q2.dequeue(out) && out.len == 1);
  // 登記表上限
  ComQueueCore q3;
  for (uint16_t a = 0; a < ComQueueCore::kMaxLatestOnly; ++a) assert(q3.setLatestOnly(ComPriority::P0, a));
  assert(q3.setLatestOnly(ComPriority::P0, 0));  // 重複登記 OK
  assert(!q3.setLatestOnly(ComPriority::P0, 99));
}

void test_p1_drop_newest() {
  ComQueueCore q;
  q.setDepth(ComPriority::P1, 2);
  assert(q.enqueue(ComPriority::P1, mk(1)));
  assert(q.enqueue(ComPriority::P1, mk(2)));
  assert(!q.enqueue(ComPriority::P1, mk(3)));
  assert(q.dropCount(ComPriority::P1) == 1);
  ComFrame out{};
  assert(q.dequeue(out) && out.len == 1);
  assert(q.dequeue(out) && out.len == 2);
}

void test_high_water_monotonic() {
  ComQueueCore q;
  q.setDepth(ComPriority::P2, 4);
  q.enqueue(ComPriority::P2, mk(1));
  q.enqueue(ComPriority::P2, mk(2));
  q.enqueue(ComPriority::P2, mk(3));
  assert(q.highWater());
  assert(q.hwm(ComPriority::P2) == 3);
  ComFrame out{};
  q.dequeue(out);
  assert(q.highWater());
  q.dequeue(out);
  assert(!q.highWater());
  q.enqueue(ComPriority::P2, mk(4));
  q.enqueue(ComPriority::P2, mk(5));
  q.enqueue(ComPriority::P2, mk(6));
  assert(q.highWater());
  assert(q.hwm(ComPriority::P2) >= 3);
}

void test_link_busy_hold() {
  ComQueueCore q;
  q.setDepth(ComPriority::P0, 4);
  q.enqueue(ComPriority::P0, mk(1));
  ComFrame out{};
  assert(!q.nextFrame(true, out));
  assert(q.count(ComPriority::P0) == 1);
  assert(q.nextFrame(false, out) && out.len == 1);
  // runEmit busy → 0
  q.enqueue(ComPriority::P0, mk(2));
  ComFrame buf[4]{};
  assert(q.runEmit(true, buf, 4) == 0);
  assert(q.count(ComPriority::P0) == 1);
}

void test_drop_event_rate_limit() {
  ComQueueCore q;
  DropRec dr;
  q.setEventSink(&dr);
  q.setDepth(ComPriority::P3, 1);
  q.enqueue(ComPriority::P3, mk(1));
  for (int i = 0; i < 50; ++i) {
    assert(!q.enqueue(ComPriority::P3, mk(static_cast<uint32_t>(2 + i))));
  }
  assert(dr.emits == 1);
  assert(q.takeEvent() == ComQueueEvent::QUEUE_FULL_DROP);
  for (uint32_t i = 0; i < ComQueueCore::kDropEventPeriodTicks; ++i) q.tick();
  assert(!q.enqueue(ComPriority::P3, mk(99)));
  assert(dr.emits >= 2);
  assert(dr.lastCount >= 1);
}

void test_strict_priority_fifo() {
  ComQueueCore q;
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 4);
  q.enqueue(ComPriority::P4, mk(40));
  q.enqueue(ComPriority::P2, mk(20));
  q.enqueue(ComPriority::P2, mk(21));
  q.enqueue(ComPriority::P0, mk(1));
  q.enqueue(ComPriority::P1, mk(10));
  ComFrame out{};
  assert(q.dequeue(out) && out.len == 1);
  assert(q.dequeue(out) && out.len == 10);
  assert(q.dequeue(out) && out.len == 20);
  assert(q.dequeue(out) && out.len == 21);
  assert(q.dequeue(out) && out.len == 40);
}

void test_max_pkts_per_run_cap() {
  ComQueueCore q;
  assert(q.maxPktsPerRun() == ComQueueCore::kDefaultMaxPktsPerRun);
  assert(!q.setMaxPktsPerRun(0));
  assert(q.setMaxPktsPerRun(3));
  assert(q.maxPktsPerRun() == 3);
  q.setDepth(ComPriority::P1, 16);
  for (uint32_t i = 1; i <= 10; ++i) {
    assert(q.enqueue(ComPriority::P1, mk(i)));
  }
  assert(q.queuedTotal() == 10);
  ComFrame buf[8]{};
  // first run: at most 3
  uint8_t n1 = q.runEmit(false, buf, 8);
  assert(n1 == 3);
  assert(buf[0].len == 1 && buf[1].len == 2 && buf[2].len == 3);
  assert(q.queuedTotal() == 7);
  // subsequent runs preserve FIFO order
  uint8_t n2 = q.runEmit(false, buf, 8);
  assert(n2 == 3);
  assert(buf[0].len == 4 && buf[1].len == 5 && buf[2].len == 6);
  uint8_t n3 = q.runEmit(false, buf, 8);
  assert(n3 == 3);
  assert(buf[0].len == 7 && buf[1].len == 8 && buf[2].len == 9);
  uint8_t n4 = q.runEmit(false, buf, 8);
  assert(n4 == 1);
  assert(buf[0].len == 10);
  assert(q.queuedTotal() == 0);
  assert(q.runEmit(false, buf, 8) == 0);
}

void test_max_pkts_priority_across_runs() {
  ComQueueCore q;
  assert(q.setMaxPktsPerRun(2));
  q.setDepth(ComPriority::P0, 8);
  q.setDepth(ComPriority::P2, 8);
  q.enqueue(ComPriority::P2, mk(20));
  q.enqueue(ComPriority::P2, mk(21));
  q.enqueue(ComPriority::P0, mk(1));
  q.enqueue(ComPriority::P0, mk(2));
  q.enqueue(ComPriority::P0, mk(3));
  ComFrame buf[4]{};
  uint8_t n = q.runEmit(false, buf, 4);
  assert(n == 2);
  assert(buf[0].len == 1 && buf[1].len == 2);  // P0 first
  n = q.runEmit(false, buf, 4);
  assert(n == 2);
  assert(buf[0].len == 3 && buf[1].len == 20);
  n = q.runEmit(false, buf, 4);
  assert(n == 1);
  assert(buf[0].len == 21);
}

// 模擬 F´ guarded 埠的元件 mutex：多執行緒 enqueue + runEmit
void test_concurrent_enqueue_with_mutex() {
  ComQueueCore q;
  q.setDepth(ComPriority::P1, 16);
  assert(q.setMaxPktsPerRun(4));
  std::mutex guard;  // stands in for F´ component mutex on guarded comIn / run
  std::atomic<bool> start{false};
  std::atomic<int> enqueued{0};

  auto producer = [&](uint32_t base) {
    while (!start.load()) { /* spin */ }
    for (int i = 0; i < 40; ++i) {
      ComFrame f = mk(base + static_cast<uint32_t>(i));
      std::lock_guard<std::mutex> lock(guard);
      if (q.enqueue(ComPriority::P1, f)) ++enqueued;
    }
  };

  std::thread t0(producer, 1000);
  std::thread t1(producer, 2000);
  start.store(true);
  t0.join();
  t1.join();

  // Drain under same mutex; never more than maxPktsPerRun per runEmit
  uint32_t got = 0;
  ComFrame buf[8]{};
  for (int round = 0; round < 50; ++round) {
    std::lock_guard<std::mutex> lock(guard);
    uint8_t n = q.runEmit(false, buf, 8);
    assert(n <= q.maxPktsPerRun());
    got += n;
    if (n == 0 && q.queuedTotal() == 0) break;
  }
  assert(got == static_cast<uint32_t>(enqueued.load()));
  assert(q.queuedTotal() == 0);
}

// ======================================================================
// Issue #64：分層排程驗收測試
// ======================================================================

ComFrame mkTyped(uint8_t type, uint16_t apid, uint32_t len) {
  ComFrame f{};
  f.type = type;
  f.apid = apid;
  f.len = len;
  f.data[0] = static_cast<uint8_t>(len & 0xFF);
  return f;
}

// 1. 兩層都灌滿：連續 100 次 dequeue，tier1＝80、tier2＝20（4／1）
//    注意：分層啟用後狀態幀（type=0x01）同 (層, apid) 只留最新，
//    所以每次 dequeue 後立刻補一幀（用不同 apid 或非狀態 type），維持兩層永遠非空。
void test_tier_ratio_4_1() {
  ComQueueCore q;
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 16);
  assert(q.configureTiers(4, 1));
  assert(q.tiersEnabled());
  // 補幀：tier1 用 P0/P1/P2、tier2 用 P3/P4；用 type=0x03（其他 type，FIFO 不合併）
  // 避免同 apid 狀態幀被合併，確保每次 dequeue 都有東西可取。
  uint32_t seq = 0;
  auto refill = [&]() {
    for (uint8_t p = 0; p < 3; ++p) {
      (void)q.enqueue(static_cast<ComPriority>(p), mkTyped(0x03, static_cast<uint16_t>(0x100 + p), ++seq));
    }
    for (uint8_t p = 3; p < 5; ++p) {
      (void)q.enqueue(static_cast<ComPriority>(p), mkTyped(0x03, static_cast<uint16_t>(0x200 + p), ++seq));
    }
  };
  // 先灌滿兩層
  for (int round = 0; round < 4; ++round) refill();
  uint32_t t1 = 0;
  uint32_t t2 = 0;
  ComFrame out{};
  for (int i = 0; i < 100; ++i) {
    assert(q.dequeue(out));
    const uint8_t pri = static_cast<uint8_t>(out.apid >= 0x200 ? 3 : 0);
    if (pri == 0) ++t1; else ++t2;
    // 每次 dequeue 後立刻補一幀，維持兩層非空
    refill();
  }
  assert(t1 == 80);
  assert(t2 == 20);
  assert(q.tierSent(0) == 80);
  assert(q.tierSent(1) == 20);
}

// 2. 只有 tier1 有東西：tier2 時槽借給 tier1，不卡住；tier2 一出現，下個週期內就拿到時槽
void test_tier_work_conserving() {
  ComQueueCore q;
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 16);
  assert(q.configureTiers(4, 1));
  // 只灌 tier1（用 type=0x03 避免同 apid 合併）
  for (int i = 0; i < 10; ++i) {
    assert(q.enqueue(ComPriority::P1, mkTyped(0x03, 0x101, static_cast<uint32_t>(i + 1))));
  }
  ComFrame out{};
  for (int i = 0; i < 10; ++i) {
    assert(q.dequeue(out));
  }
  assert(q.tierSent(0) == 10);
  assert(q.tierSent(1) == 0);
  // tier2 時槽被借出（tier2 空 → 借給 tier1）
  assert(q.tierEmptySlotLent(1) >= 1);
  // tier2 一出現，下個週期內拿到時槽
  assert(q.enqueue(ComPriority::P3, mkTyped(0x03, 0x301, 99)));
  bool got = false;
  for (int i = 0; i < 5; ++i) {
    if (q.dequeue(out) && out.apid == 0x301) { got = true; break; }
  }
  assert(got);
}

// 3. 同層三個狀態 apid 各 10 Hz、link 每 10 拍消化一幀：60 秒內 sent 差距 ≤ 1
void test_tier_apid_round_robin() {
  ComQueueCore q;
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 16);
  assert(q.configureTiers(4, 1));
  constexpr uint16_t kA = 0x101;  // Estimator
  constexpr uint16_t kB = 0x102;  // Controller
  constexpr uint16_t kC = 0x103;  // ActuatorMgr
  // 60 s @ 100 Hz ＝ 6000 拍；每 10 拍消化一幀 ＝ 600 幀
  // 三個 apid 各 10 Hz ＝ 每 10 拍各來一幀
  ComFrame out{};
  for (uint32_t t = 0; t < 6000; ++t) {
    if ((t % 10) == 0) {
      (void)q.enqueue(ComPriority::P1, mkTyped(0x01, kA, t + 1));
      (void)q.enqueue(ComPriority::P1, mkTyped(0x01, kB, t + 2));
      (void)q.enqueue(ComPriority::P1, mkTyped(0x01, kC, t + 3));
    }
    if ((t % 10) == 9) {
      (void)q.dequeue(out);
    }
  }
  // 逐 apid sent 數
  uint32_t sa = 0, sb = 0, sc = 0;
  ComQueueCore::ApidStats st{};
  for (uint8_t i = 0; i < ComQueueCore::kMaxApidStats; ++i) {
    if (!q.apidStats(i, st)) continue;
    if (st.apid == kA) sa = st.sent;
    if (st.apid == kB) sb = st.sent;
    if (st.apid == kC) sc = st.sent;
  }
  const uint32_t mx = (sa > sb ? (sa > sc ? sa : sc) : (sb > sc ? sb : sc));
  const uint32_t mn = (sa < sb ? (sa < sc ? sa : sc) : (sb < sc ? sb : sc));
  assert(mx - mn <= 1);
  assert(sa > 0 && sb > 0 && sc > 0);
}

// 4. 事件保證：P0 事件 FIFO 不合併；狀態資料灌爆時事件仍全數送出；環滿才拒收且計數
void test_tier_event_guaranteed() {
  ComQueueCore q;
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 16);
  assert(q.configureTiers(4, 1));
  // 先灌狀態資料把 P0 塞滿（同 apid 只留最新 → 只排 1 幀，不會塞滿）
  // 改用不同 apid 的狀態幀把 P0 塞滿
  for (int i = 0; i < 16; ++i) {
    (void)q.enqueue(ComPriority::P0, mkTyped(0x01, static_cast<uint16_t>(0x100 + i), static_cast<uint32_t>(i + 1)));
  }
  assert(q.count(ComPriority::P0) == 16);
  // 事件：環滿 → 拒收並計數
  assert(!q.enqueue(ComPriority::P0, mkTyped(0x02, 0x900, 1)));
  assert(q.dropCount(ComPriority::P0) == 1);
  // 清空後灌事件：FIFO、不合併
  ComFrame out{};
  for (int i = 0; i < 16; ++i) assert(q.dequeue(out));
  for (int i = 0; i < 5; ++i) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, 0x900, static_cast<uint32_t>(i + 1))));
  }
  // 再灌狀態資料（同 apid 只留最新，不佔新格）
  for (int i = 0; i < 5; ++i) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x01, 0x100, static_cast<uint32_t>(100 + i))));
  }
  // 事件先送出（層內事件優先），且 FIFO 順序
  for (int i = 0; i < 5; ++i) {
    assert(q.dequeue(out));
    assert(out.type == 0x02);
    assert(out.len == static_cast<uint32_t>(i + 1));
  }
  // 狀態資料只剩最新一幀
  assert(q.dequeue(out));
  assert(out.type == 0x01);
  assert(out.len == 104);
}

// 5. 狀態資料自動只留最新（不用 setLatestOnly）：同 apid 連灌 5 次只排 1 幀、coalesce＝4、droppedFull＝0
void test_tier_auto_latest_only() {
  ComQueueCore q;
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 16);
  assert(q.configureTiers(4, 1));
  for (int i = 0; i < 5; ++i) {
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, 0x101, static_cast<uint32_t>(i + 1))));
  }
  assert(q.count(ComPriority::P1) == 1);
  assert(q.coalesceCount(ComPriority::P1) == 4);
  assert(q.dropCount(ComPriority::P1) == 0);
  ComFrame out{};
  assert(q.dequeue(out));
  assert(out.len == 5);
}

// 6. 畸形幀：rejectMalformed 增加
void test_tier_reject_malformed() {
  ComQueueCore q;
  assert(q.rejectMalformed() == 0);
  q.noteMalformed(0);
  q.noteMalformed(3);
  assert(q.rejectMalformed() == 2);
}

// 7. configureTiers(0,0) 時舊行為（嚴格優先＋登記制只留最新）
void test_tier_disabled_legacy() {
  ComQueueCore q;
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 4);
  assert(q.configureTiers(0, 0));
  assert(!q.tiersEnabled());
  // 嚴格優先
  q.enqueue(ComPriority::P4, mkTyped(0x01, 0x401, 40));
  q.enqueue(ComPriority::P0, mkTyped(0x01, 0x001, 1));
  ComFrame out{};
  assert(q.dequeue(out) && out.len == 1);
  assert(q.dequeue(out) && out.len == 40);
  // 狀態資料不自動只留最新（未登記）
  for (int i = 0; i < 3; ++i) {
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, 0x101, static_cast<uint32_t>(i + 1))));
  }
  assert(q.count(ComPriority::P1) == 3);
  assert(q.coalesceCount(ComPriority::P1) == 0);
}

// 8. 重現測試台：P1×2、P2×3、P3 統計、P4 相機大量灌入，link 10 幀／秒
//    tier1 幀不會被 P4 擠掉，P3 統計每 statsPeriod 至少送出 1 幀
void test_tier_repro_bench() {
  ComQueueCore q;
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 16);
  assert(q.configureTiers(4, 1));
  constexpr uint16_t kP1a = 0x111;
  constexpr uint16_t kP1b = 0x112;
  constexpr uint16_t kP2a = 0x121;
  constexpr uint16_t kP2b = 0x122;
  constexpr uint16_t kP2c = 0x123;
  constexpr uint16_t kP3s = 0x031;  // 佇列統計
  constexpr uint16_t kP4c = 0x401;  // 相機
  // 60 s @ 100 Hz ＝ 6000 拍；link 10 幀／秒 ＝ 每 10 拍一幀
  uint32_t p3Sent = 0;
  uint32_t tier1Sent = 0;
  ComFrame out{};
  for (uint32_t t = 0; t < 6000; ++t) {
    // P1×2 各 10 Hz
    if ((t % 10) == 0) {
      (void)q.enqueue(ComPriority::P1, mkTyped(0x01, kP1a, t + 1));
      (void)q.enqueue(ComPriority::P1, mkTyped(0x01, kP1b, t + 2));
    }
    // P2×3 各 10 Hz
    if ((t % 10) == 5) {
      (void)q.enqueue(ComPriority::P2, mkTyped(0x01, kP2a, t + 3));
      (void)q.enqueue(ComPriority::P2, mkTyped(0x01, kP2b, t + 4));
      (void)q.enqueue(ComPriority::P2, mkTyped(0x01, kP2c, t + 5));
    }
    // P3 統計每 500 拍一幀
    if ((t % 500) == 0) {
      (void)q.enqueue(ComPriority::P3, mkTyped(0x01, kP3s, t + 6));
    }
    // P4 相機大量灌入（每拍一幀）
    (void)q.enqueue(ComPriority::P4, mkTyped(0x01, kP4c, t + 7));
    // link 每 10 拍消化一幀
    if ((t % 10) == 9) {
      if (q.dequeue(out)) {
        if (out.apid == kP3s) ++p3Sent;
        if (out.apid == kP1a || out.apid == kP1b || out.apid == kP2a || out.apid == kP2b || out.apid == kP2c) {
          ++tier1Sent;
        }
      }
    }
  }
  // tier1 幀不會被 P4 擠掉：tier1 至少拿到 4/5 的時槽
  assert(tier1Sent >= 400);
  // P3 統計每 statsPeriod 至少送出 1 幀（12 個週期）
  assert(p3Sent >= 12);
}

// 9. 逐 apid 統計與佇列統計酬載
//    計數語意：enqueued 含被同 apid 覆蓋的；coalesced 為其中被覆蓋次數。
//    同 apid 連灌 3 次 → enqueued 3、coalesced 2、sent 1（送出後仍在排隊 0）。
void test_tier_apid_stats_and_payload() {
  ComQueueCore q;
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 16);
  assert(q.configureTiers(4, 1));
  // 灌 3 個 apid（同 apid 只留最新 → 每個 apid 只排 1 幀）
  for (int i = 0; i < 3; ++i) {
    (void)q.enqueue(ComPriority::P1, mkTyped(0x01, 0x101, static_cast<uint32_t>(i + 1)));
    (void)q.enqueue(ComPriority::P1, mkTyped(0x01, 0x102, static_cast<uint32_t>(i + 1)));
    (void)q.enqueue(ComPriority::P1, mkTyped(0x01, 0x103, static_cast<uint32_t>(i + 1)));
  }
  ComFrame out{};
  for (int i = 0; i < 3; ++i) assert(q.dequeue(out));
  // 找 0x101 的統計
  ComQueueCore::ApidStats st{};
  bool found = false;
  for (uint8_t i = 0; i < ComQueueCore::kMaxApidStats; ++i) {
    if (!q.apidStats(i, st)) continue;
    if (st.apid == 0x101) { found = true; break; }
  }
  assert(found);
  assert(st.enqueued == 3);
  assert(st.sent == 1);
  assert(st.coalesced == 2);
  assert(st.droppedFull == 0);
  assert(st.rejected == 0);
  // 不變式：enqueued ＝ sent ＋ coalesced ＋ 目前仍在排隊（此 apid 已送完，排隊 0）
  assert(st.enqueued == st.sent + st.coalesced);

  // 酬載：長度與每個欄位逐一驗證
  uint8_t buf[ComQueueCore::kStatsPayloadBytes]{};
  const uint8_t n = q.buildStatsPayload(buf, sizeof(buf));
  assert(n == ComQueueCore::kStatsPayloadBytes);
  assert(n == 48);
  // 太小 → 0
  assert(q.buildStatsPayload(buf, 10) == 0);
  assert(q.buildStatsPayload(buf, 47) == 0);

  // 5×U8 hwm（偏移 0..4）
  for (uint8_t i = 0; i < static_cast<uint8_t>(ComPriority::NUM); ++i) {
    assert(buf[i] == q.hwm(static_cast<ComPriority>(i)));
  }
  // 5×U8 depth（偏移 5..9）
  for (uint8_t i = 0; i < static_cast<uint8_t>(ComPriority::NUM); ++i) {
    assert(buf[5 + i] == q.depth(static_cast<ComPriority>(i)));
  }
  // U16 保留（偏移 10..11）
  assert(buf[10] == 0);
  assert(buf[11] == 0);
  // 5×U32 dropCount（偏移 12..31，大端）
  for (uint8_t i = 0; i < static_cast<uint8_t>(ComPriority::NUM); ++i) {
    const uint8_t off = static_cast<uint8_t>(12 + i * 4);
    const uint32_t v = (static_cast<uint32_t>(buf[off]) << 24) |
                       (static_cast<uint32_t>(buf[off + 1]) << 16) |
                       (static_cast<uint32_t>(buf[off + 2]) << 8) |
                       static_cast<uint32_t>(buf[off + 3]);
    assert(v == q.dropCount(static_cast<ComPriority>(i)));
  }
  // U32 rejectMalformed（偏移 32..35）
  const uint32_t rm = (static_cast<uint32_t>(buf[32]) << 24) | (static_cast<uint32_t>(buf[33]) << 16) |
                      (static_cast<uint32_t>(buf[34]) << 8) | static_cast<uint32_t>(buf[35]);
  assert(rm == q.rejectMalformed());
  // U32 tier1Sent（偏移 36..39）
  const uint32_t t1 = (static_cast<uint32_t>(buf[36]) << 24) | (static_cast<uint32_t>(buf[37]) << 16) |
                      (static_cast<uint32_t>(buf[38]) << 8) | static_cast<uint32_t>(buf[39]);
  assert(t1 == q.tierSent(0));
  // U32 tier2Sent（偏移 40..43）
  const uint32_t t2 = (static_cast<uint32_t>(buf[40]) << 24) | (static_cast<uint32_t>(buf[41]) << 16) |
                      (static_cast<uint32_t>(buf[42]) << 8) | static_cast<uint32_t>(buf[43]);
  assert(t2 == q.tierSent(1));
  // U32 coalesceTotal（偏移 44..47）
  const uint32_t ct = (static_cast<uint32_t>(buf[44]) << 24) | (static_cast<uint32_t>(buf[45]) << 16) |
                      (static_cast<uint32_t>(buf[46]) << 8) | static_cast<uint32_t>(buf[47]);
  assert(ct == q.coalesceTotal());
}

// ======================================================================
// Issue #64 §2.4：逐 apid 丟包事件（onApidDrop／lastDropApid／lastDropCount）
// ======================================================================

// 10. 滿丟後 onApidDrop 被呼叫且附正確累計；lastDropApid／lastDropCount 值正確
void test_apid_drop_event_on_full() {
  ComQueueCore q;
  DropRec dr;
  q.setEventSink(&dr);
  q.setDepth(ComPriority::P1, 2);
  constexpr uint16_t kApid = 0x123;
  assert(q.enqueue(ComPriority::P1, mkApid(kApid, 1)));
  assert(q.enqueue(ComPriority::P1, mkApid(kApid, 2)));
  // 第一次滿丟：立即發（第一次不受節流限制）
  assert(!q.enqueue(ComPriority::P1, mkApid(kApid, 3)));
  assert(dr.apidEmits == 1);
  assert(dr.apidLastApid == kApid);
  assert(dr.apidLastDropped == 1);
  assert(dr.apidLastRejected == 0);
  assert(q.lastDropApid() == kApid);
  assert(q.lastDropCount() == 1);
  // 第二次滿丟：100 tick 內不再發，但 lastDropCount 累計到 2
  assert(!q.enqueue(ComPriority::P1, mkApid(kApid, 4)));
  assert(dr.apidEmits == 1);
  assert(q.lastDropApid() == kApid);
  assert(q.lastDropCount() == 2);
  // 節流到期後補發，附累計
  for (uint32_t i = 0; i < ComQueueCore::kDropEventPeriodTicks; ++i) q.tick();
  assert(dr.apidEmits == 2);
  assert(dr.apidLastApid == kApid);
  assert(dr.apidLastDropped == 2);
  assert(dr.apidLastRejected == 0);
}

// 11. 節流：100 tick 內只發一次
void test_apid_drop_event_throttle() {
  ComQueueCore q;
  DropRec dr;
  q.setEventSink(&dr);
  q.setDepth(ComPriority::P2, 1);
  constexpr uint16_t kApid = 0x222;
  assert(q.enqueue(ComPriority::P2, mkApid(kApid, 1)));
  for (int i = 0; i < 50; ++i) {
    assert(!q.enqueue(ComPriority::P2, mkApid(kApid, static_cast<uint32_t>(2 + i))));
  }
  assert(dr.apidEmits == 1);
  assert(dr.apidLastDropped == 1);  // 第一次丟包立即回呼，附當下累計 1；其餘 49 次在節流窗內只累計
  assert(q.lastDropCount() == 50);
  // 未滿 100 tick：仍只 1 次
  for (uint32_t i = 0; i < ComQueueCore::kDropEventPeriodTicks - 1; ++i) q.tick();
  assert(dr.apidEmits == 1);
  // 第 100 tick：補發一次
  q.tick();
  assert(dr.apidEmits == 2);
  assert(dr.apidLastDropped == 50);
}

// 12. 畸形幀拒收會觸發（apid=0）
void test_apid_drop_event_malformed() {
  ComQueueCore q;
  DropRec dr;
  q.setEventSink(&dr);
  assert(q.rejectMalformed() == 0);
  q.noteMalformed(0);
  assert(q.rejectMalformed() == 1);
  assert(dr.apidEmits == 1);
  assert(dr.apidLastApid == 0);
  assert(dr.apidLastDropped == 0);
  assert(dr.apidLastRejected == 1);
  assert(q.lastDropApid() == 0);
  assert(q.lastDropCount() == 1);
  // 第二次畸形幀：節流內不再發，但累計到 2
  q.noteMalformed(3);
  assert(q.rejectMalformed() == 2);
  assert(dr.apidEmits == 1);
  assert(q.lastDropCount() == 2);
  for (uint32_t i = 0; i < ComQueueCore::kDropEventPeriodTicks; ++i) q.tick();
  assert(dr.apidEmits == 2);
  assert(dr.apidLastApid == 0);
  assert(dr.apidLastRejected == 2);
}

// 13. 未設定 sink 時不崩潰（預設空實作）
void test_apid_drop_event_no_sink() {
  ComQueueCore q;
  q.setDepth(ComPriority::P3, 1);
  assert(q.enqueue(ComPriority::P3, mkApid(0x333, 1)));
  assert(!q.enqueue(ComPriority::P3, mkApid(0x333, 2)));
  assert(q.lastDropApid() == 0x333);
  assert(q.lastDropCount() == 1);
  q.noteMalformed(0);
  assert(q.lastDropApid() == 0);
  assert(q.lastDropCount() == 1);
}

// ======================================================================
// Review #64 補測
// ======================================================================

// 14. 非 TLM／非 FILE 的其他 type（例如 ACK=0x05）不會被狀態資料餓死
void test_review_other_types_not_starved() {
  ComQueueCore q;
  assert(q.configureTiers(4, 1));
  assert(q.enqueue(ComPriority::P0, mkTyped(0x05, 0x060, 20)));
  bool served = false;
  for (int i = 0; i < 10 && !served; ++i) {
    (void)q.enqueue(ComPriority::P1, mkTyped(0x01, 0x011, 20));
    (void)q.enqueue(ComPriority::P2, mkTyped(0x01, 0x013, 20));
    ComFrame o{};
    assert(q.dequeue(o));
    if (o.apid == 0x060) served = true;
  }
  assert(served);
}

// 15. FILE（0x03）排在同層狀態資料之後（統計幀不被相機分塊擠掉）
void test_review_file_after_tlm_in_tier2() {
  ComQueueCore q;
  assert(q.configureTiers(4, 1));
  assert(q.enqueue(ComPriority::P4, mkTyped(0x03, 0x400, 20)));
  assert(q.enqueue(ComPriority::P3, mkTyped(0x01, 0x031, 20)));
  ComFrame o{};
  assert(q.dequeue(o));
  assert(o.apid == 0x031);
}

// 16. 只有一邊是 0 的時槽設定被拒絕且不改現有設定
void test_review_configure_tiers_rejects_single_zero() {
  ComQueueCore q;
  assert(q.configureTiers(4, 1));
  assert(!q.configureTiers(0, 5));
  assert(!q.configureTiers(5, 0));
  // 仍是 4／1：兩層都灌東西，100 次裡 tier2 約 20 次
  for (int i = 0; i < 100; ++i) {
    (void)q.enqueue(ComPriority::P1, mkTyped(0x01, static_cast<uint16_t>(0x100 + i), 20));
    (void)q.enqueue(ComPriority::P4, mkTyped(0x03, static_cast<uint16_t>(0x400 + i), 20));
    ComFrame o{};
    assert(q.dequeue(o));
  }
  assert(q.tierSent(1) == 20u);
}

// 17. tier1 的時槽被借給 tier2 時不前進：tier1 空了 4 個機會後，新來的 tier1 幀仍排在下一個
void test_review_lent_slot_does_not_burn_tier1() {
  ComQueueCore q;
  assert(q.configureTiers(4, 1));
  for (int i = 0; i < 4; ++i) {
    assert(q.enqueue(ComPriority::P4, mkTyped(0x03, static_cast<uint16_t>(0x400 + i), 20)));
    ComFrame o{};
    assert(q.dequeue(o));  // tier1 空 → 借給 tier2
  }
  assert(q.tierEmptySlotLent(0) == 4u);
  assert(q.enqueue(ComPriority::P4, mkTyped(0x03, 0x410, 20)));
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, 0x011, 20)));
  ComFrame o{};
  assert(q.dequeue(o));
  assert(o.apid == 0x011);
}

// 18. tier2 的時槽被借給 tier1 時「前進」（與 tier1 時槽被借走「不前進」相反；README 規則）：
//     tier1 連送 4 幀 → 位置落在 tier2 時槽；tier2 空 → 借給 tier1 並前進回 tier1 的第 1 格；
//     之後 tier1、tier2 同時有幀，下一幀必須是 tier1（若借出時沒前進，位置還停在 tier2 時槽，會先送 tier2）。
void test_review_tier2_lent_slot_advances() {
  ComQueueCore q;
  assert(q.configureTiers(4, 1));
  ComFrame o{};
  for (int i = 0; i < 4; ++i) {
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, static_cast<uint16_t>(0x100 + i), 20)));
    assert(q.dequeue(o));  // 4 個 tier1 時槽，位置 → tier2 時槽
  }
  assert(q.tierEmptySlotLent(1) == 0u);
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, 0x120, 20)));
  assert(q.dequeue(o));  // tier2 的時槽，tier2 空 → 借給 tier1
  assert(o.apid == 0x120);
  assert(q.tierEmptySlotLent(1) == 1u);
  // 借出後位置必須已前進回 tier1：兩層同時有幀，先送 tier1
  assert(q.enqueue(ComPriority::P4, mkTyped(0x03, 0x400, 20)));
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, 0x121, 20)));
  assert(q.dequeue(o));
  assert(o.apid == 0x121);
}

// 19. configureTiers 被拒絕要回呼（F´ 殼轉成事件 TierConfigRejected）；同一組值只通知一次；保留原設定
void test_review_tier_config_rejected_event() {
  ComQueueCore q;
  DropRec dr;
  q.setEventSink(&dr);
  assert(q.configureTiers(4, 1));
  assert(dr.tierRejEmits == 0);
  assert(!q.configureTiers(0, 5));
  assert(dr.tierRejEmits == 1 && dr.tierRejA == 0 && dr.tierRejB == 5);
  assert(!q.configureTiers(0, 5));  // 同一組：不再通知
  assert(dr.tierRejEmits == 1);
  assert(!q.configureTiers(5, 0));  // 不同組：通知
  assert(dr.tierRejEmits == 2 && dr.tierRejA == 5 && dr.tierRejB == 0);
  assert(!q.configureTiers(200, 100));  // 總和超過 255
  assert(dr.tierRejEmits == 3);
  // 合法設定與關閉都不通知
  assert(q.configureTiers(3, 2));
  assert(q.configureTiers(0, 0));
  assert(dr.tierRejEmits == 3);
  // 合法設定之後同一組壞值會再通知一次（重新武裝）
  assert(!q.configureTiers(0, 5));
  assert(dr.tierRejEmits == 4);
  // 被拒絕時保留原設定：(4,1) 之後 (0,5) 被拒，tier2 仍只佔 1/5
  ComQueueCore q2;
  q2.setEventSink(&dr);
  assert(q2.configureTiers(4, 1));
  assert(!q2.configureTiers(0, 5));
  for (int i = 0; i < 100; ++i) {
    (void)q2.enqueue(ComPriority::P1, mkTyped(0x01, static_cast<uint16_t>(0x100 + i), 20));
    (void)q2.enqueue(ComPriority::P4, mkTyped(0x03, static_cast<uint16_t>(0x400 + i), 20));
    ComFrame o{};
    assert(q2.dequeue(o));
  }
  assert(q2.tierSent(1) == 20u);
  // 沒有 sink 不崩潰
  ComQueueCore q3;
  assert(!q3.configureTiers(0, 5));
}

// ======================================================================
// Issue #64 後續 F-4：tier1 內份額（configureTierShares）驗收測試
// ======================================================================

// 測試用 apid 區間（§4）：P0 事件 0x010、P1 狀態 0x111／0x112、P2 狀態 0x121、tier2 0x201
constexpr uint16_t kShareP0Evt = 0x010;
constexpr uint16_t kShareP1A = 0x111;
constexpr uint16_t kShareP1B = 0x112;
constexpr uint16_t kShareP2 = 0x121;
constexpr uint16_t kShareT2 = 0x201;

// 由 apid 判斷優先層（0..2＝tier1 的 P0..P2；3＝tier2）
uint8_t sharePriOf(uint16_t apid) {
  if (apid == kShareP0Evt) return 0;
  if (apid == kShareP1A || apid == kShareP1B) return 1;
  if (apid == kShareP2) return 2;
  return 3;
}

// 共同前置：深度 16、configureTiers(4,1)、configureTierShares(1,3,1)
void shareSetup(ComQueueCore& q) {
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 16);
  assert(q.configureTiers(4, 1));
  assert(q.configureTierShares(1, 3, 1));
  assert(q.sharesEnabled());
  assert(q.tierShare(0) == 1 && q.tierShare(1) == 3 && q.tierShare(2) == 1);
}

// 1. 事件灌滿 P0，P1／P2 仍拿到份額（tier2 空 → tier2 時槽借給 tier1）
void test_share_p0_flood_p1_p2_protected() {
  ComQueueCore q;
  shareSetup(q);
  // P0 持續保持 8 筆事件（FIFO 序號遞增）
  uint32_t evtSeq = 0;
  for (int i = 0; i < 8; ++i) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  uint32_t p1aSeq = 0;
  uint32_t p1bSeq = 0;
  uint32_t p2Seq = 0;
  uint32_t cnt[3] = {0, 0, 0};
  uint32_t p1a = 0;
  uint32_t p1b = 0;
  ComFrame out{};
  for (int i = 0; i < 100; ++i) {
    assert(q.dequeue(out));
    const uint8_t pri = sharePriOf(out.apid);
    assert(pri <= 2);
    ++cnt[pri];
    if (out.apid == kShareP1A) ++p1a;
    if (out.apid == kShareP1B) ++p1b;
    // 每次 dequeue 前補幀：P0 事件補到 8 筆、P1 兩個 apid 各補一幀、P2 補一幀
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, ++p1aSeq)));
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, ++p1bSeq)));
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
  assert(cnt[0] == 20);
  assert(cnt[1] == 60);
  assert(cnt[2] == 20);
  assert(p1a == 30);
  assert(p1b == 30);
  assert(q.shareSent(0) == 20);
  assert(q.shareSent(1) == 60);
  assert(q.shareSent(2) == 20);
  assert(q.tierEmptySlotLent(1) == 20);
}

// 2. 同上但 tier2 也灌滿：100 次 → tier1＝80、tier2＝20；tier1 內 P0＝16、P1＝48、P2＝16
void test_share_p0_flood_with_tier2_full() {
  ComQueueCore q;
  shareSetup(q);
  uint32_t evtSeq = 0;
  for (int i = 0; i < 8; ++i) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  uint32_t p1aSeq = 0;
  uint32_t p1bSeq = 0;
  uint32_t p2Seq = 0;
  uint32_t t2Seq = 0;
  uint32_t cnt[3] = {0, 0, 0};
  uint32_t t2 = 0;
  ComFrame out{};
  for (int i = 0; i < 100; ++i) {
    assert(q.dequeue(out));
    const uint8_t pri = sharePriOf(out.apid);
    if (pri <= 2) {
      ++cnt[pri];
    } else {
      ++t2;
    }
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, ++p1aSeq)));
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, ++p1bSeq)));
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
    // tier2 只在環內不足 8 筆時補一幀（FILE 不合併，避免環滿拒收）
    if (q.count(ComPriority::P3) < 8) {
      assert(q.enqueue(ComPriority::P3, mkTyped(0x03, kShareT2, ++t2Seq)));
    }
  }
  assert(cnt[0] + cnt[1] + cnt[2] == 80);
  assert(t2 == 20);
  assert(cnt[0] == 16);
  assert(cnt[1] == 48);
  assert(cnt[2] == 16);
}

// 3. P0 閒置 → P1／P2 平分 P0 的份額：P1＝70、P2＝30、P0＝0；shareLent(0)＝20；tierEmptySlotLent(0)＝0
void test_share_p0_idle_lent_to_p1_p2() {
  ComQueueCore q;
  shareSetup(q);
  uint32_t p1aSeq = 0;
  uint32_t p1bSeq = 0;
  uint32_t p2Seq = 0;
  uint32_t cnt[3] = {0, 0, 0};
  ComFrame out{};
  // 先預灌 P1 兩個 apid 與 P2 一個 apid 各一幀，讓第一次 dequeue 就有東西可取
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, ++p1aSeq)));
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, ++p1bSeq)));
  assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  for (int i = 0; i < 100; ++i) {
    assert(q.dequeue(out));
    const uint8_t pri = sharePriOf(out.apid);
    assert(pri == 1 || pri == 2);
    ++cnt[pri];
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, ++p1aSeq)));
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, ++p1bSeq)));
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
  assert(cnt[0] == 0);
  assert(cnt[1] == 70);
  assert(cnt[2] == 30);
  assert(q.shareLent(0) == 20);
  assert(q.tierEmptySlotLent(0) == 0);
}

// 4. P1 閒置 → 借出：P0 事件灌滿、P2 灌滿、P1 空，100 次：P0＝50、P2＝50、P1＝0；shareLent(1)＝60
void test_share_p1_idle_lent() {
  ComQueueCore q;
  shareSetup(q);
  uint32_t evtSeq = 0;
  for (int i = 0; i < 8; ++i) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  uint32_t p2Seq = 0;
  uint32_t cnt[3] = {0, 0, 0};
  ComFrame out{};
  for (int i = 0; i < 100; ++i) {
    assert(q.dequeue(out));
    const uint8_t pri = sharePriOf(out.apid);
    assert(pri == 0 || pri == 2);
    ++cnt[pri];
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
  assert(cnt[0] == 50);
  assert(cnt[1] == 0);
  assert(cnt[2] == 50);
  assert(q.shareLent(1) == 60);
}

// 5. P2 閒置 → 借出：P0 事件灌滿、P1 灌滿、P2 空，100 次：P0＝30、P1＝70
void test_share_p2_idle_lent() {
  ComQueueCore q;
  shareSetup(q);
  uint32_t evtSeq = 0;
  for (int i = 0; i < 8; ++i) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  uint32_t p1aSeq = 0;
  uint32_t p1bSeq = 0;
  uint32_t cnt[3] = {0, 0, 0};
  ComFrame out{};
  for (int i = 0; i < 100; ++i) {
    assert(q.dequeue(out));
    const uint8_t pri = sharePriOf(out.apid);
    assert(pri == 0 || pri == 1);
    ++cnt[pri];
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, ++p1aSeq)));
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, ++p1bSeq)));
  }
  assert(cnt[0] == 30);
  assert(cnt[1] == 70);
  assert(cnt[2] == 0);
}

// 6. tier1 三層全空 → 借給 tier2 且兩個位置都不前進
void test_share_tier1_empty_lends_to_tier2_no_advance() {
  ComQueueCore q;
  shareSetup(q);
  ComFrame out{};
  // 先送 2 幀：P0 事件、P1 狀態 → 份額位置到 2、tier 位置到 2
  assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, 1)));
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, 2)));
  assert(q.dequeue(out));
  assert(sharePriOf(out.apid) == 0);
  assert(q.dequeue(out));
  assert(sharePriOf(out.apid) == 1);
  // 之後 tier1 全空、tier2 有 3 幀：連送 3 次都是 tier2
  for (int i = 0; i < 3; ++i) {
    assert(q.enqueue(ComPriority::P3, mkTyped(0x03, kShareT2, static_cast<uint32_t>(10 + i))));
  }
  const uint32_t lentBefore = q.tierEmptySlotLent(0);
  for (int i = 0; i < 3; ++i) {
    assert(q.dequeue(out));
    assert(sharePriOf(out.apid) == 3);
  }
  assert(q.tierEmptySlotLent(0) == lentBefore + 3);
  // 同時放入 P0 事件、P1 兩個不同 apid 各一幀、P2 狀態：
  // 份額位置仍在 2＝P1 的格子，P1 有兩幀（不同 apid，不合併）→ 序列必須是 P1,P1,P2，之後才回到 P0。
  // （若借出時份額位置前進會變 P2,P0,P1；若重設為 0 會變 P0,P1,P1）
  assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, 20)));
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, 21)));
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, 22)));
  assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, 23)));
  assert(q.dequeue(out));
  assert(sharePriOf(out.apid) == 1);
  assert(q.dequeue(out));
  assert(sharePriOf(out.apid) == 1);
  assert(q.dequeue(out));
  assert(sharePriOf(out.apid) == 2);
  // 再下一幀才回到 P0
  assert(q.dequeue(out));
  assert(sharePriOf(out.apid) == 0);
}

// 7. tier2 時槽借給 tier1 → 份額位置前進：序列 P0,P1,P1,P1,P2
void test_share_tier2_lent_advances_share_pos() {
  ComQueueCore q;
  shareSetup(q);
  uint32_t evtSeq = 0;
  for (int i = 0; i < 8; ++i) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  uint32_t p1aSeq = 0;
  uint32_t p1bSeq = 0;
  uint32_t p2Seq = 0;
  const uint8_t expect[5] = {0, 1, 1, 1, 2};
  ComFrame out{};
  for (int i = 0; i < 5; ++i) {
    assert(q.dequeue(out));
    assert(sharePriOf(out.apid) == expect[i]);
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, ++p1aSeq)));
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, ++p1bSeq)));
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
}

// 8. 借出時份額位置前進（防卡格）：前 10 次序列 P0,P0,P2,P0,P2,P0,P2,P0,P2,P2
void test_share_lend_advances_no_stuck_cell() {
  ComQueueCore q;
  shareSetup(q);
  uint32_t evtSeq = 0;
  for (int i = 0; i < 8; ++i) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  uint32_t p2Seq = 0;
  const uint8_t expect[10] = {0, 0, 2, 0, 2, 0, 2, 0, 2, 2};
  uint32_t p2Count = 0;
  ComFrame out{};
  for (int i = 0; i < 10; ++i) {
    assert(q.dequeue(out));
    const uint8_t pri = sharePriOf(out.apid);
    assert(pri == expect[i]);
    if (pri == 2) ++p2Count;
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
  assert(p2Count == 5);
  // 整體 100 次中 P2＝50（見測試 4）
  uint32_t cnt[3] = {0, 0, 0};
  for (int i = 0; i < 90; ++i) {
    assert(q.dequeue(out));
    const uint8_t pri = sharePriOf(out.apid);
    assert(pri == 0 || pri == 2);
    ++cnt[pri];
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
  assert(cnt[2] == 45);  // 前 10 次已 5 次，後 90 次再 45 次 → 共 50
}

// 9. 事件被延後計數
void test_share_event_delayed_count() {
  ComQueueCore q;
  shareSetup(q);
  // P0 預先放 8 筆事件（FIFO 序號 1..8）
  for (uint32_t s = 1; s <= 8; ++s) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, s)));
  }
  uint32_t p1aSeq = 0;
  uint32_t p1bSeq = 0;
  uint32_t p2Seq = 0;
  ComFrame out{};
  uint32_t p0Sent = 0;
  for (int i = 0; i < 25; ++i) {
    assert(q.dequeue(out));
    if (sharePriOf(out.apid) == 0) {
      ++p0Sent;
      assert(out.len == p0Sent);  // FIFO 序號 1..5
    }
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, ++p1aSeq)));
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, ++p1bSeq)));
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
  assert(p0Sent == 5);
  assert(q.shareSent(0) == 5);
  assert(q.eventShareDelayed(0) == 5);
  assert(q.eventShareDelayedTotal() == 5);
  assert(q.eventShareDelayed(1) == 0);
  assert(q.eventShareDelayed(2) == 0);
  assert(q.count(ComPriority::P0) == 3);  // 環內還剩 3 筆

  // P1 事件：在 P1 份額用完後排隊，驗證旗標（第一次被延後加一、之後不再加）
  ComQueueCore q2;
  shareSetup(q2);
  // 先讓份額位置走過 P1 的格子（P0 事件灌滿、P2 灌滿、P1 空）
  uint32_t evtSeq = 0;
  for (int i = 0; i < 8; ++i) {
    assert(q2.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  uint32_t p2Seq2 = 0;
  // 走 4 幀：pos0 P0、pos1 P1 空→借 P0、pos2 P1 空→借 P2、pos3 P1 空→借 P0；
  // 走完 4 幀後 pos=4（P2 的格子），P1 份額本週期已用完。
  for (int i = 0; i < 4; ++i) {
    assert(q2.dequeue(out));
    while (q2.count(ComPriority::P0) < 8) {
      assert(q2.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q2.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq2)));
  }
  // 現在 P1 排入一筆事件類（type 0x04），P1 份額已用完
  assert(q2.enqueue(ComPriority::P1, mkTyped(0x04, kShareP1A, 100)));
  const uint32_t d1Before = q2.eventShareDelayed(1);
  // 下一次 dequeue（pos4，owner P2）→ P1 事件被延後，計數加一並設旗標
  assert(q2.dequeue(out));
  assert(sharePriOf(out.apid) == 2);
  assert(q2.eventShareDelayed(1) == d1Before + 1);
  // 再下一次（pos0，owner P0）→ 旗標擋住，不再加
  while (q2.count(ComPriority::P0) < 8) {
    assert(q2.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  assert(q2.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq2)));
  assert(q2.dequeue(out));
  assert(sharePriOf(out.apid) == 0);
  assert(q2.eventShareDelayed(1) == d1Before + 1);
  // 再下一次（pos1，owner P1）→ 送出 P1 的 0x04 事件、清旗標，計數仍不變
  while (q2.count(ComPriority::P0) < 8) {
    assert(q2.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  assert(q2.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq2)));
  assert(q2.dequeue(out));
  assert(sharePriOf(out.apid) == 1);
  assert(out.type == 0x04);
  assert(out.len == 100);
  assert(q2.eventShareDelayed(1) == d1Before + 1);
  // 再走到 pos=4（份額已過）後排入第二筆 P1 事件 → 下一次 dequeue 後再加一
  // 目前 pos=2（P1 第二格）；走 2 幀到 pos=4
  for (int i = 0; i < 2; ++i) {
    while (q2.count(ComPriority::P0) < 8) {
      assert(q2.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q2.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq2)));
    assert(q2.dequeue(out));
  }
  assert(q2.enqueue(ComPriority::P1, mkTyped(0x04, kShareP1A, 200)));
  while (q2.count(ComPriority::P0) < 8) {
    assert(q2.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  assert(q2.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq2)));
  assert(q2.dequeue(out));
  assert(q2.eventShareDelayed(1) == d1Before + 2);

  // 分層或份額關閉時此計數保持 0
  ComQueueCore q3;
  for (uint8_t i = 0; i < 5; ++i) q3.setDepth(static_cast<ComPriority>(i), 16);
  assert(q3.configureTiers(4, 1));
  assert(q3.configureTierShares(0, 0, 0));
  uint32_t s3 = 0;
  for (; s3 < 8;) {
    ++s3;
    assert(q3.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, s3)));
  }
  for (int i = 0; i < 10; ++i) {
    assert(q3.dequeue(out));
    while (q3.count(ComPriority::P0) < 8) {
      assert(q3.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++s3)));
    }
    assert(q3.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, static_cast<uint32_t>(i + 1))));
  }
  assert(q3.eventShareDelayedTotal() == 0);

  // M14 補測：份額位置在 0（剛 configureTierShares(1,3,1) 後）時，
  // P1 排入事件類幀（0x04），但 P1 份額尚未用完 → 不得計入「事件被延後」。
  // 若把「份額已用完」條件拿掉（只要 ends[p]!=0 就判斷），這裡會誤計。
  ComQueueCore q4;
  shareSetup(q4);
  // 份額位置在 0（owner P0）。P0 有狀態幀、P1 排入一筆事件類幀。
  assert(q4.enqueue(ComPriority::P0, mkTyped(0x01, kShareP0Evt, 1)));
  assert(q4.enqueue(ComPriority::P1, mkTyped(0x04, kShareP1A, 2)));
  // 第一次 dequeue：owner P0 有幀 → 送 P0；此時 P1 份額尚未用完（pos 0 < endP1＝4）→ 不計
  assert(q4.dequeue(out));
  assert(sharePriOf(out.apid) == 0);
  assert(q4.eventShareDelayed(1) == 0);
  // 第二次 dequeue：pos1（owner P1）→ 送出 P1 的事件；仍不計
  assert(q4.dequeue(out));
  assert(sharePriOf(out.apid) == 1);
  assert(out.type == 0x04);
  assert(q4.eventShareDelayed(1) == 0);
  assert(q4.eventShareDelayedTotal() == 0);
}

// 10. 環滿丟最新、計帳不變
void test_share_ring_full_drop_newest() {
  ComQueueCore q;
  DropRec dr;
  q.setEventSink(&dr);
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 16);
  q.setDepth(ComPriority::P0, 8);
  assert(q.configureTiers(4, 1));
  assert(q.configureTierShares(1, 3, 1));
  // P0 預先放滿 8 筆事件（序號 1..8）
  for (uint32_t s = 1; s <= 8; ++s) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, s)));
  }
  assert(q.dropCount(ComPriority::P0) == 0);
  // 第 9 筆：環滿 → 拒收、丟最新
  assert(!q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, 9)));
  assert(q.dropCount(ComPriority::P0) == 1);
  assert(q.lastDropApid() == kShareP0Evt);
  assert(dr.apidEmits == 1);
  assert(dr.apidLastApid == kShareP0Evt);
  assert(dr.apidLastDropped == 1);
  // 該 apid 的 droppedFull＝1
  ComQueueCore::ApidStats st{};
  bool found = false;
  for (uint8_t i = 0; i < ComQueueCore::kMaxApidStats; ++i) {
    if (!q.apidStats(i, st)) continue;
    if (st.apid == kShareP0Evt) { found = true; break; }
  }
  assert(found);
  assert(st.droppedFull == 1);
  // 被丟的是第 9 筆：FIFO 前 8 筆依序送出（序號 1..8）
  uint32_t p1aSeq = 0;
  uint32_t p1bSeq = 0;
  uint32_t p2Seq = 0;
  ComFrame out{};
  uint32_t p0Sent = 0;
  for (int i = 0; i < 40 && p0Sent < 8; ++i) {
    assert(q.dequeue(out));
    if (sharePriOf(out.apid) == 0) {
      ++p0Sent;
      assert(out.len == p0Sent);
    }
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, ++p1aSeq)));
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, ++p1bSeq)));
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
  assert(p0Sent == 8);
  assert(q.dropCount(ComPriority::P0) == 1);
}

// 11. 舊行為不變（份額 (0,0,0)）
void test_share_disabled_legacy_behavior() {
  ComQueueCore q;
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 16);
  assert(q.configureTiers(4, 1));
  assert(q.configureTierShares(0, 0, 0));
  assert(!q.sharesEnabled());
  // P2 事件＋P1 狀態同時存在：tier1 先送 P2 事件（舊行為：跨優先層事件先送）
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, 1)));
  assert(q.enqueue(ComPriority::P2, mkTyped(0x02, kShareP2, 2)));
  ComFrame out{};
  assert(q.dequeue(out));
  assert(out.apid == kShareP2);
  assert(out.type == 0x02);
  // 測試 1 的灌法在 (0,0,0) 下 P1／P2 的狀態資料會被 P0 事件餓死（P1＝P2＝0）
  ComQueueCore q2;
  for (uint8_t i = 0; i < 5; ++i) q2.setDepth(static_cast<ComPriority>(i), 16);
  assert(q2.configureTiers(4, 1));
  assert(q2.configureTierShares(0, 0, 0));
  uint32_t evtSeq = 0;
  for (int i = 0; i < 8; ++i) {
    assert(q2.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  uint32_t p1aSeq = 0;
  uint32_t p1bSeq = 0;
  uint32_t p2Seq = 0;
  uint32_t cnt[3] = {0, 0, 0};
  for (int i = 0; i < 100; ++i) {
    assert(q2.dequeue(out));
    const uint8_t pri = sharePriOf(out.apid);
    if (pri <= 2) ++cnt[pri];
    while (q2.count(ComPriority::P0) < 8) {
      assert(q2.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q2.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, ++p1aSeq)));
    assert(q2.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, ++p1bSeq)));
    assert(q2.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
  assert(cnt[1] == 0);
  assert(cnt[2] == 0);
}

// 12. 份額設了但分層關閉：行為是嚴格優先；之後 configureTiers(4,1) 才生效，份額位置從 0 開始
void test_share_set_but_tiers_disabled() {
  ComQueueCore q;
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 16);
  assert(q.configureTiers(0, 0));
  assert(q.configureTierShares(1, 3, 1));
  assert(q.sharesEnabled());
  assert(!q.tiersEnabled());
  // 嚴格優先：P0 先於 P1 先於 P2
  assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, 1)));
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, 2)));
  assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, 3)));
  ComFrame out{};
  assert(q.dequeue(out));
  assert(sharePriOf(out.apid) == 0);
  assert(q.dequeue(out));
  assert(sharePriOf(out.apid) == 1);
  assert(q.dequeue(out));
  assert(sharePriOf(out.apid) == 2);
  // 之後 configureTiers(4,1) 才生效，份額位置從 0 開始（序列 P0,P1,P1,P1,P2）
  assert(q.configureTiers(4, 1));
  uint32_t evtSeq = 0;
  for (int i = 0; i < 8; ++i) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  uint32_t p1aSeq = 0;
  uint32_t p1bSeq = 0;
  uint32_t p2Seq = 0;
  const uint8_t expect[5] = {0, 1, 1, 1, 2};
  for (int i = 0; i < 5; ++i) {
    assert(q.dequeue(out));
    assert(sharePriOf(out.apid) == expect[i]);
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, ++p1aSeq)));
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, ++p1bSeq)));
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
}

// 13. 無效設定被拒絕
void test_share_invalid_config_rejected() {
  ComQueueCore q;
  DropRec dr;
  q.setEventSink(&dr);
  shareSetup(q);
  // 各種無效值皆回 false
  assert(!q.configureTierShares(1, 0, 0));
  assert(!q.configureTierShares(0, 3, 1));
  assert(!q.configureTierShares(1, 3, 0));
  assert(!q.configureTierShares(100, 100, 100));  // 總和 300（uint8_t 溢位會變 44）
  assert(!q.configureTierShares(255, 1, 1));
  assert(dr.shareRejA == 255 && dr.shareRejB == 1 && dr.shareRejC == 1);
  assert(!q.configureTierShares(1, 0, 1));
  assert(dr.shareRejA == 1 && dr.shareRejB == 0 && dr.shareRejC == 1);
  // 只有 p1 為 0（p0、p2 非 0）也必須拒絕：否則「p1Share == 0」條件被拿掉時會漏抓
  assert(!q.configureTierShares(1, 0, 1));
  assert(!q.configureTierShares(2, 0, 5));
  // 上述 (1,0,1) 與 (2,0,5) 被拒絕時通知參數正確（最後一組 2,0,5）
  assert(dr.shareRejA == 2 && dr.shareRejB == 0 && dr.shareRejC == 5);
  // 舊設定保留：重跑測試 1 的 20／60／20 仍成立
  uint32_t evtSeq = 0;
  for (int i = 0; i < 8; ++i) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  uint32_t p1aSeq = 0;
  uint32_t p1bSeq = 0;
  uint32_t p2Seq = 0;
  uint32_t cnt[3] = {0, 0, 0};
  ComFrame out{};
  for (int i = 0; i < 100; ++i) {
    assert(q.dequeue(out));
    const uint8_t pri = sharePriOf(out.apid);
    assert(pri <= 2);
    ++cnt[pri];
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, ++p1aSeq)));
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, ++p1bSeq)));
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
  assert(cnt[0] == 20);
  assert(cnt[1] == 60);
  assert(cnt[2] == 20);
  // onShareConfigRejected：7 組不同的無效值各通知一次（(1,0,1) 重複呼叫不重複通知）
  assert(dr.shareRejEmits == 7);
  assert(dr.shareRejA == 2 && dr.shareRejB == 0 && dr.shareRejC == 5);
  // 邊界：(85,85,85)＝255 接受、(86,85,85)＝256 拒絕
  assert(q.configureTierShares(85, 85, 85));
  assert(q.tierShare(0) == 85 && q.tierShare(1) == 85 && q.tierShare(2) == 85);
  assert(!q.configureTierShares(86, 85, 85));
  assert(q.tierShare(0) == 85 && q.tierShare(1) == 85 && q.tierShare(2) == 85);
}

// 14. 拒絕事件去重
void test_share_reject_event_dedup() {
  ComQueueCore q;
  DropRec dr;
  q.setEventSink(&dr);
  assert(q.configureTiers(4, 1));
  assert(q.configureTierShares(1, 3, 1));
  assert(dr.shareRejEmits == 0);
  // 同一組無效值連呼 3 次只通知 1 次
  assert(!q.configureTierShares(1, 0, 0));
  assert(!q.configureTierShares(1, 0, 0));
  assert(!q.configureTierShares(1, 0, 0));
  assert(dr.shareRejEmits == 1);
  assert(dr.shareRejA == 1 && dr.shareRejB == 0 && dr.shareRejC == 0);
  // 換一組無效值再通知 1 次
  assert(!q.configureTierShares(0, 3, 1));
  assert(dr.shareRejEmits == 2);
  assert(dr.shareRejA == 0 && dr.shareRejB == 3 && dr.shareRejC == 1);
  // 中間插入一次有效設定後，再用第一組無效值會重新通知
  assert(q.configureTierShares(1, 3, 1));
  assert(!q.configureTierShares(1, 0, 0));
  assert(dr.shareRejEmits == 3);
  // (0,0,0) 成功也清除記憶
  assert(q.configureTierShares(0, 0, 0));
  assert(!q.configureTierShares(1, 0, 0));
  assert(dr.shareRejEmits == 4);
  // 沒有設 sink 時不當機
  ComQueueCore q2;
  assert(!q2.configureTierShares(1, 0, 0));

  // M11 補測：有效設定必須清除「上次被拒絕」記錄 → 同一組壞值要重新通知。
  // 拒絕 (0,3,1) → 有效 (1,3,1) → 再拒絕 (0,3,1)（同一組）必須再通知一次。
  ComQueueCore q3;
  DropRec dr3;
  q3.setEventSink(&dr3);
  assert(q3.configureTiers(4, 1));
  assert(q3.configureTierShares(1, 3, 1));
  assert(dr3.shareRejEmits == 0);
  assert(!q3.configureTierShares(0, 3, 1));
  assert(dr3.shareRejEmits == 1);
  assert(dr3.shareRejA == 0 && dr3.shareRejB == 3 && dr3.shareRejC == 1);
  // 有效設定（清除被拒絕記錄）
  assert(q3.configureTierShares(1, 3, 1));
  // 再拒絕同一組 (0,3,1)：必須再通知一次（若有效分支沒清 m_shareRejValid，這裡不會通知）
  assert(!q3.configureTierShares(0, 3, 1));
  assert(dr3.shareRejEmits == 2);
  assert(dr3.shareRejA == 0 && dr3.shareRejB == 3 && dr3.shareRejC == 1);
  // (0,0,0) 段也重用「上一次被拒絕的那一組」：先拒絕 (0,3,1)、再 (0,0,0) 成功、再拒絕 (0,3,1) 要再通知
  assert(q3.configureTierShares(0, 0, 0));
  assert(!q3.configureTierShares(0, 3, 1));
  assert(dr3.shareRejEmits == 3);
  assert(dr3.shareRejA == 0 && dr3.shareRejB == 3 && dr3.shareRejC == 1);
}

// 15. configureTierShares 與 configureTiers 互不干擾
void test_share_and_tiers_independent() {
  ComQueueCore q;
  DropRec dr;
  q.setEventSink(&dr);
  assert(q.configureTiers(4, 1));
  assert(q.configureTierShares(1, 3, 1));
  // 份額被拒絕時 tier1Slots／tier2Slots 不變、tiersEnabled 不變
  assert(!q.configureTierShares(1, 0, 0));
  assert(q.tier1Slots() == 4);
  assert(q.tier2Slots() == 1);
  assert(q.tiersEnabled());
  assert(q.tierShare(0) == 1 && q.tierShare(1) == 3 && q.tierShare(2) == 1);
  // configureTiers 被拒絕時份額設定不變
  assert(!q.configureTiers(0, 5));
  assert(q.tierShare(0) == 1 && q.tierShare(1) == 3 && q.tierShare(2) == 1);
  assert(q.sharesEnabled());
  // 各自的去重記錄互相獨立
  const int tierRejBefore = dr.tierRejEmits;
  const int shareRejBefore = dr.shareRejEmits;
  assert(!q.configureTiers(0, 5));  // 同一組 tier 壞值：不再通知
  assert(dr.tierRejEmits == tierRejBefore);
  assert(!q.configureTierShares(1, 0, 0));  // 同一組 share 壞值：不再通知
  assert(dr.shareRejEmits == shareRejBefore);
  assert(!q.configureTierShares(0, 3, 1));  // 不同組 share 壞值：通知
  assert(dr.shareRejEmits == shareRejBefore + 1);
  assert(dr.tierRejEmits == tierRejBefore);  // tier 去重不受影響
}

// 16. 重設歸零：跑 3 幀讓份額位置到 3，再次呼叫同一組有效 configureTierShares(1,3,1)：下一個序列從 P0 開始
void test_share_reconfigure_resets_pos() {
  ComQueueCore q;
  shareSetup(q);
  uint32_t evtSeq = 0;
  for (int i = 0; i < 8; ++i) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  uint32_t p1aSeq = 0;
  uint32_t p1bSeq = 0;
  uint32_t p2Seq = 0;
  ComFrame out{};
  for (int i = 0; i < 3; ++i) {
    assert(q.dequeue(out));
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, ++p1aSeq)));
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, ++p1bSeq)));
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
  // 再次呼叫同一組有效值 → 位置歸零
  assert(q.configureTierShares(1, 3, 1));
  // 下一個序列從 P0 開始
  const uint8_t expect[5] = {0, 1, 1, 1, 2};
  for (int i = 0; i < 5; ++i) {
    assert(q.dequeue(out));
    assert(sharePriOf(out.apid) == expect[i]);
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, ++p1aSeq)));
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, ++p1bSeq)));
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
}

// 17. tier 4:1 與既有時槽測試不退化：以份額為參數的 helper，分別以 (0,0,0) 與 (1,3,1) 跑
void helper_tier_ratio_4_1(uint8_t s0, uint8_t s1, uint8_t s2) {
  ComQueueCore q;
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 16);
  assert(q.configureTiers(4, 1));
  assert(q.configureTierShares(s0, s1, s2));
  uint32_t seq = 0;
  auto refill = [&]() {
    for (uint8_t p = 0; p < 3; ++p) {
      (void)q.enqueue(static_cast<ComPriority>(p), mkTyped(0x03, static_cast<uint16_t>(0x100 + p), ++seq));
    }
    for (uint8_t p = 3; p < 5; ++p) {
      (void)q.enqueue(static_cast<ComPriority>(p), mkTyped(0x03, static_cast<uint16_t>(0x200 + p), ++seq));
    }
  };
  for (int round = 0; round < 4; ++round) refill();
  uint32_t t1 = 0;
  uint32_t t2 = 0;
  ComFrame out{};
  for (int i = 0; i < 100; ++i) {
    assert(q.dequeue(out));
    const uint8_t pri = static_cast<uint8_t>(out.apid >= 0x200 ? 3 : 0);
    if (pri == 0) ++t1; else ++t2;
    refill();
  }
  assert(t1 == 80);
  assert(t2 == 20);
  assert(q.tierSent(0) == 80);
  assert(q.tierSent(1) == 20);
}

void helper_lent_slot_does_not_burn_tier1(uint8_t s0, uint8_t s1, uint8_t s2) {
  ComQueueCore q;
  assert(q.configureTiers(4, 1));
  assert(q.configureTierShares(s0, s1, s2));
  for (int i = 0; i < 4; ++i) {
    assert(q.enqueue(ComPriority::P4, mkTyped(0x03, static_cast<uint16_t>(0x400 + i), 20)));
    ComFrame o{};
    assert(q.dequeue(o));  // tier1 空 → 借給 tier2
  }
  assert(q.tierEmptySlotLent(0) == 4u);
  assert(q.enqueue(ComPriority::P4, mkTyped(0x03, 0x410, 20)));
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, 0x011, 20)));
  ComFrame o{};
  assert(q.dequeue(o));
  assert(o.apid == 0x011);
}

void helper_tier2_lent_slot_advances(uint8_t s0, uint8_t s1, uint8_t s2) {
  ComQueueCore q;
  assert(q.configureTiers(4, 1));
  assert(q.configureTierShares(s0, s1, s2));
  ComFrame o{};
  for (int i = 0; i < 4; ++i) {
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, static_cast<uint16_t>(0x100 + i), 20)));
    assert(q.dequeue(o));  // 4 個 tier1 時槽，位置 → tier2 時槽
  }
  assert(q.tierEmptySlotLent(1) == 0u);
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, 0x120, 20)));
  assert(q.dequeue(o));  // tier2 的時槽，tier2 空 → 借給 tier1
  assert(o.apid == 0x120);
  assert(q.tierEmptySlotLent(1) == 1u);
  assert(q.enqueue(ComPriority::P4, mkTyped(0x03, 0x400, 20)));
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, 0x121, 20)));
  assert(q.dequeue(o));
  assert(o.apid == 0x121);
}

void test_share_existing_slot_tests_no_regression() {
  // 份額關閉（舊行為）
  helper_tier_ratio_4_1(0, 0, 0);
  helper_lent_slot_does_not_burn_tier1(0, 0, 0);
  helper_tier2_lent_slot_advances(0, 0, 0);
  // 份額開啟
  helper_tier_ratio_4_1(1, 3, 1);
  helper_lent_slot_does_not_burn_tier1(1, 3, 1);
  helper_tier2_lent_slot_advances(1, 3, 1);
}

// 18. test_concurrent_enqueue_with_mutex 在份額開啟時再跑一份
void test_share_concurrent_enqueue_with_mutex() {
  ComQueueCore q;
  for (uint8_t i = 0; i < 5; ++i) q.setDepth(static_cast<ComPriority>(i), 16);
  assert(q.configureTiers(4, 1));
  assert(q.configureTierShares(1, 3, 1));
  assert(q.setMaxPktsPerRun(4));
  std::mutex guard;
  std::atomic<bool> start{false};
  std::atomic<int> enqueued{0};

  auto producer = [&](uint32_t base) {
    while (!start.load()) { /* spin */ }
    for (int i = 0; i < 40; ++i) {
      ComFrame f = mkTyped(0x01, static_cast<uint16_t>(base + static_cast<uint32_t>(i)), static_cast<uint32_t>(i + 1));
      std::lock_guard<std::mutex> lock(guard);
      if (q.enqueue(ComPriority::P1, f)) ++enqueued;
    }
  };

  std::thread t0(producer, 0x111);
  std::thread t1(producer, 0x112);
  start.store(true);
  t0.join();
  t1.join();

  uint32_t got = 0;
  ComFrame buf[8]{};
  for (int round = 0; round < 50; ++round) {
    std::lock_guard<std::mutex> lock(guard);
    uint8_t n = q.runEmit(false, buf, 8);
    assert(n <= q.maxPktsPerRun());
    got += n;
    if (n == 0 && q.queuedTotal() == 0) break;
  }
  // 分層啟用時狀態資料只留最新，enqueued 含被覆蓋的；送出數 ≤ enqueued
  assert(got <= static_cast<uint32_t>(enqueued.load()));
  assert(q.queuedTotal() == 0);
}

// M17 補測：P1 有 apid A、B，P2 有 apid C，三者交錯（各優先層 apid 游標獨立）
void test_share_per_pri_apid_cursor_independent() {
  ComQueueCore q;
  shareSetup(q);
  uint32_t evtSeq = 0;
  for (int i = 0; i < 8; ++i) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  uint32_t p1aSeq = 0;
  uint32_t p1bSeq = 0;
  uint32_t p2Seq = 0;
  uint32_t p1a = 0;
  uint32_t p1b = 0;
  uint32_t p2 = 0;
  ComFrame out{};
  for (int i = 0; i < 100; ++i) {
    assert(q.dequeue(out));
    if (out.apid == kShareP1A) ++p1a;
    if (out.apid == kShareP1B) ++p1b;
    if (out.apid == kShareP2) ++p2;
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1A, ++p1aSeq)));
    assert(q.enqueue(ComPriority::P1, mkTyped(0x01, kShareP1B, ++p1bSeq)));
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
  // P1 兩個 apid 各 30（依 apid 輪流）；P2 一個 apid 20
  assert(p1a == 30);
  assert(p1b == 30);
  assert(p2 == 20);
}

// M20 補測：setDepth 清環時清事件旗標 → 隊首事件已被計過、清空、再灌事件，計數應再加一
void test_share_setdepth_clears_evt_mark() {
  ComQueueCore q;
  shareSetup(q);
  // 先讓份額位置走過 P1 的格子（P0 事件灌滿、P2 灌滿、P1 空）
  uint32_t evtSeq = 0;
  for (int i = 0; i < 8; ++i) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  uint32_t p2Seq = 0;
  ComFrame out{};
  // 走 4 幀到 pos=4（P2 的格子），P1 份額本週期已用完
  for (int i = 0; i < 4; ++i) {
    assert(q.dequeue(out));
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  }
  // P1 排入事件，下一次 dequeue（pos4，owner P2）→ 被延後一次（旗標設起，事件尚未送出）
  assert(q.enqueue(ComPriority::P1, mkTyped(0x04, kShareP1A, 100)));
  while (q.count(ComPriority::P0) < 8) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  assert(q.dequeue(out));
  assert(sharePriOf(out.apid) == 2);
  const uint32_t d1 = q.eventShareDelayed(1);
  assert(d1 == 1);
  // setDepth 清 P1 環（清旗標，事件被丟棄）
  assert(q.setDepth(ComPriority::P1, 16));
  assert(q.count(ComPriority::P1) == 0);
  // 此時 pos=0；P1 空著走 4 幀回到 pos=4（P1 份額已過），再灌 P1 事件
  //（若先灌，pos1 時 P1 會在自己的份額內直接送出，不會被延後）
  for (int i = 0; i < 4; ++i) {
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
    assert(q.dequeue(out));
    assert(sharePriOf(out.apid) != 1);
  }
  assert(q.enqueue(ComPriority::P1, mkTyped(0x04, kShareP1A, 200)));
  // 下一次 dequeue（pos4，owner P2）→ 新事件被延後，計數再加一（若旗標沒清，計數不會動）
  while (q.count(ComPriority::P0) < 8) {
    assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
  }
  assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  assert(q.dequeue(out));
  assert(q.eventShareDelayed(1) == d1 + 1);
}

}  // namespace

static int ComQueueLegacyMain() {
  test_fifo_same_tier();
  test_cross_priority();
  test_p0_drop_newest_keeps_earliest();
  test_p0_gnss_latest_only();
  test_p0_full_events_vs_gnss();
  test_p1_drop_newest();
  test_high_water_monotonic();
  test_link_busy_hold();
  test_drop_event_rate_limit();
  test_strict_priority_fifo();
  test_max_pkts_per_run_cap();
  test_max_pkts_priority_across_runs();
  test_concurrent_enqueue_with_mutex();
  std::printf("ComQueueHostTest: all 13 tests passed\n");
  return 0;
}

static int ComQueueTierMain() {
  test_tier_ratio_4_1();
  test_tier_work_conserving();
  test_tier_apid_round_robin();
  test_tier_event_guaranteed();
  test_tier_auto_latest_only();
  test_tier_reject_malformed();
  test_tier_disabled_legacy();
  test_tier_repro_bench();
  test_tier_apid_stats_and_payload();
  std::printf("ComQueueHostTest: all 9 tier tests passed\n");
  return 0;
}

static int ComQueueReviewMain() {
  test_review_other_types_not_starved();
  test_review_file_after_tlm_in_tier2();
  test_review_configure_tiers_rejects_single_zero();
  test_review_lent_slot_does_not_burn_tier1();
  test_review_tier2_lent_slot_advances();
  test_review_tier_config_rejected_event();
  std::printf("ComQueueHostTest: all 6 review tests passed\n");
  return 0;
}

static int ComQueueApidDropMain() {
  test_apid_drop_event_on_full();
  test_apid_drop_event_throttle();
  test_apid_drop_event_malformed();
  test_apid_drop_event_no_sink();
  std::printf("ComQueueHostTest: all 4 apid-drop tests passed\n");
  return 0;
}

static int ComQueueShareMain() {
  test_share_p0_flood_p1_p2_protected();
  test_share_p0_flood_with_tier2_full();
  test_share_p0_idle_lent_to_p1_p2();
  test_share_p1_idle_lent();
  test_share_p2_idle_lent();
  test_share_tier1_empty_lends_to_tier2_no_advance();
  test_share_tier2_lent_advances_share_pos();
  test_share_lend_advances_no_stuck_cell();
  test_share_event_delayed_count();
  test_share_ring_full_drop_newest();
  test_share_disabled_legacy_behavior();
  test_share_set_but_tiers_disabled();
  test_share_invalid_config_rejected();
  test_share_reject_event_dedup();
  test_share_and_tiers_independent();
  test_share_reconfigure_resets_pos();
  test_share_existing_slot_tests_no_regression();
  test_share_concurrent_enqueue_with_mutex();
  test_share_per_pri_apid_cursor_independent();
  test_share_setdepth_clears_evt_mark();
  std::printf("ComQueueHostTest: all 20 share tests passed\n");
  return 0;
}

// ======================================================================
// 審查 3（首席變異測試找到的缺口）：拒絕事件去重逐欄位比對、成功設定後重新武裝、
// 事件延後旗標在分層開關後不殘留、舊路徑 apid 游標與份額游標互不共用
// ======================================================================

// R3-1. configureTiers 拒絕事件：去重要逐欄位比對（只差 tier1、只差 tier2 都算新的一組），
//       成功設定（含 (0,0) 關閉）後同一組壞值要重新通知。
//       殺：只比 tier1 不比 tier2、只比 tier2 不比 tier1、成功後不清去重記憶。
void test_review3_tier_reject_dedupe_fields() {
  ComQueueCore q;
  DropRec dr;
  q.setEventSink(&dr);
  assert(!q.configureTiers(0, 5));
  assert(dr.tierRejEmits == 1);
  // 只差 tier2（tier1 同為 0）→ 新的一組
  assert(!q.configureTiers(0, 6));
  assert(dr.tierRejEmits == 2 && dr.tierRejA == 0 && dr.tierRejB == 6);
  // 只差 tier1（tier2 同為 6 以外的 0）：(5,0) → (6,0)
  assert(!q.configureTiers(5, 0));
  assert(dr.tierRejEmits == 3);
  assert(!q.configureTiers(6, 0));
  assert(dr.tierRejEmits == 4 && dr.tierRejA == 6 && dr.tierRejB == 0);
  // 總和超過 255：只差 tier1、只差 tier2
  assert(!q.configureTiers(200, 100));
  assert(dr.tierRejEmits == 5);
  assert(!q.configureTiers(201, 100));
  assert(dr.tierRejEmits == 6 && dr.tierRejA == 201 && dr.tierRejB == 100);
  assert(!q.configureTiers(201, 101));
  assert(dr.tierRejEmits == 7 && dr.tierRejA == 201 && dr.tierRejB == 101);
  // 同一組不重複
  assert(!q.configureTiers(201, 101));
  assert(dr.tierRejEmits == 7);

  // 有效設定後，「上一次被拒絕的那一組」要重新通知（記憶被清除）
  ComQueueCore q2;
  DropRec d2;
  q2.setEventSink(&d2);
  assert(!q2.configureTiers(0, 5));
  assert(d2.tierRejEmits == 1);
  assert(q2.configureTiers(3, 2));
  assert(!q2.configureTiers(0, 5));
  assert(d2.tierRejEmits == 2);
  // (0,0) 關閉成功也要清記憶
  assert(q2.configureTiers(0, 0));
  assert(!q2.configureTiers(0, 5));
  assert(d2.tierRejEmits == 3);
}

// R3-2. configureTierShares 拒絕事件：三個欄位各自單獨不同都算新的一組。
//       殺：只比 p0、只比 p1、只比 p2 的任何一種缺漏比對。
void test_review3_share_reject_dedupe_fields() {
  ComQueueCore q;
  DropRec dr;
  q.setEventSink(&dr);
  assert(q.configureTiers(4, 1));
  assert(!q.configureTierShares(1, 0, 5));
  assert(dr.shareRejEmits == 1);
  // 只差 p0
  assert(!q.configureTierShares(2, 0, 5));
  assert(dr.shareRejEmits == 2 && dr.shareRejA == 2 && dr.shareRejB == 0 && dr.shareRejC == 5);
  // 只差 p2
  assert(!q.configureTierShares(2, 0, 6));
  assert(dr.shareRejEmits == 3 && dr.shareRejA == 2 && dr.shareRejB == 0 && dr.shareRejC == 6);
  // 只差 p1（p0 為 0 才會無效）
  assert(!q.configureTierShares(0, 1, 6));
  assert(dr.shareRejEmits == 4);
  assert(!q.configureTierShares(0, 2, 6));
  assert(dr.shareRejEmits == 5 && dr.shareRejA == 0 && dr.shareRejB == 2 && dr.shareRejC == 6);
  // 總和超過 255：只差 p0／p1／p2
  assert(!q.configureTierShares(100, 100, 100));
  assert(dr.shareRejEmits == 6);
  assert(!q.configureTierShares(101, 100, 100));
  assert(dr.shareRejEmits == 7);
  assert(!q.configureTierShares(101, 101, 100));
  assert(dr.shareRejEmits == 8);
  assert(!q.configureTierShares(101, 101, 101));
  assert(dr.shareRejEmits == 9 && dr.shareRejA == 101 && dr.shareRejB == 101 && dr.shareRejC == 101);
  // 同一組不重複
  assert(!q.configureTierShares(101, 101, 101));
  assert(dr.shareRejEmits == 9);
  // 有效設定後同一組壞值要重新通知
  assert(q.configureTierShares(1, 3, 1));
  assert(!q.configureTierShares(101, 101, 101));
  assert(dr.shareRejEmits == 10);
  // 被拒絕期間保留舊設定
  assert(q.tierShare(0) == 1 && q.tierShare(1) == 3 && q.tierShare(2) == 1);
}

// R3-3. 事件延後旗標不得在分層開關之後殘留：
//       旗標已設起（P1 隊首事件已被計過一次）→ 分層關閉、事件由舊的嚴格優先路徑送出（不經份額路徑，
//       不會清旗標）→ 分層重新啟用 → 新的隊首事件第一次被延後時，計數必須再加一。
//       （修正前旗標殘留為 true，這次延後不會被計。）
void test_review3_evt_mark_cleared_on_tier_toggle() {
  ComQueueCore q;
  shareSetup(q);
  uint32_t evtSeq = 0;
  uint32_t p2Seq = 0;
  ComFrame out{};
  auto topUp = [&]() {
    while (q.count(ComPriority::P0) < 8) {
      assert(q.enqueue(ComPriority::P0, mkTyped(0x02, kShareP0Evt, ++evtSeq)));
    }
    assert(q.enqueue(ComPriority::P2, mkTyped(0x01, kShareP2, ++p2Seq)));
  };
  // P0 灌滿、P2 灌滿、P1 空：走 4 幀到 pos=4（P1 份額已用完）
  for (int i = 0; i < 4; ++i) {
    topUp();
    assert(q.dequeue(out));
  }
  // P1 排入事件類幀；下一次 dequeue（owner＝P2）→ 被延後，旗標設起
  assert(q.enqueue(ComPriority::P1, mkTyped(0x04, kShareP1A, 100)));
  topUp();
  assert(q.dequeue(out));
  assert(sharePriOf(out.apid) == 2);
  assert(q.eventShareDelayed(1) == 1);
  // 關閉分層：嚴格優先把 P0 事件、再把 P1 事件送完（舊路徑不碰旗標）
  assert(q.configureTiers(0, 0));
  bool sawP1Evt = false;
  for (int i = 0; i < 20 && !sawP1Evt; ++i) {
    assert(q.dequeue(out));
    if (out.apid == kShareP1A && out.type == 0x04) sawP1Evt = true;
  }
  assert(sawP1Evt);
  assert(q.eventShareDelayed(1) == 1);  // 舊路徑不計數
  // 重新啟用分層（份額維持啟用，份額位置維持上次的 0）：先清掉 P0 事件，讓 P1 空著走到 pos=4
  assert(q.configureTiers(4, 1));
  for (int i = 0; i < 4; ++i) {
    topUp();
    assert(q.dequeue(out));
    assert(sharePriOf(out.apid) != 1);
  }
  assert(q.enqueue(ComPriority::P1, mkTyped(0x04, kShareP1A, 200)));
  topUp();
  assert(q.dequeue(out));
  assert(sharePriOf(out.apid) == 2);
  assert(q.eventShareDelayed(1) == 2);  // 新事件第一次被延後，必須再計一次
}

// R3-4. 舊路徑（tier 游標）與份額路徑（P0～P2 游標）互不共用：
//       份額路徑先把 P0、P1 的 apid 游標推到 0x101／0x301，關閉份額後舊路徑的第一次輪流必須從頭開始。
//       殺：舊路徑游標槽搬到 2／3（與份額游標共用）的變異。
void test_review3_legacy_cursor_independent_of_share_cursor() {
  ComQueueCore q;
  shareSetup(q);
  ComFrame out{};
  // 份額路徑：pos0 owner＝P0 → 送 P0 狀態 0x101（P0 游標＝0x101）
  assert(q.enqueue(ComPriority::P0, mkTyped(0x01, 0x101, 20)));
  assert(q.dequeue(out));
  assert(out.apid == 0x101);
  // pos1 owner＝P1 → 送 P1 狀態 0x301（P1 游標＝0x301）
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, 0x301, 20)));
  assert(q.dequeue(out));
  assert(out.apid == 0x301);
  // 關閉份額（分層維持）→ 舊路徑。tier 時槽位置此時＝2（tier1 的格子）
  assert(q.configureTierShares(0, 0, 0));
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, 0x100, 20)));
  assert(q.enqueue(ComPriority::P1, mkTyped(0x01, 0x102, 20)));
  assert(q.enqueue(ComPriority::P3, mkTyped(0x01, 0x300, 20)));
  assert(q.enqueue(ComPriority::P3, mkTyped(0x01, 0x302, 20)));
  // tier1 舊路徑游標尚未使用：先送最小 apid 0x100，再 0x102（若與 P0 游標 0x101 共用，第一幀會是 0x102）
  assert(q.dequeue(out));
  assert(out.apid == 0x100);
  assert(q.dequeue(out));
  assert(out.apid == 0x102);
  // tier 時槽位置到 4＝tier2 的格子：tier2 舊路徑游標尚未使用 → 0x300
  //（若與 P1 游標 0x301 共用，會先送 0x302）
  assert(q.dequeue(out));
  assert(out.apid == 0x300);
}

static int ComQueueReview3Main() {
  test_review3_tier_reject_dedupe_fields();
  test_review3_share_reject_dedupe_fields();
  test_review3_evt_mark_cleared_on_tier_toggle();
  test_review3_legacy_cursor_independent_of_share_cursor();
  std::printf("ComQueueHostTest: all 4 review3 tests passed\n");
  return 0;
}

// 真 F´ UT（gtest，ctest 會跑）；-DHOST_TEST_MAIN 時仍可用舊的 run_host_tests.sh 快速自測
#ifdef HOST_TEST_MAIN
int main() {
  const int rc = ComQueueLegacyMain();
  if (rc != 0) return rc;
  const int rc2 = ComQueueTierMain();
  if (rc2 != 0) return rc2;
  const int rc3 = ComQueueApidDropMain();
  if (rc3 != 0) return rc3;
  const int rc4 = ComQueueReviewMain();
  if (rc4 != 0) return rc4;
  const int rc5 = ComQueueShareMain();
  if (rc5 != 0) return rc5;
  return ComQueueReview3Main();
}
#else
#include <gtest/gtest.h>
TEST(Wireless, ComQueueHostSuite) { ASSERT_EQ(0, ComQueueLegacyMain()); }
TEST(Wireless, ComQueueTierSuite) { ASSERT_EQ(0, ComQueueTierMain()); }
TEST(Wireless, ComQueueApidDropSuite) { ASSERT_EQ(0, ComQueueApidDropMain()); }
TEST(Wireless, ComQueueReviewSuite) { ASSERT_EQ(0, ComQueueReviewMain()); }
TEST(Wireless, ComQueueShareSuite) { ASSERT_EQ(0, ComQueueShareMain()); }
TEST(Wireless, ComQueueReview3Suite) { ASSERT_EQ(0, ComQueueReview3Main()); }
#endif
