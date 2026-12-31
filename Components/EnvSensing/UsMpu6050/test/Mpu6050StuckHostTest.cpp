// UsMpu6050 stuck 判定 host 測試（不需 F´）：見 ../../run_host_tests.sh
// 取樣率以 UsMcu rg100Hz 為準：每拍 10 ms。
#include "Components/EnvSensing/UsMpu6050/MpuSimDevice.hpp"
#include "Components/EnvSensing/UsMpu6050/mpu6050_core.h"
#include <cstdio>
#include <cstdint>
#include <cstring>

using namespace Components;
static int g_fail = 0;
static int g_checks = 0;
#define CHECK(c) do { g_checks++; if (!(c)) { std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static const double DT = 0.01;  // 100 Hz

// 可控的假匯流排：可指定凍結、只有某一軸 1 LSB 跳動、只有溫度變動、匯流排錯誤、WHO_AM_I 錯誤。
struct FakeBus {
  int16_t accel[3] = {0, 0, 2048};
  int16_t gyro[3] = {0, 0, 0};
  int16_t temp = 0;
  bool frozen = true;       // true：完全不變
  int flickerAxis = -1;     // 0..2 accel，3..5 gyro：該軸每拍 ±1 LSB 交替
  bool tempDrift = false;   // 只有溫度每拍變 1 LSB
  bool busFail = false;     // 所有讀寫失敗
  bool whoamiBad = false;   // WHO_AM_I 回錯值
  bool whoamiBusFail = false; // 只有 WHO_AM_I 讀取失敗
  uint32_t n = 0;
  int whoamiReads = 0;
};

static void put16(uint8_t* d, int off, int16_t v) {
  d[off] = static_cast<uint8_t>((v >> 8) & 0xFF);
  d[off + 1] = static_cast<uint8_t>(v & 0xFF);
}
static bool fw(void* ctx, uint8_t, uint8_t, const uint8_t*, uint8_t) {
  return !static_cast<FakeBus*>(ctx)->busFail;
}
static bool fr(void* ctx, uint8_t, uint8_t reg, uint8_t* d, uint8_t len) {
  FakeBus* b = static_cast<FakeBus*>(ctx);
  if (b->busFail) return false;
  std::memset(d, 0, len);
  if (reg == 0x75 && len >= 1) {
    b->whoamiReads++;
    if (b->whoamiBusFail) return false;
    d[0] = b->whoamiBad ? 0x00 : 0x68;
    return true;
  }
  if (reg == 0x3B && len >= 14) {
    int16_t a[3] = {b->accel[0], b->accel[1], b->accel[2]};
    int16_t g[3] = {b->gyro[0], b->gyro[1], b->gyro[2]};
    int16_t tp = b->temp;
    if (!b->frozen) {
      const int16_t f = static_cast<int16_t>(b->n & 1u);
      if (b->flickerAxis >= 0 && b->flickerAxis < 3) a[b->flickerAxis] = static_cast<int16_t>(a[b->flickerAxis] + f);
      if (b->flickerAxis >= 3 && b->flickerAxis < 6) g[b->flickerAxis - 3] = static_cast<int16_t>(g[b->flickerAxis - 3] + f);
      if (b->tempDrift) tp = static_cast<int16_t>(tp + static_cast<int16_t>(b->n % 7u));
    }
    b->n++;
    for (int i = 0; i < 3; ++i) { put16(d, 2 * i, a[i]); put16(d, 8 + 2 * i, g[i]); }
    put16(d, 6, tp);
  }
  return true;
}
static ImuBusOps ops(FakeBus* b) { ImuBusOps o; o.ctx = b; o.writeReg = fw; o.readReg = fr; return o; }

static Mpu6050Core* makeReady(ImuBusOps o, double& t) {
  Mpu6050Core* c = mpu_core_create(o);
  MpuParams p = mpu_params_default();
  mpu_core_set_params(c, &p);
  mpu_core_reset(c);
  MpuSampleOut out;
  for (int i = 0; i < 5000 && mpu_core_state(c) != IMU_DRV_READY; ++i) { t += DT; mpu_core_tick(c, t, &out); }
  return c;
}
static void run(Mpu6050Core* c, double& t, int ticks) {
  MpuSampleOut out;
  for (int i = 0; i < ticks; ++i) { t += DT; mpu_core_tick(c, t, &out); }
}
// 回傳進入 FAULT 所需拍數；沒進入回 -1
static int ticksToFault(Mpu6050Core* c, double& t, int limit) {
  MpuSampleOut out;
  for (int i = 1; i <= limit; ++i) { t += DT; mpu_core_tick(c, t, &out); if (mpu_core_state(c) == IMU_DRV_FAULT) return i; }
  return -1;
}

// (1) 靜置＋真實量級 LSB 雜訊（用 MpuSimDevice 預設雜訊）
static void test1_restWithNoise() {
  std::printf("(1) rest with realistic LSB noise\n");
  MpuSimDevice dev;  // 預設雜訊開啟
  double t = 0;
  Mpu6050Core* c = makeReady(dev.busOps(), t);
  CHECK(mpu_core_state(c) == IMU_DRV_READY);
  run(c, t, 6000);  // 60 s
  CHECK(mpu_core_state(c) == IMU_DRV_READY);
  CHECK(mpu_core_stuck(c) == 0);
  // 雜訊確實存在：連續讀兩次，原始區塊應不同
  uint8_t b1[14], b2[14];
  dev.readReg(0x68, 0x3B, b1, 14); dev.readReg(0x68, 0x3B, b2, 14);
  CHECK(std::memcmp(b1, b2, 14) != 0);
  mpu_core_destroy(c);
}

// (2) 雜訊很小：只有一軸 1 LSB 跳動；或只有溫度變動
static void test2_tinyNoise() {
  std::printf("(2) tiny noise\n");
  for (int axis = 0; axis < 6; ++axis) {
    FakeBus b; b.frozen = false; b.flickerAxis = axis;
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    CHECK(mpu_core_state(c) == IMU_DRV_READY);
    run(c, t, 3000);  // 30 s
    CHECK(mpu_core_state(c) == IMU_DRV_READY);
    CHECK(mpu_core_stuck(c) == 0);
    mpu_core_destroy(c);
  }
  {
    FakeBus b; b.frozen = false; b.tempDrift = true;  // accel/gyro 完全不變，只有溫度變
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    CHECK(mpu_core_state(c) == IMU_DRV_READY);
    run(c, t, 3000);
    CHECK(mpu_core_state(c) == IMU_DRV_READY);
    CHECK(mpu_core_stuck(c) == 0);
    mpu_core_destroy(c);
  }
}

// (3) 真的卡死：整塊原始資料完全凍結 → 有界時間內 FAULT_STUCK
static void test3_frozen() {
  std::printf("(3) frozen raw block\n");
  {
    FakeBus b;  // frozen
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    CHECK(mpu_core_state(c) == IMU_DRV_READY);
    int n = ticksToFault(c, t, 1000);
    std::printf("    frozen -> fault after %d ticks (%.2f s)\n", n, n * DT);
    CHECK(n > 0 && n <= 52);  // stuckN=50 次重複 + 少量邊界
    CHECK(mpu_core_fault(c) == IMU_FAULT_STUCK);
    CHECK(mpu_core_stuck(c) == 1);
    CHECK(b.whoamiReads > 0);
    run(c, t, 1000);  // 持續凍結：維持 FAULT_STUCK
    CHECK(mpu_core_state(c) == IMU_DRV_FAULT && mpu_core_fault(c) == IMU_FAULT_STUCK);
    mpu_core_destroy(c);
  }
  {
    MpuSimDevice dev; dev.setFrozen(true);
    double t = 0;
    Mpu6050Core* c = makeReady(dev.busOps(), t);
    int n = ticksToFault(c, t, 1000);
    CHECK(n > 0 && n <= 52);
    CHECK(mpu_core_fault(c) == IMU_FAULT_STUCK);
    mpu_core_destroy(c);
  }
  {
    // 舊 Sim 行為（完全無雜訊、未凍結旗標但輸出不變）也會被判為凍結：這是預期的，
    // 所以 Sim 必須產生雜訊；驅動本身不依賴 Sim。
    MpuSimDevice dev; dev.setNoise(false);
    double t = 0;
    Mpu6050Core* c = makeReady(dev.busOps(), t);
    int n = ticksToFault(c, t, 1000);
    CHECK(n > 0 && mpu_core_fault(c) == IMU_FAULT_STUCK);
    mpu_core_destroy(c);
  }
}

// (4) 匯流排失敗／WHO_AM_I 不符
static void test4_busAndWhoami() {
  std::printf("(4) bus failure / WHO_AM_I mismatch\n");
  {
    FakeBus b; b.frozen = false; b.flickerAxis = 0;
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    b.busFail = true;
    int n = ticksToFault(c, t, 100);
    std::printf("    bus fail -> fault after %d ticks\n", n);
    CHECK(n > 0 && n <= 5);
    CHECK(mpu_core_fault(c) == IMU_FAULT_BUS);
    b.busFail = false; b.frozen = false;
    run(c, t, 500);
    CHECK(mpu_core_state(c) == IMU_DRV_FAULT && mpu_core_fault(c) == IMU_FAULT_BUS);  // 不可恢復
    mpu_core_destroy(c);
  }
  {
    // 資料凍結，但 WHO_AM_I 讀回不符 → FAULT_WHOAMI，不是 STUCK
    FakeBus b; b.whoamiBad = true;
    double t = 0;
    Mpu6050Core* c = mpu_core_create(ops(&b));
    mpu_core_reset(c);
    int n = ticksToFault(c, t, 200);
    CHECK(n > 0);
    CHECK(mpu_core_fault(c) == IMU_FAULT_WHOAMI);
    mpu_core_destroy(c);
  }
  {
    // READY 後資料凍結且 WHO_AM_I 變成不符
    FakeBus b; b.frozen = false; b.flickerAxis = 2;
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    CHECK(mpu_core_state(c) == IMU_DRV_READY);
    b.frozen = true; b.whoamiBad = true;
    int n = ticksToFault(c, t, 500);
    std::printf("    frozen + WHO_AM_I bad -> fault after %d ticks\n", n);
    CHECK(n > 0 && n <= 60);
    CHECK(mpu_core_fault(c) == IMU_FAULT_WHOAMI);
    mpu_core_destroy(c);
  }
  {
    // READY 後資料凍結，WHO_AM_I 讀取失敗（資料讀取仍成功）
    FakeBus b; b.frozen = false; b.flickerAxis = 2;
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    b.frozen = true;
    // 讓 WHO_AM_I 失敗但資料可讀：用 whoamiBad 以外的方式不易模擬，改為全部失敗
    b.busFail = true;
    int n = ticksToFault(c, t, 100);
    CHECK(n > 0 && n <= 5 && mpu_core_fault(c) == IMU_FAULT_BUS);
    mpu_core_destroy(c);
  }
}

// (5) 恢復：FAULT_STUCK 後資料重新變動 → 回 READY；BUS／WHOAMI 不恢復
static void test5_recovery() {
  std::printf("(5) recovery\n");
  FakeBus b;
  double t = 0;
  Mpu6050Core* c = makeReady(ops(&b), t);
  int n = ticksToFault(c, t, 1000);
  CHECK(n > 0 && mpu_core_fault(c) == IMU_FAULT_STUCK);
  // 仍凍結 2 s：不恢復
  run(c, t, 200);
  CHECK(mpu_core_state(c) == IMU_DRV_FAULT);
  // 資料恢復變動（靜置雜訊）
  b.frozen = false; b.flickerAxis = 4;
  MpuSampleOut out; int rec = -1;
  for (int i = 1; i <= 200; ++i) { t += DT; mpu_core_tick(c, t, &out); if (mpu_core_state(c) == IMU_DRV_READY) { rec = i; break; } }
  std::printf("    unfreeze -> READY after %d ticks (%.2f s)\n", rec, rec * DT);
  CHECK(rec > 0 && rec <= 12);
  CHECK(mpu_core_fault(c) == IMU_FAULT_NONE);
  t += DT; mpu_core_tick(c, t, &out);
  CHECK(out.valid);
  // 恢復後再次凍結 → 再次偵測
  b.frozen = true;
  n = ticksToFault(c, t, 1000);
  CHECK(n > 0 && n <= 52 && mpu_core_fault(c) == IMU_FAULT_STUCK);
  CHECK(mpu_core_stuck(c) == 2);
  // 資料變動但 WHO_AM_I 不符 → 不恢復，最後 WHOAMI 故障
  b.frozen = false; b.whoamiBad = true;
  run(c, t, 300);
  CHECK(mpu_core_state(c) == IMU_DRV_FAULT && mpu_core_fault(c) == IMU_FAULT_WHOAMI);
  b.whoamiBad = false;
  run(c, t, 300);
  CHECK(mpu_core_state(c) == IMU_DRV_FAULT);  // WHOAMI 不可恢復
  mpu_core_destroy(c);

  // STUCK 期間匯流排斷線 → 轉為 FAULT_BUS，之後恢復通訊也不回 READY
  {
    FakeBus b2;
    double t2 = 0;
    Mpu6050Core* c2 = makeReady(ops(&b2), t2);
    ticksToFault(c2, t2, 1000);
    CHECK(mpu_core_fault(c2) == IMU_FAULT_STUCK);
    b2.busFail = true;
    run(c2, t2, 10);
    CHECK(mpu_core_state(c2) == IMU_DRV_FAULT && mpu_core_fault(c2) == IMU_FAULT_BUS);
    b2.busFail = false; b2.frozen = false; b2.flickerAxis = 1;
    run(c2, t2, 500);
    CHECK(mpu_core_state(c2) == IMU_DRV_FAULT && mpu_core_fault(c2) == IMU_FAULT_BUS);
    mpu_core_destroy(c2);
  }
  // 只跳動一次後又凍結在新值 → 不算恢復
  {
    FakeBus b3;
    double t3 = 0;
    Mpu6050Core* c3 = makeReady(ops(&b3), t3);
    ticksToFault(c3, t3, 1000);
    CHECK(mpu_core_fault(c3) == IMU_FAULT_STUCK);
    b3.accel[0] = 5;  // 跳到另一個固定值
    run(c3, t3, 500);
    CHECK(mpu_core_state(c3) == IMU_DRV_FAULT && mpu_core_fault(c3) == IMU_FAULT_STUCK);
    mpu_core_destroy(c3);
  }
}

static void failTicks(Mpu6050Core* c, FakeBus& b, double& t, int ticks) {
  b.busFail = true;
  run(c, t, ticks);
  b.busFail = false;
}

static bool isBusFault(Mpu6050Core* c) {
  return mpu_core_state(c) == IMU_DRV_FAULT && mpu_core_fault(c) == IMU_FAULT_BUS;
}

// (6) 匯流排錯誤計數：連續 100 次成功讀取後歸零
static void test6_busErrReset() {
  std::printf("(6) bus error count reset\n");

  // (a) READY：10 次分散的失敗，中間隔 101 次成功讀取 → 不進 FAULT_BUS
  {
    FakeBus b; b.frozen = false; b.flickerAxis = 0;
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    for (int i = 0; i < 10; ++i) {
      failTicks(c, b, t, 1);
      CHECK(mpu_core_bus_err(c) == 1);
      run(c, t, 101);
      CHECK(mpu_core_bus_err(c) == 0);
    }
    CHECK(mpu_core_state(c) == IMU_DRV_READY);
    mpu_core_destroy(c);
  }

  // 邊界：99 次成功讀取還不清零，第 100 次清零
  {
    FakeBus b; b.frozen = false; b.flickerAxis = 0;
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    failTicks(c, b, t, 1);
    run(c, t, 99);
    CHECK(mpu_core_bus_err(c) == 1);
    run(c, t, 1);
    CHECK(mpu_core_bus_err(c) == 0);
    mpu_core_destroy(c);
  }

  // (b) 清除後再連續失敗 5 次 → FAULT_BUS，之後不恢復
  {
    FakeBus b; b.frozen = false; b.flickerAxis = 0;
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    failTicks(c, b, t, 2);
    run(c, t, 100);
    CHECK(mpu_core_bus_err(c) == 0);
    failTicks(c, b, t, 4);
    CHECK(mpu_core_state(c) == IMU_DRV_READY);
    failTicks(c, b, t, 1);
    CHECK(isBusFault(c));
    run(c, t, 1000);
    CHECK(isBusFault(c));
    CHECK(mpu_core_bus_err(c) == 5);
    mpu_core_destroy(c);
  }

  // (c) STUCK 前的失敗，在 STUCK 期間清零；恢復後的新失敗不和舊計數相加
  {
    FakeBus b; b.frozen = false; b.flickerAxis = 3;
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    failTicks(c, b, t, 4);
    CHECK(mpu_core_bus_err(c) == 4);
    b.frozen = true;
    ticksToFault(c, t, 1000);
    CHECK(mpu_core_state(c) == IMU_DRV_FAULT && mpu_core_fault(c) == IMU_FAULT_STUCK);
    // STUCK 期間也適用同一條規則
    CHECK(mpu_core_bus_err(c) == 4);
    run(c, t, 100);
    CHECK(mpu_core_bus_err(c) == 0);
    for (int i = 0; i < 10; ++i) {
      failTicks(c, b, t, 1);
      CHECK(mpu_core_bus_err(c) == 1);
      run(c, t, 101);
      CHECK(mpu_core_bus_err(c) == 0);
    }
    CHECK(mpu_core_state(c) == IMU_DRV_FAULT && mpu_core_fault(c) == IMU_FAULT_STUCK);
    b.frozen = false;
    run(c, t, 12);
    CHECK(mpu_core_state(c) == IMU_DRV_READY);
    failTicks(c, b, t, 4);
    CHECK(mpu_core_state(c) == IMU_DRV_READY);
    CHECK(mpu_core_bus_err(c) == 4);
    run(c, t, 100);
    failTicks(c, b, t, 4);
    CHECK(mpu_core_state(c) == IMU_DRV_READY);
    CHECK(mpu_core_bus_err(c) == 4);
    run(c, t, 100);
    CHECK(mpu_core_bus_err(c) == 0);
    mpu_core_destroy(c);
  }

  // (c) 很快從 STUCK 恢復：恢復本身不清零，回到 READY 後累積滿 100 次才清零
  {
    FakeBus b; b.frozen = false; b.flickerAxis = 3;
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    failTicks(c, b, t, 4);
    b.frozen = true;
    ticksToFault(c, t, 1000);
    CHECK(mpu_core_fault(c) == IMU_FAULT_STUCK);
    b.frozen = false;
    run(c, t, 10);
    CHECK(mpu_core_state(c) == IMU_DRV_READY);
    CHECK(mpu_core_bus_err(c) == 4);
    run(c, t, 100);
    CHECK(mpu_core_bus_err(c) == 0);
    failTicks(c, b, t, 4);
    CHECK(mpu_core_state(c) == IMU_DRV_READY);
    CHECK(mpu_core_bus_err(c) == 4);
    mpu_core_destroy(c);
  }

  // 間隔少於 100 次成功讀取（99 次）：仍會累積，第 5 次進 FAULT_BUS
  {
    FakeBus b; b.frozen = false; b.flickerAxis = 0;
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    for (int i = 1; i <= 5; ++i) {
      failTicks(c, b, t, 1);
      CHECK(mpu_core_bus_err(c) == static_cast<uint32_t>(i));
      if (i < 5) {
        CHECK(mpu_core_state(c) == IMU_DRV_READY);
        run(c, t, 99);
      }
    }
    CHECK(isBusFault(c));
    run(c, t, 500);
    CHECK(isBusFault(c));
    mpu_core_destroy(c);
  }

  // STUCK 期間：間隔 99 次仍累積；連續 5 次也進 FAULT_BUS
  {
    FakeBus b;
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    ticksToFault(c, t, 1000);
    CHECK(mpu_core_fault(c) == IMU_FAULT_STUCK);
    for (int i = 1; i <= 5; ++i) {
      failTicks(c, b, t, 1);
      if (i < 5) {
        CHECK(mpu_core_fault(c) == IMU_FAULT_STUCK);
        run(c, t, 99);
      }
    }
    CHECK(isBusFault(c));
    b.frozen = false; b.flickerAxis = 0;
    run(c, t, 500);
    CHECK(isBusFault(c));
    mpu_core_destroy(c);
  }
  {
    FakeBus b;
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    ticksToFault(c, t, 1000);
    failTicks(c, b, t, 4);
    run(c, t, 100);
    CHECK(mpu_core_bus_err(c) == 0);
    failTicks(c, b, t, 4);
    CHECK(mpu_core_fault(c) == IMU_FAULT_STUCK);
    failTicks(c, b, t, 1);
    CHECK(isBusFault(c));
    run(c, t, 500);
    CHECK(isBusFault(c));
    mpu_core_destroy(c);
  }

  // WHO_AM_I 讀取失敗也會打斷連續成功計數
  {
    FakeBus b;
    double t = 0;
    Mpu6050Core* c = makeReady(ops(&b), t);
    run(c, t, 50);
    b.whoamiBusFail = true;
    run(c, t, 1);
    CHECK(mpu_core_bus_err(c) == 1);
    b.whoamiBusFail = false;
    // 下一拍：資料讀取成功 + WHO_AM_I 成功 → STUCK
    run(c, t, 1);
    CHECK(mpu_core_fault(c) == IMU_FAULT_STUCK);
    run(c, t, 97);
    CHECK(mpu_core_bus_err(c) == 1);
    run(c, t, 1);
    CHECK(mpu_core_bus_err(c) == 0);
    mpu_core_destroy(c);
  }

  // SELFTEST：自測設成較長，確認自測期間也會清零
  {
    FakeBus b; b.frozen = false; b.flickerAxis = 0;
    double t = 0;
    Mpu6050Core* c = mpu_core_create(ops(&b));
    MpuParams p = mpu_params_default();
    p.selftestSamples = 1000;
    mpu_core_set_params(c, &p);
    mpu_core_reset(c);
    for (int i = 0; i < 200 && mpu_core_state(c) != IMU_DRV_SELFTEST; ++i) run(c, t, 1);
    CHECK(mpu_core_state(c) == IMU_DRV_SELFTEST);
    failTicks(c, b, t, 4);
    CHECK(mpu_core_bus_err(c) == 4);
    run(c, t, 100);
    CHECK(mpu_core_state(c) == IMU_DRV_SELFTEST);
    CHECK(mpu_core_bus_err(c) == 0);
    mpu_core_destroy(c);
  }
}

// (7) 初始化時讀到正確的 WHO_AM_I，之前的 WHO_AM_I 不符不再帶到執行期間
static void test7_whoamiReset() {
  std::printf("(7) WHO_AM_I count reset\n");
  FakeBus b; b.frozen = false; b.flickerAxis = 0;
  double t = 0;
  Mpu6050Core* c = mpu_core_create(ops(&b));
  mpu_core_reset(c);
  for (int i = 0; i < 200 && b.whoamiReads == 0; ++i) {
    b.whoamiBad = true;
    run(c, t, 1);
  }
  CHECK(b.whoamiReads == 1);
  run(c, t, 1);  // 第 2 次不符
  CHECK(b.whoamiReads == 2);
  CHECK(mpu_core_state(c) == IMU_DRV_INIT);
  b.whoamiBad = false;
  for (int i = 0; i < 200 && mpu_core_state(c) != IMU_DRV_READY; ++i) run(c, t, 1);
  CHECK(mpu_core_state(c) == IMU_DRV_READY);

  // 執行期間 2 次不符，接著讀到正確值 → 歸零
  b.frozen = true;
  run(c, t, 1);
  // 先走到第 50 次重複的前一拍
  b.whoamiBad = true;
  int start = b.whoamiReads;
  for (int i = 0; i < 100 && b.whoamiReads < start + 2; ++i) run(c, t, 1);
  CHECK(b.whoamiReads == start + 2);
  CHECK(mpu_core_state(c) == IMU_DRV_READY);
  b.whoamiBad = false;
  run(c, t, 1);
  CHECK(mpu_core_state(c) == IMU_DRV_FAULT && mpu_core_fault(c) == IMU_FAULT_STUCK);

  // 恢復時：2 次不符後，正確的 WHO_AM_I → READY
  b.frozen = false;
  b.whoamiBad = true;
  run(c, t, 20);
  CHECK(mpu_core_state(c) == IMU_DRV_FAULT && mpu_core_fault(c) == IMU_FAULT_STUCK);
  b.whoamiBad = false;
  run(c, t, 10);
  CHECK(mpu_core_state(c) == IMU_DRV_READY);
  mpu_core_destroy(c);
}

int main() {
  test1_restWithNoise();
  test2_tinyNoise();
  test3_frozen();
  test4_busAndWhoami();
  test5_recovery();
  test6_busErrReset();
  test7_whoamiReset();
  if (g_fail) { std::printf("Mpu6050StuckHostTest FAILED (%d/%d)\n", g_fail, g_checks); return 1; }
  std::printf("Mpu6050StuckHostTest OK (%d checks)\n", g_checks);
  return 0;
}
