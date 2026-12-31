// EstimatorCore 主機測試（輕量；CONTRIBUTING 第 10 條）
// 六站：墊上對準、傾斜對準、陀螺積分、垂直 KF、IMU 過期、氣壓離群
// Issue #71（陀螺 5 筆中位數）：MedianWindow 單元（float／double）＋EstimatorCore 整合
#include "Components/MCU/Estimator/EstimatorCore.hpp"

#include <cmath>
#include <cstdio>
#include <limits>

using namespace Mcu;

static int g_fail = 0;
#define CHECK(c, msg)                                   \
  do {                                                  \
    if (!(c)) {                                         \
      std::printf("  FAIL %s (line %d)\n", msg, __LINE__); \
      ++g_fail;                                         \
    }                                                   \
  } while (0)

static const float G = 9.80665f;
static const double DT = 1e-3;

struct Sim {
  EstimatorCore est;
  StateOutC out;
  double t = 0;
  uint32_t imuSeq = 0, baroSeq = 0;
  void tick(const float f[3], const float w[3], bool pushBaro = false, float baroAlt = 0, bool imu = true) {
    t += DT;
    if (imu) {
      ImuIn s;
      s.t_s = t;
      s.seq = ++imuSeq;
      s.valid = true;
      for (int i = 0; i < 3; ++i) {
        s.acc_mps2[i] = f[i];
        s.gyro_rads[i] = w[i];
      }
      est.pushImu(s);
    }
    if (pushBaro) {
      BaroIn b;
      b.t_s = t;
      b.seq = ++baroSeq;
      b.valid = true;
      b.alt_m = baroAlt;
      est.pushBaro(b);
    }
    est.step(t, out);
  }
  void pad(double seconds, const float f[3], const float w[3], float baroAlt = 50.0f) {
    const int n = static_cast<int>(seconds / DT);
    for (int k = 0; k < n; ++k) tick(f, w, (k % 10) == 0, baroAlt);
  }
};

static void testPadAlign() {
  std::printf("ST-EST-PAD-ALIGN\n");
  Sim s;
  s.est.setOnPad(true);
  const float f[3] = {G, 0, 0};
  const float w[3] = {0.002f, -0.001f, 0.0005f};  // 小零偏
  s.pad(0.3, f, w);
  CHECK(!s.out.imuValid, "未滿對準時間不得 imuValid");
  s.pad(1.0, f, w);
  CHECK(s.est.diag().aligned, "1.3 s 後應已對準");
  CHECK(s.out.imuValid, "對準後 imuValid");
  CHECK(s.out.tilt_rad < 1e-5f, "直立 tilt≈0（atan2，數值穩定）");
  CHECK(std::fabs(s.out.alt_m) < 0.05f, "墊上 alt≈0");
  CHECK(std::fabs(s.out.vel_enu_mps[2]) < 0.01f, "墊上 vU≈0");
  CHECK(std::fabs(s.out.accAxial_mps2) < 0.05f, "墊上 a_u≈0");
  CHECK(std::fabs(s.est.diag().gyroBias_rads[0] - 0.002f) < 2e-4f, "零偏 x 估到");
  CHECK(std::fabs(s.out.rate_body_rads[0]) < 2e-4f, "扣零偏後角速度≈0");
}

static void testTiltAlign() {
  std::printf("ST-EST-TILT-ALIGN\n");
  Sim s;
  s.est.setOnPad(true);
  const float a = 5.0f * 3.14159265f / 180.0f;  // 導軌傾 5°（仰角 85°，標稱發射角）
  const float f[3] = {G * std::cos(a), 0, G * std::sin(a)};
  const float w[3] = {0, 0, 0};
  s.pad(1.0, f, w);
  CHECK(std::fabs(s.out.tilt_rad - a) < 1e-3f, "傾 5°（仰角 85°）對準");
  CHECK(std::fabs(s.out.accAxial_mps2) < 0.05f, "傾斜靜置 a_u≈0");
}

static void testPadLeveling() {
  std::printf("ST-EST-PAD-LEVEL\n");
  Sim s;
  s.est.setOnPad(true);
  const float f0[3] = {G, 0, 0};
  const float w0[3] = {0, 0, 0};
  s.pad(1.0, f0, w0);
  // 對準後導軌被扳到 5°（陀螺沒看到轉動）：只能靠加速度修正收斂；符號反了會發散
  const float a = 5.0f * 3.14159265f / 180.0f;
  const float f[3] = {G * std::cos(a), G * std::sin(a), 0};
  s.pad(10.0, f, w0);
  CHECK(std::fabs(s.out.tilt_rad - a) < 2e-3f, "墊上水平修正收斂到 5°");
}

static void testGyroIntegration() {
  std::printf("ST-EST-GYRO\n");
  Sim s;
  s.est.setOnPad(true);
  const float f0[3] = {G, 0, 0};
  const float w0[3] = {0, 0, 0};
  s.pad(1.0, f0, w0);
  s.est.setOnPad(false);  // 離台：純陀螺
  const float w[3] = {0, 0.1f, 0};  // 繞機體 Y（俯仰）0.1 rad/s
  const float f[3] = {0, 0, 0};     // 自由飛（不影響姿態）
  for (int k = 0; k < 1000; ++k) s.tick(f, w);
  CHECK(std::fabs(s.out.tilt_rad - 0.1f) < 2e-3f, "1 s × 0.1 rad/s 俯仰 → tilt 0.1 rad");
  // 滾轉（繞機體 X＝鼻）不改傾角
  const float wr[3] = {0.5f, 0, 0};
  const float before = s.out.tilt_rad;
  for (int k = 0; k < 1000; ++k) s.tick(f, wr);
  CHECK(std::fabs(s.out.tilt_rad - before) < 1e-3f, "滾轉 0.5 rad/s × 1 s 不改傾角");
}

static void testVerticalKf() {
  std::printf("ST-EST-VERT-KF\n");
  Sim s;
  s.est.setOnPad(true);
  const float f0[3] = {G, 0, 0};
  const float w0[3] = {0, 0, 0};
  s.pad(1.0, f0, w0, 50.0f);
  s.est.setOnPad(false);
  // 1 s 等加速 a_u = 20 m/s²；氣壓照真值給
  const float aU = 20.0f;
  const float f[3] = {G + aU, 0, 0};
  for (int k = 1; k <= 1000; ++k) {
    const double tt = k * DT;
    const float h = static_cast<float>(0.5 * aU * tt * tt);
    s.tick(f, w0, (k % 10) == 0, 50.0f + h);
  }
  CHECK(std::fabs(s.out.vel_enu_mps[2] - 20.0f) < 0.3f, "v_u≈20 m/s");
  CHECK(std::fabs(s.out.alt_m - 10.0f) < 0.3f, "h≈10 m");
  CHECK(std::fabs(s.out.accAxial_mps2 - aU) < 1e-3f, "a_u = 20");
  CHECK(s.out.velValid, "velValid");
}

static void testImuStale() {
  std::printf("ST-EST-IMU-STALE\n");
  Sim s;
  s.est.setOnPad(true);
  const float f0[3] = {G, 0, 0};
  const float w0[3] = {0, 0, 0};
  s.pad(1.0, f0, w0);
  CHECK(s.out.imuValid, "前提：新鮮");
  for (int k = 0; k < 19; ++k) s.tick(f0, w0, false, 0, false);
  CHECK(s.out.imuValid, "19 ms 仍新鮮");
  for (int k = 0; k < 3; ++k) s.tick(f0, w0, false, 0, false);
  CHECK(!s.out.imuValid, ">20 ms 不新鮮");
  CHECK(s.est.diag().imuStaleCount == 1, "過期計一次");
  s.tick(f0, w0);
  CHECK(s.out.imuValid, "恢復");
}

static void testBaroOutlier() {
  std::printf("ST-EST-BARO-GATE\n");
  Sim s;
  s.est.setOnPad(true);
  const float f0[3] = {G, 0, 0};
  const float w0[3] = {0, 0, 0};
  s.pad(1.0, f0, w0, 50.0f);
  s.est.setOnPad(false);
  const float fFree[3] = {G, 0, 0};  // 懸停：a_u = 0
  s.tick(fFree, w0, true, 50.0f + 100.0f);  // 跳 100 m
  CHECK(s.est.diag().baroRejectCount == 1, "離群被丟");
  CHECK(std::fabs(s.out.alt_m) < 0.05f, "高度沒被拉走");
}

// ---------------------------------------------------------------------------
// Issue #71：陀螺 5 筆中位數。1 筆＝1 個 IMU 樣本（DsMcu 在 rg1kHz → 1 ms）。
// ---------------------------------------------------------------------------
template <typename T>
static void testMedianWindowT(const char* name) {
  std::printf("ST-MEDIAN-WINDOW<%s>\n", name);
  const T SPIKE = T(30);

  // 初始化：前 4 筆穿透；第 5 筆起才是中位數
  {
    MedianWindow<T, 5> m;
    CHECK(m.push(T(1)) == T(1) && m.push(T(2)) == T(2) && m.push(T(3)) == T(3) && m.push(T(4)) == T(4),
          "前 4 筆穿透當拍樣本");
    CHECK(!m.full(), "4 筆還沒滿");
    CHECK(m.push(T(5)) == T(3), "第 5 筆輸出中位數（1..5 → 3）");
    CHECK(m.full(), "5 筆滿");
  }
  // (1) 乾淨訊號：常數位元不變；斜坡只落後 2 筆
  {
    MedianWindow<T, 5> m;
    bool same = true;
    for (int k = 0; k < 50; ++k) same = same && (m.push(T(0.123)) == T(0.123));
    CHECK(same, "(1) 常數輸入輸出位元不變");
    MedianWindow<T, 5> r;
    bool lag2 = true;
    for (int k = 0; k < 50; ++k) {
      const T y = r.push(T(k));
      if (k >= 4) lag2 = lag2 && (y == T(k - 2));
    }
    CHECK(lag2, "(1) 斜坡輸出＝2 筆前的輸入（延遲剛好 2 筆）");
  }
  // (2)(3)(4) 爆值：1 筆、2 筆擋掉；3 筆通過（已知極限）
  for (int run = 1; run <= 3; ++run) {
    MedianWindow<T, 5> m;
    for (int k = 0; k < 10; ++k) m.push(T(0));
    T peak = T(0);
    int nonzero = 0;
    for (int k = 0; k < run; ++k) {
      const T y = m.push(SPIKE);
      if (y > peak) peak = y;
      if (y != T(0)) ++nonzero;
    }
    for (int k = 0; k < 6; ++k) {
      const T y = m.push(T(0));
      if (y > peak) peak = y;
      if (y != T(0)) ++nonzero;
    }
    if (run <= 2) {
      CHECK(peak == T(0) && nonzero == 0, run == 1 ? "(2) 單筆爆值完全擋掉" : "(3) 連續 2 筆爆值完全擋掉");
    } else {
      CHECK(peak == SPIKE && nonzero == 3, "(4) 連續 3 筆爆值會通過（已知極限；輸出 3 筆爆值，晚 2 筆）");
    }
  }
  // (5) 飽和卡死：感測器卡在滿量程（2000 dps ≈ 34.9 rad/s），真實角速度 0.5 rad/s
  {
    const T SAT = T(34.9066);
    MedianWindow<T, 5> m;
    for (int k = 0; k < 10; ++k) m.push(T(0.5));
    bool leak2 = false;
    for (int k = 0; k < 2; ++k) leak2 = leak2 || (m.push(SAT) != T(0.5));
    for (int k = 0; k < 4; ++k) leak2 = leak2 || (m.push(T(0.5)) != T(0.5));
    CHECK(!leak2, "(5) 飽和卡死 2 筆：輸出一直是 0.5");
    MedianWindow<T, 5> n;
    for (int k = 0; k < 10; ++k) n.push(T(0.5));
    n.push(SAT);
    n.push(SAT);
    CHECK(n.push(SAT) == SAT, "(5) 飽和卡死 ≥3 筆：第 3 筆起通過（已知極限；gyroSat 旗標另行直通）");
  }
  // NaN／Inf：不進排序，用上一筆輸出代替並計數
  {
    MedianWindow<T, 5> m;
    for (int k = 0; k < 10; ++k) m.push(T(0.5));
    const T nan = std::numeric_limits<T>::quiet_NaN();
    const T inf = std::numeric_limits<T>::infinity();
    bool ok = true;
    for (int k = 0; k < 4; ++k) ok = ok && (m.push(k % 2 ? inf : nan) == T(0.5));
    CHECK(ok, "NaN／Inf 連續 4 筆也不外洩（以上一筆輸出代替）");
    CHECK(m.nonFiniteCount() == 4, "NaN／Inf 計數");
    CHECK(m.push(T(0.5)) == T(0.5), "之後恢復");
    MedianWindow<T, 5> f;  // 還沒有輸出就收到 NaN → 0
    CHECK(f.push(nan) == T(0), "開頭 NaN → 0");
  }
}

static void testMedianWindow() {
  testMedianWindowT<float>("float");
  testMedianWindowT<double>("double");
  std::printf("ST-MEDIAN-AXES\n");
  // 每軸獨立：X 軸爆值不影響 Y 軸
  MedianWindow<float, 5> a, b;
  for (int k = 0; k < 10; ++k) {
    a.push(0.0f);
    b.push(1.0f);
  }
  a.push(30.0f);
  CHECK(a.push(0.0f) == 0.0f && b.push(1.0f) == 1.0f, "兩個視窗互不影響");
}

//! 離台純陀螺：自由飛 w=(0,0,0) 一段後，在 Y 軸注入 n 拍 30 rad/s，回傳 tilt。
static float spikeTilt(int n) {
  Sim s;
  s.est.setOnPad(true);
  const float f0[3] = {G, 0, 0};
  const float w0[3] = {0, 0, 0};
  s.pad(1.0, f0, w0);
  s.est.setOnPad(false);
  const float f[3] = {0, 0, 0};
  const float ws[3] = {0, 30.0f, 0};
  for (int k = 0; k < 100; ++k) s.tick(f, w0);
  for (int k = 0; k < n; ++k) s.tick(f, ws);
  for (int k = 0; k < 20; ++k) s.tick(f, w0);
  return s.out.tilt_rad;
}

static void testGyroMedianIntegration() {
  std::printf("ST-EST-GYRO-MEDIAN（Issue #71）\n");
  // 沒濾波時 1 拍 30 rad/s × 1 ms ＝ 0.03 rad（1.7°）；有濾波應為 0
  CHECK(spikeTilt(1) < 1e-6f, "單筆爆值：tilt 不動");
  CHECK(spikeTilt(2) < 1e-6f, "連續 2 筆爆值：tilt 不動");
  // 連續 3 筆：爆值整段通過（晚 2 筆）＝ 3 × 0.03 ＝ 0.09 rad（已知極限，文件化）
  const float t3 = spikeTilt(3);
  CHECK(t3 > 0.085f && t3 < 0.095f, "連續 3 筆爆值通過：tilt ≈ 0.09 rad（已知極限）");

  // 乾淨訊號只落後 2 筆：階躍 0 → 0.1 rad/s，1000 拍後 tilt = 0.1 × (1 − 0.002)
  {
    Sim s;
    s.est.setOnPad(true);
    const float f0[3] = {G, 0, 0};
    const float w0[3] = {0, 0, 0};
    s.pad(1.0, f0, w0);
    s.est.setOnPad(false);
    const float w[3] = {0, 0.1f, 0};
    const float f[3] = {0, 0, 0};
    for (int k = 0; k < 1000; ++k) s.tick(f, w);
    CHECK(std::fabs(s.out.tilt_rad - 0.0998f) < 2e-5f, "乾淨階躍：積分少 2 筆（0.0998 rad）");
  }
  // 濾波在墊上零偏平均之前：對準期間單筆 100 rad/s 爆值不污染零偏（未濾波會得 0.2 rad/s）
  {
    Sim s;
    s.est.setOnPad(true);
    const float f0[3] = {G, 0, 0};
    const float w[3] = {0.002f, -0.001f, 0.0005f};
    const float wBad[3] = {100.0f, 100.0f, 100.0f};
    for (int k = 0; k < 200; ++k) s.tick(f0, w, (k % 10) == 0, 50.0f);
    s.tick(f0, wBad, false);
    s.tick(f0, wBad, false);  // 連續 2 筆
    for (int k = 0; k < 1200; ++k) s.tick(f0, w, (k % 10) == 0, 50.0f);
    CHECK(s.est.diag().aligned, "對準完成");
    CHECK(std::fabs(s.est.diag().gyroBias_rads[0] - 0.002f) < 2e-4f, "爆值不污染零偏 x");
    CHECK(std::fabs(s.est.diag().gyroBias_rads[1] + 0.001f) < 2e-4f, "爆值不污染零偏 y");
    CHECK(s.out.tilt_rad < 1e-3f, "對準後 tilt 仍 ≈ 0");
  }
  // NaN：不讓姿態變 NaN
  {
    Sim s;
    s.est.setOnPad(true);
    const float f0[3] = {G, 0, 0};
    const float w0[3] = {0, 0, 0};
    s.pad(1.0, f0, w0);
    s.est.setOnPad(false);
    const float wn[3] = {std::numeric_limits<float>::quiet_NaN(), 0, 0};
    const float f[3] = {0, 0, 0};
    for (int k = 0; k < 3; ++k) s.tick(f, wn);
    for (int k = 0; k < 10; ++k) s.tick(f, w0);
    CHECK(std::isfinite(s.out.tilt_rad) && std::isfinite(s.out.q_wxyz[0]), "陀螺 NaN 後姿態仍是有限值");
    CHECK(s.est.diag().gyroNonFiniteCount == 3, "NaN 計 3 筆（3 軸中只有 x 軸壞，3 筆）");
  }
  // 飽和旗標直通（濾波不吞 gyroSat）
  {
    Sim s;
    s.est.setOnPad(true);
    const float f0[3] = {G, 0, 0};
    const float w0[3] = {0, 0, 0};
    s.pad(1.0, f0, w0);
    ImuIn im;
    im.t_s = s.t + DT;
    im.seq = ++s.imuSeq;
    im.valid = true;
    im.acc_mps2[0] = G;
    im.gyroSat = true;
    s.est.pushImu(im);
    s.t += DT;
    s.est.step(s.t, s.out);
    CHECK(s.out.gyroSat, "gyroSat 旗標直通");
  }
}

// FM-20 重啟恢復（Issue #81）：管線清空後重算；不重設姿態／速度／零偏
static void testRecoveryFlush() {
  std::printf("ST-EST-FM20-FLUSH（Issue #81）\n");
  const float f0[3] = {G, 0, 0};
  const float w0[3] = {0, 0.003f, 0};  // 墊上有零偏 0.003 rad/s（零偏不能被清）
  const float wRun[3] = {0, 0.1f, 0};
  const float fFly[3] = {0, 0, 0};
  auto buildFlying = [&](Sim& s) {
    s.est.setOnPad(true);
    s.pad(1.0, f0, w0);
    s.est.setOnPad(false);
    for (int k = 0; k < 500; ++k) s.tick(fFly, wRun);  // 視窗裡全是 0.1 rad/s
  };
  Sim a, b;  // a：恢復；b：對照（不恢復）
  buildFlying(a);
  buildFlying(b);
  const float tilt0 = a.out.tilt_rad;
  float q0[4];
  for (int i = 0; i < 4; ++i) q0[i] = a.out.q_wxyz[i];
  const float bias0 = a.est.diag().gyroBias_rads[1];
  const float vu0 = a.out.vel_enu_mps[2];
  const float alt0 = a.out.alt_m;
  CHECK(tilt0 > 0.04f, "前提：飛行中姿態已有傾角");

  a.est.flushStale();
  // 沒有新樣本的那一拍：過期樣本被丟掉 → imuValid=false；氣壓也丟 → baroAge 很大
  a.t += DT;
  a.est.step(a.t, a.out);
  CHECK(!a.out.imuValid, "清空後沒新樣本 → imuValid=false（不拿過期資料算）");
  CHECK(a.out.baroAge_s > 1.0e5f, "過期氣壓樣本已丟");
  // 飛行狀態一個都沒重設
  CHECK(std::fabs(a.out.tilt_rad - tilt0) < 1e-6f, "姿態（tilt）不重設");
  bool qSame = true;
  for (int i = 0; i < 4; ++i) qSame = qSame && std::fabs(a.out.q_wxyz[i] - q0[i]) < 1e-6f;
  CHECK(qSame, "四元數不重設");
  CHECK(std::fabs(bias0 - 0.003f) < 2e-4f, "前提：零偏已追到 0.003");
  CHECK(a.est.diag().gyroBias_rads[1] == bias0, "陀螺零偏不重設");
  CHECK(std::fabs(a.out.vel_enu_mps[2] - vu0) < 1e-4f && std::fabs(a.out.alt_m - alt0) < 1e-3f, "垂直 KF 不重設");
  CHECK(a.est.diag().aligned, "已對準旗標不清");

  // 視窗重新暖機：清空後第一筆 5 rad/s 爆值「直通」（前 4 筆直通）；對照組的滿視窗會把它濾掉
  const float wSpike[3] = {0, 5.0f, 0};
  a.tick(fFly, wSpike);
  b.tick(fFly, wSpike);
  CHECK(a.out.rate_body_rads[1] > 4.5f, "清空後第一筆直通（瞬時跳值，預期）");
  CHECK(b.out.rate_body_rads[1] < 0.5f, "對照：沒清空時滿視窗把單筆爆值濾掉");
  CHECK(a.out.imuValid, "新鮮樣本進來 → imuValid 恢復");
  for (int k = 0; k < 3; ++k) a.tick(fFly, wRun);  // 第 2～4 筆
  CHECK(std::fabs(a.out.rate_body_rads[1] - (0.1f - bias0)) < 1e-4f, "第 2～4 筆也是直通");
  a.tick(fFly, wRun);  // 第 5 筆起取中位數：{5, .1, .1, .1, .1} → 0.1
  CHECK(std::fabs(a.out.rate_body_rads[1] - (0.1f - bias0)) < 1e-4f, "第 5 筆起中位數把單筆爆值剔掉（沒誤刪新值）");
  CHECK(std::isfinite(a.out.tilt_rad) && std::isfinite(a.out.q_wxyz[0]), "之後姿態仍是有限值");

  // 累計：對準中途清掉累加 → 要重新累積滿 padAlign_s 才對準
  {
    Sim c, d;
    c.est.setOnPad(true);
    d.est.setOnPad(true);
    c.pad(0.3, f0, w0);
    d.pad(0.3, f0, w0);
    c.est.clearAccumulators();
    c.pad(0.3, f0, w0);
    d.pad(0.3, f0, w0);
    CHECK(d.est.diag().aligned, "對照：累計 0.6 s 已對準");
    CHECK(!c.est.diag().aligned, "清掉累加後重新累積，0.3 s 還沒對準");
    c.pad(0.3, f0, w0);
    CHECK(c.est.diag().aligned, "再累積到 0.5 s 以上就對準");
  }
  // 計數不倒退：NaN 計數在視窗 reset 後仍累計
  {
    Sim e;
    e.est.setOnPad(true);
    e.pad(1.0, f0, w0);
    e.est.setOnPad(false);
    const float wn[3] = {std::numeric_limits<float>::quiet_NaN(), 0, 0};
    e.tick(fFly, wn);
    e.tick(fFly, wn);
    CHECK(e.est.diag().gyroNonFiniteCount == 2, "前提：NaN 2 筆");
    e.est.flushStale();
    e.tick(fFly, w0);
    CHECK(e.est.diag().gyroNonFiniteCount == 2, "flush 後計數不倒退");
    e.tick(fFly, wn);
    CHECK(e.est.diag().gyroNonFiniteCount == 3, "之後繼續累計");
  }
}

// Issue #81：現行規格是恢復清空後保留水平速度，不清零。
static void prepareFlying(Sim& s, const float f[3], const float w[3]) {
  const float f0[3] = {G, 0, 0};
  const float w0[3] = {0, 0, 0};
  s.est.setOnPad(true);
  s.pad(1.0, f0, w0);
  s.est.setOnPad(false);
  for (int k = 0; k < 200; ++k) s.tick(f, w);
}

static void recoverEstimator(Sim& s, bool clear) {
  s.est.flushStale();
  if (clear) s.est.clearAccumulators();
}

static void testRecoveryKeepsHorizontalVelocity() {
  std::printf("ST-EST-FM20-KEEP-HORIZONTAL（Issue #81）\n");
  const float w0[3] = {0, 0, 0};
  const float f[3] = {G, 2.0f, -3.0f};
  for (int mode = 0; mode < 2; ++mode) {
    Sim s;
    prepareFlying(s, f, w0);
    float R[3][3];
    EstimatorCore::quatToR(s.out.q_wxyz, R);
    const float aE = R[0][0] * f[0] + R[0][1] * f[1] + R[0][2] * f[2];
    const float aN = R[1][0] * f[0] + R[1][1] * f[1] + R[1][2] * f[2];
    const float e0 = s.out.vel_enu_mps[0];
    const float n0 = s.out.vel_enu_mps[1];
    CHECK(std::fabs(e0) > 0.1f && std::fabs(n0) > 0.1f && std::fabs(e0 - n0) > 0.1f,
          "前提：飛行中 E、N 速度都非零且不同");

    recoverEstimator(s, mode == 1);
    s.tick(f, w0, false, 0, false);
    CHECK(!s.out.imuValid, "清空後尚無新樣本");
    CHECK(s.out.vel_enu_mps[0] == e0, "恢復清空後保留 m_vE");
    CHECK(s.out.vel_enu_mps[1] == n0, "恢復清空後保留 m_vN");

    s.t += 0.100;
    s.tick(f, w0);
    CHECK(s.out.vel_enu_mps[0] == e0 && s.out.vel_enu_mps[1] == n0, "恢復後第一筆仍保留 E、N 速度");
    s.tick(f, w0);
    CHECK(std::fabs(s.out.vel_enu_mps[0] - (e0 + aE * 0.001f)) < 1e-5f, "m_vE 從原值繼續積分");
    CHECK(std::fabs(s.out.vel_enu_mps[1] - (n0 + aN * 0.001f)) < 1e-5f, "m_vN 從原值繼續積分");
  }
}

static void testRecoveryClearsImuGap() {
  std::printf("ST-EST-FM20-CLEAR-DT（Issue #81）\n");
  const float w0[3] = {0, 0, 0};
  const float fPrev[3] = {G, 0, 0};
  const float f[3] = {G + 4.0f, 2.0f, -3.0f};
  const float w[3] = {0, 0.5f, 0};
  // 中斷 0、2、100 ms；另測第一筆新樣本沿用中斷前的 seq。
  const int gaps[3] = {0, 2, 100};
  for (int mode = 0; mode < 2; ++mode) {
    for (int g = 0; g < 3; ++g) {
      for (int sameSeq = 0; sameSeq < 2; ++sameSeq) {
        Sim s;
        prepareFlying(s, fPrev, w0);
        float R[3][3];
        EstimatorCore::quatToR(s.out.q_wxyz, R);
        const StateOutC before = s.out;
        recoverEstimator(s, mode == 1);
        for (int k = 0; k < gaps[g]; ++k) s.tick(f, w0, false, 0, false);

        if (sameSeq) {
          // 驅動重開後序號可能重複：中斷前記錄必須已清掉，仍接受這一筆。
          ImuIn im;
          s.t += DT;
          im.t_s = s.t;
          im.seq = s.imuSeq;
          im.valid = true;
          for (int i = 0; i < 3; ++i) {
            im.acc_mps2[i] = f[i];
            im.gyro_rads[i] = w[i];
          }
          s.est.pushImu(im);
          s.est.step(s.t, s.out);
        } else {
          s.tick(f, w);
        }
        CHECK(s.out.imuValid, "恢復後第一筆新樣本立即被接受");
        bool qSame = true;
        for (int i = 0; i < 4; ++i) qSame = qSame && s.out.q_wxyz[i] == before.q_wxyz[i];
        CHECK(qSame, "恢復後第一筆不跨中斷積分姿態");
        for (int i = 0; i < 3; ++i)
          CHECK(s.out.vel_enu_mps[i] == before.vel_enu_mps[i], "恢復後第一筆不跨中斷積分速度");
        CHECK(s.out.alt_m == before.alt_m, "恢復後第一筆不跨中斷積分高度");

        s.tick(f, w);
        CHECK(std::fabs(s.out.tilt_rad - 0.0005f) < 1e-5f, "恢復後第二筆只積分相鄰兩筆的 1 ms（姿態）");
        for (int row = 0; row < 3; ++row) {
          const float a = R[row][0] * f[0] + R[row][1] * f[1] + R[row][2] * f[2] - (row == 2 ? G : 0.0f);
          CHECK(std::fabs(s.out.vel_enu_mps[row] - (before.vel_enu_mps[row] + a * 0.001f)) < 1e-5f,
                "恢復後第二筆只積分相鄰兩筆的 1 ms（速度）");
        }
        CHECK(std::fabs(s.out.alt_m - (before.alt_m + before.vel_enu_mps[2] * 0.001f)) < 1e-4f,
              "恢復後第二筆高度恢復積分");
      }
    }
  }

  // 墊上：第一筆 dt=0 → 零偏追蹤也不跨中斷；第二筆恢復追蹤。
  {
    Sim s;
    s.est.setOnPad(true);
    s.pad(1.0, fPrev, w0);
    const float wPad[3] = {0.01f, 0, 0};
    const float b0 = s.est.diag().gyroBias_rads[0];
    recoverEstimator(s, true);
    s.t += 0.100;
    s.tick(fPrev, wPad);
    CHECK(s.est.diag().gyroBias_rads[0] == b0, "恢復後第一筆不更新零偏追蹤");
    s.tick(fPrev, wPad);
    CHECK(std::fabs(s.est.diag().gyroBias_rads[0] - (b0 + (0.001f / 2.0f) * (0.01f - b0))) < 1e-8f,
          "恢復後第二筆依 1 ms 恢復零偏追蹤");
  }
}
// Issue #71：墊上零偏平均與對準後的零偏追蹤都必須使用中位數濾波後的陀螺。
// 每軸分開測連續 1 拍、2 拍爆值（奇軸用負向），與沒有爆值的對照組逐拍比對。
static void testBiasAverageFiltered() {
  std::printf("ST-EST-BIAS-AVERAGE-FILTERED（Issue #71）\n");
  const float f0[3] = {G, 0, 0};
  const float w[3] = {0.002f, -0.001f, 0.0005f};
  for (int axis = 0; axis < 3; ++axis) {
    for (int run = 1; run <= 2; ++run) {
      Sim s, ref;
      s.est.setOnPad(true);
      ref.est.setOnPad(true);
      for (int k = 1; k <= 600 && !s.est.diag().aligned; ++k) {
        float v[3] = {w[0], w[1], w[2]};
        if (k >= 200 && k < 200 + run) v[axis] += (axis % 2 == 0) ? 0.5f : -0.5f;
        s.tick(f0, v);
        ref.tick(f0, w);
      }
      CHECK(s.est.diag().aligned && ref.est.diag().aligned, "對準完成");
      for (int i = 0; i < 3; ++i) {
        CHECK(std::fabs(s.est.diag().gyroBias_rads[i] - w[i]) < 1e-6f, "零偏平均不受 1～2 拍爆值影響");
        CHECK(std::fabs(s.est.diag().gyroBias_rads[i] - ref.est.diag().gyroBias_rads[i]) < 1e-6f,
              "零偏平均與無爆值對照一致");
      }
    }
  }
}

static void testBiasTrackingFiltered() {
  std::printf("ST-EST-BIAS-TRACKING-FILTERED（Issue #71）\n");
  const float f0[3] = {G, 0, 0};
  const float w[3] = {0.002f, -0.001f, 0.0005f};
  const float wDrift[3] = {0.004f, -0.003f, 0.0025f};
  // 小爆值落在靜止門檻內，大爆值超出靜止門檻；兩者都不該改變零偏追蹤。
  const float amplitudes[2] = {0.02f, 0.5f};
  for (int axis = 0; axis < 3; ++axis) {
    for (int run = 1; run <= 2; ++run) {
      for (int amp = 0; amp < 2; ++amp) {
        Sim s, ref;
        s.est.setOnPad(true);
        ref.est.setOnPad(true);
        for (int k = 0; k < 600; ++k) {
          s.tick(f0, w);
          ref.tick(f0, w);
        }
        CHECK(s.est.diag().aligned && ref.est.diag().aligned, "前提：已對準");
        const float initial = s.est.diag().gyroBias_rads[axis];
        for (int k = 0; k < 100; ++k) {
          s.tick(f0, wDrift);
          ref.tick(f0, wDrift);
        }
        CHECK(std::fabs(s.est.diag().gyroBias_rads[axis] - initial) > 1e-5f, "前提：對準後零偏仍在追蹤");
        bool same = true;
        for (int k = 0; k < 20; ++k) {
          float v[3] = {wDrift[0], wDrift[1], wDrift[2]};
          if (k < run) v[axis] += (axis % 2 == 0) ? amplitudes[amp] : -amplitudes[amp];
          s.tick(f0, v);
          ref.tick(f0, wDrift);
          for (int i = 0; i < 3; ++i) {
            if (!(std::fabs(s.est.diag().gyroBias_rads[i] - ref.est.diag().gyroBias_rads[i]) < 1e-8f)) same = false;
          }
        }
        CHECK(same, "對準後零偏追蹤不受 1～2 拍爆值影響（爆值當拍與之後都同對照組）");
      }
    }
  }
}

int main() {
  testPadAlign();
  testTiltAlign();
  testPadLeveling();
  testGyroIntegration();
  testVerticalKf();
  testImuStale();
  testBaroOutlier();
  testMedianWindow();
  testGyroMedianIntegration();
  testRecoveryFlush();
  testRecoveryKeepsHorizontalVelocity();
  testRecoveryClearsImuGap();
  testBiasAverageFiltered();
  testBiasTrackingFiltered();
  if (g_fail) {
    std::printf("EstimatorCore: FAIL (%d)\n", g_fail);
    return 1;
  }
  std::printf("EstimatorCore: PASS\n");
  return 0;
}
