// ======================================================================
// \title  MedianWindow.hpp
// \author MCU 組（唐德遠）
// \brief  固定視窗中位數濾波（Issue #71：IMU 陀螺爆值剔除）。
//         純 C++14 標頭檔：不含 F´、不動態配置、不 sleep、不讀時間。
//
// 做法：每一軸各一個 N 筆環形緩衝（N 為奇數，預設 5）。每收到一筆新樣本就把它
//       換掉最舊的一筆，輸出「目前視窗內 N 筆的中位數」（取排序後正中間那筆）。
//
// 為什麼中位數：爆值只是少數幾筆離群，排序後落在兩端，不會被選中；
//   視窗內只要「好樣本」佔多數（N=5 → 連續爆值最多 2 筆）輸出就不受影響。
//
// 延遲：視窗是「最近 N 筆」，所以對緩變訊號輸出落後 (N−1)/2 筆（N=5 → 2 筆）。
//       每筆的時間＝IMU 取樣週期（DsMcu：rg1kHz → 1 ms，見 README）。
//
// 已知極限（Issue #71，Edward 12/3 留言）：只擋得住連續 (N−1)/2 筆（N=5 → 2 筆）爆值；
//       連續 3 筆以上爆值會變成視窗多數，直接通過。
//
// 只做「選取」不做算術（沒有加減乘除），所以輸出一定是輸入裡的某一筆，
//       與浮點型別（float／double，STM32 備援的 float＋Kahan）無關，位元不變。
//
// 初始化（前 N−1 筆，視窗還沒滿）：直接穿透當拍原始樣本（不做部分視窗中位數），
//       第 N 筆起才輸出中位數。理由：樣本數少於 N 時沒有「多數」可言；
//       前 N−1 筆發生在上電／重啟後的前 4 ms，墊上對準另外用 0.5 s 平均，影響可忽略。
//
// 非有限值（NaN／Inf）：視為壞樣本，不進視窗排序（NaN 會破壞比較順序），
//       改用「上一筆輸出」代替（還沒有輸出時用 0），並累計 nonFiniteCount()。
// ======================================================================
#ifndef COMPONENTS_MCU_ESTIMATOR_MEDIANWINDOW_HPP
#define COMPONENTS_MCU_ESTIMATOR_MEDIANWINDOW_HPP

#include <cmath>
#include <cstdint>

namespace Mcu {

template <typename T, unsigned N = 5>
class MedianWindow {
  static_assert(N >= 3 && (N % 2) == 1, "MedianWindow 的視窗大小要是 ≥3 的奇數");

 public:
  static constexpr unsigned kWindow = N;

  MedianWindow() { reset(); }

  void reset() {
    for (unsigned i = 0; i < N; ++i) m_buf[i] = T(0);
    m_head = 0;
    m_count = 0;
    m_last = T(0);
    m_nonFinite = 0;
  }

  //! 丟進一筆新樣本，回傳這一拍的輸出。
  T push(T x) {
    if (!std::isfinite(x)) {
      ++m_nonFinite;
      x = m_last;
    }
    m_buf[m_head] = x;
    m_head = (m_head + 1) % N;
    if (m_count < N) ++m_count;

    T y;
    if (m_count < N) {
      y = x;  // 視窗未滿：穿透
    } else {
      T s[N];
      for (unsigned i = 0; i < N; ++i) s[i] = m_buf[i];
      // 插入排序（N 很小，固定上限，無配置）
      for (unsigned i = 1; i < N; ++i) {
        const T v = s[i];
        unsigned j = i;
        while (j > 0 && s[j - 1] > v) {
          s[j] = s[j - 1];
          --j;
        }
        s[j] = v;
      }
      y = s[N / 2];
    }
    m_last = y;
    return y;
  }

  bool full() const { return m_count >= N; }
  uint32_t nonFiniteCount() const { return m_nonFinite; }

 private:
  T m_buf[N];
  unsigned m_head;
  unsigned m_count;
  T m_last;
  uint32_t m_nonFinite;
};

}  // namespace Mcu

#endif
