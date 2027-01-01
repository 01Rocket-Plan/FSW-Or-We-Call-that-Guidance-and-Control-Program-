// ======================================================================
// \title  FlightModeCore.hpp
// \author 殼：MCU 組（EdwardWang+Claude）｜邏輯：Edward 2026-11-14 授權 Claude 照 SSS 填
// \brief  FlightMode 純 C++ 核心（不含 F´、不含 ESP-IDF，主機可測）。
//
// 來源：SSS sss/fsw/flight_mode.py（2026-11-09 版），1:1 移植；與 SSS 不同的地方都標「repo 差異」。
// 填空狀態見 README.md「填空狀態」。FM-20 重啟恢復（管線清空後重算，不重設飛行狀態）：Edward 2026-12-04 定規則並授權（Issue #81），見 restartRecovery()。
// ======================================================================
#ifndef COMPONENTS_MCU_FLIGHTMODE_FLIGHTMODECORE_HPP
#define COMPONENTS_MCU_FLIGHTMODE_FLIGHTMODECORE_HPP

#include <cstdint>

#include "Components/MCU/Platform/PlatformCore.hpp"  // ResetCause、isAbnormalReset（純 C++）

namespace Mcu {

//! 數值＝RocketTypes.FlightModeId（PR #26）。改一邊就要改另一邊。
enum class FmMode : uint8_t {
  PAD_IDLE = 0,
  ARMED = 1,
  LIFTOFF = 2,
  BOOST_PASSIVE = 3,
  BOOST_ACTIVE = 4,
  COAST = 5,
  SEPARATED = 6,
  LS_DESCENT = 7,
  LS_CHUTE = 8,
  LS_LANDED = 9,
  HANGFIRE = 10,
  SEP_FAIL = 11,
  ABORT = 12,
  US_WAIT = 13,
  US_COAST = 14,
  US_CHUTE = 15,
  US_LANDED = 16,
  US_CHUTE_INHIBIT = 17,
};

//! 同一份 tick、兩個部署（SSS ROLE_DS／ROLE_US）。repo 沒有 COMBINED：上下級各一顆 MCU、互不通訊。
enum class FmRole : uint8_t { DS = 0, US = 1 };

// ----------------------------------------------------------------------
// 發射架狀態（架 → 箭，臍帶 UART）。數值＝Components.PadState（PadLink.fpp）
// 與 PadLink::PadToRocketFlag（PadLinkCodec.hpp）。F´ 外殼用 static_assert 對過。
// ----------------------------------------------------------------------
namespace FmPad {
constexpr uint8_t SAFE = 0;
constexpr uint8_t ARMED = 1;
constexpr uint8_t COUNTDOWN = 2;
constexpr uint8_t IGNITION = 3;
constexpr uint8_t RELEASED = 4;
constexpr uint8_t LIFTED_OFF = 5;
constexpr uint8_t HANG_FIRE = 6;
constexpr uint8_t HOLD_ABORT = 7;
constexpr uint8_t NO_LIFTOFF = 8;

constexpr uint8_t FLAG_IGNITER_ON = 1u << 0;
constexpr uint8_t FLAG_THRUST_CONFIRMED = 1u << 1;
constexpr uint8_t FLAG_CLAMP_RELEASED = 1u << 2;
constexpr uint8_t FLAG_ROCKET_LINK_OK = 1u << 3;
}  // namespace FmPad

// ----------------------------------------------------------------------
// [FM-P] 參數：SSS FlightParams 的數字（2026-11-09 版）。HIL 可改，軟體必須有門檻。
// ----------------------------------------------------------------------
struct FmParams {
  float dt_s = 1.0e-3f;            //!< 一拍（1 kHz）
  float a_liftoff_mps2 = 5.0f;     //!< FM-08 離台加速度門檻
  float n_accel_s = 0.020f;        //!< FM-08 離台須持續
  float t_hang_s = 1.0f;           //!< FM-08 點火後沒離台 → HANGFIRE
  float t_fire_lead_s = 0.15f;     //!< FM-08 repo 差異：倒數剩這麼少就先閂 FIRE（臍帶 10 Hz＝0.1 s 一幀＋裕度）
  float v_active_mps = 8.0f;       //!< FM-10 被動 → 主動速度門檻
  float t_passive_min_s = 0.10f;   //!< FM-10 被動段最短
  float t_passive_max_s = 0.50f;   //!< FM-10 被動段最長（備援）
  float a_burnout_mps2 = -5.0f;    //!< FM-11 燃盡加速度門檻
  float n_burnout_s = 0.020f;      //!< FM-11 燃盡須持續
  float t_burnout_min_s = 0.40f;   //!< FM-11 離台後最短窗（防假燃盡）
  float t_burnout_max_s = 8.0f;    //!< FM-11 離台後最長窗
  float t_sep_inhibit_s = 0.80f;   //!< FM-12 進 COAST 後分離抑制窗
  float t_sep_backup_s = 3.0f;     //!< FM-12 進 COAST 後 3 s 分離（Edward 授權，Issue #73；原 4 s）
  float t_sep_fail_s = 5.0f;       //!< FM-13／17 下令後開關仍通 → SEP_FAIL
  float t_chute_ds_s = 1.1f;       //!< FM-14 分離下令後下級開傘（Edward 授權，Issue #73；原 3.1 s）
  float t_chute_us_s = 1.5f;       //!< FM-18 上級開傘（從上級看到分離開關斷開起算；Edward 授權，Issue #79；原 3.2 s）
  float t_land_max_s = 50.0f;      //!< FM-15 著陸備援（離台起算）
  float tilt_abort_rad = 0.5235988f;   //!< FM-06 30°
  float rate_abort_rads = 1.7453293f;  //!< FM-06 100°/s
  float t_abort_hold_s = 1.0f;     //!< FM-06 持續
  float t_abort_min_s = 0.20f;     //!< FM-06 離台後 tip-off 抑制
  float t_watchdog_s = 20.0f;      //!< FM-06 看門狗
  float t_imu_stale_s = 0.020f;    //!< FM-02 IMU 停更新門檻
  float a_high_mps2 = 5.0f;        //!< FM-14 accel_high＝accel_u > 這個（SSS 夾具定義）

  // --- [FM-18b] 上級斷線偵測分離邏輯（Edward 2026-12-31 授權）---
  // 推算全部來自 repo 既有參數，須滿足 T_lock < T_Lock1 < T_Lock2：
  //   T_lock  = t_burnout_min_s (0.40) + t_sep_inhibit_s (0.80) = 1.20 s（1200 ms）
  //   T_Lock1 = t_burnout_min_s (0.40) + t_sep_backup_s  (3.00) = 3.40 s（3400 ms）
  //   T_Lock2 = t_burnout_max_s (8.00) + t_sep_backup_s (3.00) + t_chute_us_s (1.50) = 12.5 s（12500 ms）
  float t_us_sep_lock_s = 1.20f;      //!< T_lock：離台起算鎖定時間；之前斷線一律不採信（Abort 例外）
  float t_us_sep_lock1_s = 3.40f;     //!< T_Lock1：離台起算單獨斷線允許時間；之前須 MPU ±Δt 雙重確認，之後斷線即開始讀秒
  float t_us_backup_s = 12.5f;        //!< T_Lock2（T_us_backup）：離台起算上級備援計時器；時間到不論斷線與 MPU 一律立刻開傘
  float a_us_sep_spike_mps2 = 15.0f;  //!< MPU6050 分離加速度尖峰門檻（三軸合量 |a| ≥ 15 m/s²）
  float t_us_sep_window_s = 0.150f;   //!< ±Δt（150 ms／150 拍）：斷線前後容許的 MPU6050 尖峰比對窗
  float t_us_bw_debounce_s = 0.020f;  //!< 斷線軟體去彈跳窗（20 ms／20 拍，同 n_accel_s／n_burnout_s）

  // --- [FM-18c] 發射台上 MPU6050 自檢（Edward 2026-12-31 決定）---
  float a_us_mpu_pad_tol_mps2 = 5.0f;      //!< 靜置合理範圍：| |a| − 9.80665 | ≤ 此值（沿用 a_liftoff_mps2＝5.0，離台門檻以下的偏差都算靜置）
  float t_us_mpu_pad_fault_s = 1.00f;      //!< 不健康（缺資料／過期／非有限／不合理）連續滿這麼久 → NO-GO（1000 ms）
  float t_us_mpu_pad_recover_s = 1.00f;    //!< NO-GO 後健康連續滿這麼久 → 解除 NO-GO（1000 ms）
  float t_us_bw_pad_fault_s = 1.00f;       //!< 發射台上斷線去彈跳後為斷開，連續滿這麼久 → NO-GO（1000 ms）
  float t_us_bw_pad_recover_s = 1.00f;     //!< 斷線 NO-GO 後去彈跳後為連著，連續滿這麼久 → 解除 NO-GO（1000 ms）
};

// ----------------------------------------------------------------------
// 一拍的輸入。SSS Meas 欄位 → repo 來源，見 README「輸入對照」。
// ----------------------------------------------------------------------
struct FmInputs {
  double t_s = 0.0;  //!< F´ 時間服務

  // --- Estimator StateOut ---
  bool haveState = false;      //!< 收過 StateOut 沒
  float accel_u_mps2 = 0.0f;   //!< ← StateOut.accAxial_mps2
  float v_est_mps = 0.0f;      //!< ← |StateOut.vel_enu_mps|
  float vU_mps = 0.0f;         //!< ← StateOut.vel_enu_mps[2]
  float tilt_rad = 0.0f;       //!< ← StateOut.tilt_rad
  float rate_rads = 0.0f;      //!< ← hypot(rate_body_rads[1], rate_body_rads[2])
  bool imu_fresh = false;      //!< ← StateOut.imuValid
  bool velValid = false;       //!< ← StateOut.velValid
  float alt_m = 0.0f;          //!< ← StateOut.alt_m（只紀錄）

  // --- 電源 ---
  uint8_t uvState = 0;         //!< ← RocketTypes.UvState 數值

  // --- [FM-03] 發射架安檢（repo 差異：SSS 的 seated／loop_ok／ready／ground_link 四條件
  //     由發射架即時判定，箭只看架的結論）。← UmbilicalLink.padStatusOut ---
  bool padLinkOk = false;      //!< 臍帶架狀態夠新（UmbilicalLink padLinkTimeout_s）
  uint8_t padState = FmPad::SAFE;  //!< FmPad::*
  uint8_t padFlags = 0;        //!< FmPad::FLAG_*
  float padCountdown_s = 0.0f; //!< 架倒數剩餘秒（COUNTDOWN 時有效）

  // --- 離散訊號（驅動元件尚無；SIL／SSS 用模擬值餵）---
  bool sep_switch_open = false; //!< 分離面微動開關斷開（DiscreteSample.sepSwitchOpen）
  bool contact_ds = false;      //!< 下級著地
  bool contact_us = false;      //!< 上級著地
  bool sep_ok = false;          //!< FM-12 分離條件（門檻未定 gates D14；目前永遠 false → 走 4 s）

  // --- 上級 MPU6050（UsMcu：usMpu6050.mpuOut → flightMode.mpuIn）---
  bool mpu_valid = false;           //!< MPU6050 樣本有效且未過期
  float mpu_accel_mag_mps2 = 0.0f;  //!< 感測器原生三軸加速度合量 |accel_sensor_mps2|（與擺向無關）
};

//! 地面指令（SSS GroundCmd）。repo：箭上地面指令走 LoRa＋UplinkAuth（HMAC）；
//! 外殼目前沒有來源（PIL 時接），全部 false。點火不在這裡：點火由架決定（gate C15）。
struct FmGroundCmd {
  bool abortValid = false;      //!< 已通過 UplinkAuth 的 ABORT（repo 差異：取代 SSS 密碼）
  bool override_ = false;
  bool gimbal_ds = false;
  bool gimbal_us = false;
  int requestMode = -1;         //!< <0 表示沒有
};

//! 跨拍記憶。欄位照 SSS ModeState。時間 <0 ＝ None。
struct FmState {
  FmMode ds = FmMode::PAD_IDLE;
  FmMode us = FmMode::US_WAIT;
  double t_fire_s = -1;
  double t_liftoff_s = -1;
  double t_coast_s = -1;
  double t_sep_cmd_s = -1;
  float t_hi_s = 0, t_lo_s = 0, t_tilt_s = 0, t_rate_s = 0, imu_stale_s = 0;
  bool motor_on = false;     //!< 只為對照 SSS；箭上沒有點火輸出（點火在架）
  bool sep_fired = false, chute_ds_fired = false, chute_us_fired = false;
  bool abort_done = false, fire_latched = false, us_chute_inhibit = false;
  bool pulse_sep = false, pulse_chute_ds = false, pulse_chute_us = false;

  // --- [FM-18b] 上級斷線偵測跨拍記憶 ---
  uint32_t us_bw_open_ticks = 0;         //!< 斷線連續 HIGH 拍數（去彈跳，1 拍＝1 ms）
  bool us_bw_debounced = false;          //!< 斷線去彈跳後狀態（true＝已斷開）
  bool us_bw_seen_intact = false;        //!< 開機以來是否見過斷線連著（false＝從開機起一路斷開）
  bool us_bw_broken_at_boot = false;     //!< 開機時斷線即已斷（未見過連著即完成去彈跳）→ 走退回做法
  bool us_bw_broken_after_lock = false;  //!< T_lock 之後斷開且目前仍維持斷開（供 T_lock～T_Lock1 雙重確認）
  bool us_sep_suspect = false;           //!< T_lock～T_Lock1 僅見斷線、尚未獲 MPU 確認（可疑）
  double t_us_bw_break_s = -1.0;         //!< 最近一次 T_lock 後去彈跳斷線時刻（<0＝無）
  double t_us_mpu_spike_s = -1.0;        //!< 最近一次 MPU6050 分離尖峰時刻（<0＝無）

  // --- [FM-18c] 發射台上 MPU6050 自檢跨拍記憶 ---
  uint32_t us_mpu_bad_ticks = 0;   //!< 發射台上 MPU 連續不健康拍數
  uint32_t us_mpu_good_ticks = 0;  //!< NO-GO 後 MPU 連續健康拍數
  bool us_mpu_nogo = false;        //!< 上級 MPU 異常，禁止發射（只在發射台上判定；離台後凍結、不影響飛行邏輯）
  uint32_t us_bw_pad_bad_ticks = 0;   //!< 發射台上斷線（去彈跳後）連續斷開拍數
  uint32_t us_bw_pad_good_ticks = 0;  //!< 斷線 NO-GO 後（去彈跳後）連續連著拍數
  bool us_bw_nogo = false;           //!< 上級斷線未接好，禁止發射（只在發射台上判定；離台後凍結、不影響飛行邏輯）
};

//! 事件（SSS FswEvent 的 name）。
enum class FmEvent : uint8_t {
  NONE = 0,
  MODE_CHANGE,
  REJECT_OVERRIDE,
  DROP_GIMBAL_DS,
  GIMBAL_US,
  REJECT_ABORT,
  REJECT_TRANS,
  DROP_FIRE,
  CMD_SEP,
  CMD_CHUTE_DS,
  CMD_CHUTE_US,
  SIDE_CHUTE,
  SEP_FAIL,
  US_SEP_SUSPECT,
  US_BACKUP_CHUTE,
  US_MPU_NOGO,
  US_MPU_GO,
  US_BW_NOGO,
  US_BW_GO,
};

constexpr int kFmMaxEvents = 8;

//! SSS 舵權（_authority）。repo 的 Controller 目前用模式自己判斷，這裡先算出來給遙測／對照。
enum class FmAuthority : uint8_t { CENTER = 0, CLOSED_LOOP = 1, LOCKED_CENTER = 2 };

//! [FM-19] 分離放哪幾顆：MG996R SEP_1–3（Servo kSepBits＝0x07）。
constexpr uint8_t kFmSepMaskAll = 0x07;

// ----------------------------------------------------------------------
// [FM-20] 重啟恢復（Edward 2026-12-04 授權，Issue #81；12-04 更正語意）
// 規則：「繼舵機回中後，清空佇列與所有排程把飽和的積分削掉，然後重新開始」。
// 語意（Edward 更正）：只是「把壞掉的佇列清空、再輸入新鮮的數值重算一次」＝資料／控制管線的
// 清空後重算（flush-and-recompute），**不是把飛行狀態重設**。所以：
//   - FlightMode 的模式、飛行計時（離台／COAST／分離／點火）、FIRE 閂、待送分離／開傘脈衝、
//     已下令／中止／禁傘記憶、NvFlags 閂鎖全部原樣保留（FmState 不動）。
//   - 恢復只動管線：舵機回中 → 清掉過期佇列／視窗／舵機排程 → 積分類累計歸零 → 用新值繼續算
//     （第一個新樣本會瞬間跳值是預期的；中位數視窗重新暖機，前 4 筆直通，不會誤刪）。
// 只有異常重開（isAbnormalReset：WATCHDOG／BROWNOUT／PANIC）才自動走；正常 POWER_ON 不走。
// 階段寫進 NvFlags（phase）這次不做（Edward：先不做）。
// ----------------------------------------------------------------------
enum class FmRecoveryStep : uint8_t {
  NONE = 0,
  CENTER_SERVOS = 1,      //!< 舵機回中：舵權 CENTER（恢復那一拍）
  FLUSH_QUEUES = 2,       //!< 清掉過期佇列／視窗／舵機排程（不含分離、開傘）
  CLEAR_INTEGRATORS = 3,  //!< 積分類累計歸零
  RESUME = 4,             //!< 用新鮮值繼續算（Estimator 重算）
};
constexpr int kFmRecoverySteps = 4;

//! 管線端的恢復動作（由部署拓樸實作：Controller／ActuatorMgr／Estimator）。core 只管順序。
//! 不能碰：FlightMode 狀態、分離／開傘脈衝與計時、NvFlags 閂鎖。
class IRecoveryHooks {
 public:
  virtual ~IRecoveryHooks() = default;
  virtual void centerServos() = 0;      //!< 控制端舵機回中（Controller 鎖中位一拍、ActuatorMgr 丟掉過期舵機命令）
  virtual void flushQueues() = 0;       //!< 清掉 Estimator 中位數視窗／過期 IMU、氣壓樣本，Controller 過期 StateOut
  virtual void clearIntegrators() = 0;  //!< 積分類累計歸零（Estimator 對準累計）
};

//! 給地面站的訊息種類（外殼對應到事件）
enum class FmRestartMsg : uint8_t {
  NONE = 0,
  MCU_RESTARTING = 1,  //!< 看門狗／例外：「MCU 斷訊，正在重啟」
  CHECK_POWER = 2,     //!< 欠壓：「請檢查接線或電力系統」
};

struct FmRecovery {
  bool ran = false;
  ResetCause cause = ResetCause::POWER_ON;
  FmRestartMsg msg = FmRestartMsg::NONE;
  FmRecoveryStep steps[kFmRecoverySteps] = {};  //!< 實際執行順序（測試對順序）
  int nSteps = 0;
};

struct FmOutputs {
  FmMode mode = FmMode::PAD_IDLE;   //!< 這拍要廣播的模式（DS 部署＝ds；US 部署＝us）
  FmAuthority authority = FmAuthority::CENTER;
  bool sepFire = false;             //!< 單拍脈衝 → SepCmd
  uint8_t sepMask = 0;
  bool chuteDs = false;             //!< 單拍脈衝 → chuteCmdOut（驅動元件尚無）
  bool chuteDsSide = false;         //!< SEP_FAIL 側傘
  bool chuteUs = false;
  bool usSepSuspect = false;  //!< [FM-18b] 上級斷線可疑狀態（T_lock～T_Lock1 僅見斷線、待 MPU 或 T_Lock1）
  bool usMpuNoGo = false;     //!< [FM-18c] 發射台上 MPU6050 自檢：true＝上級 MPU 異常，禁止發射
  bool usBreakwireNoGo = false;  //!< [FM-18c] 發射台上斷線自檢：true＝上級斷線未接好，禁止發射
  bool usLaunchNoGo = false;     //!< [FM-18c] usMpuNoGo ∨ usBreakwireNoGo
  FmEvent events[kFmMaxEvents] = {};
  int nEvents = 0;
};

class FlightModeCore {
 public:
  void setParams(const FmParams& p) { m_p = p; }
  const FmParams& params() const { return m_p; }
  void setRole(FmRole r);
  FmRole role() const { return m_role; }
  const FmState& state() const { return m_s; }
  //! 測試用：直接設定跨拍狀態（SSS 測試的 ModeState(ds=COAST, ...) 寫法）
  void setStateForTest(const FmState& s) { m_s = s; }

  //! 每拍一次（1 kHz）。
  void tick(const FmInputs& in, const FmGroundCmd& cmd, FmOutputs& out);

  //! [FM-20] 異常重開（isAbnormalReset）→ 依序：舵機回中 → 清佇列 → 積分歸零 → 繼續，回 true。
  //! 正常開機（POWER_ON 等）什麼都不做，回 false。force＝true 時不看原因直接做
  //! （給「MCU 當機／醒來」之類沒有重開原因的路徑呼叫）。**FlightMode 狀態（FmState）完全不動。**
  //! hooks 可以是 nullptr（部署沒有管線元件，例如 UsMcu）。
  bool restartRecovery(ResetCause cause, IRecoveryHooks* hooks, FmRecovery& rep, bool force = false);
  //! 恢復後第一拍：true 時 tick 的舵權固定 CENTER（只改舵權；脈衝、模式、計時照原本邏輯）。
  bool centerHold() const { return m_centerHold; }

 private:
  void tickUs(const FmInputs& in, const FmGroundCmd& cmd, FmOutputs& out);
  void setDs(FmMode m, FmOutputs& out);
  void setUs(FmMode m, FmOutputs& out);
  void enterLiftoff(double t, FmOutputs& out);
  void maybeCoast(const FmInputs& in, double t, FmOutputs& out);
  void maybeSep(const FmInputs& in, double t, FmOutputs& out);
  void maybeChuteDs(const FmInputs& in, double t, FmOutputs& out);
  void enterAbort(double t, FmOutputs& out);
  void enterSepFail(FmOutputs& out);
  void advanceUs(const FmInputs& in, double t, FmOutputs& out);
  FmAuthority authority() const;
  bool accelHigh(const FmInputs& in) const { return in.accel_u_mps2 > m_p.a_high_mps2; }
  static void addEvent(FmOutputs& out, FmEvent e);
  static void addStep(FmRecovery& rep, FmRecoveryStep st);

  FmParams m_p;
  FmRole m_role = FmRole::DS;
  FmState m_s;
  bool m_centerHold = false;
};

}  // namespace Mcu

#endif
