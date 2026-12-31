// ChuteCore：上級開傘 SG90 驅動（ChuteServoDriver／ChuteServoDriverSim）共用的無框架核心。
// 依據 docs/hardware/PINMAP.md v1.0：上級降落傘 1×SG90，轉 90°，依計時器執行（§1、§1.1）；
// UsMcu GPIO4，LEDC ch 0，timer 0，50 Hz（§4）。
// 計時器在 FlightMode（FM-18，t_chute_us_s，從上級分離開關斷開起算），本核心不自己計時：
// 只在收到 FlightMode 經 chuteCmdOut 送來的 ChuteCmd（stage = US、valid）時開傘。
// 時間只由 tick() 推進，不 sleep、不讀系統時間。
#ifndef SERVO_CHUTECORE_HPP
#define SERVO_CHUTECORE_HPP
#include <cstdint>

namespace ChuteServo {

enum class DrvState : uint8_t { OFF, INIT, SELFTEST, READY, FAULT };
enum class UvState : uint8_t { NOMINAL, UV_WARN, UV_SHED, UV_CRITICAL };
// 數值與 FPP Components.ServoModel／ServoRole 相同
enum class ServoModel : uint8_t { SG90 = 0, MG996R = 1, MG92B = 2 };
enum class ServoRole : uint8_t { TAIL = 0, GIMBAL = 1, SEP = 2, CHUTE = 3 };
// 丟棄原因碼（事件 CmdDropped 的 reason）
enum class DropReason : uint8_t {
  NOT_READY = 1,    // 還沒 READY
  SEQ = 2,          // seq 沒有比上一筆新
  INVALID = 3,      // valid = false
  WRONG_STAGE = 4,  // stage 不是 US（下級沒有開傘作動器，PINMAP §1）
  FAULT_HOLD = 5,   // 已在 FAULT，保持關閉
};
enum class FaultReason : uint8_t { SELFTEST_FAIL = 1, SELFTEST_TIMEOUT = 2, MODEL_ROLE_MISMATCH = 3 };

constexpr uint8_t kStageDs = 0;
constexpr uint8_t kStageUs = 1;

struct ChuteCmd {
  double t_s = 0.0;
  uint32_t seq = 0;
  uint8_t stage = kStageUs;
  bool side = false;
  bool valid = false;
};

struct ChuteParams {
  // 關閉／開啟脈寬。PINMAP §1：上級 SG90「轉 90°」；§8 第 5 項：開／關角度與方向 TBD（伺服組）。
  // 預設 closed = 1500 µs（中位）、open = 2000 µs（中位 +90°，SG90 1000–2000 µs ↔ −90°…+90°）。
  // 若機構方向相反，把 open_us 設成 1000。TODO verify on bench.
  uint16_t closed_us = 1500;
  uint16_t open_us = 2000;
  uint16_t pulse_min_us = 1000;
  uint16_t pulse_max_us = 2000;
  float selftest_deadline_s = 1.0f;
  float tick_hz = 1000.0f;  // schedIn 頻率
  ServoModel model = ServoModel::SG90;
  ServoRole role = ServoRole::CHUTE;
};

struct IChuteHw {
  virtual ~IChuteHw() = default;
  // true = 自測通過；false = 尚未完成（逾時由核心判斷）；fail = true 表示明確失敗
  virtual bool selfTestDone(bool& fail) = 0;
};

struct IChuteSink {
  virtual ~IChuteSink() = default;
  virtual void pwmOut(uint16_t used_us) = 0;
  virtual void evEnterReady() = 0;
  virtual void evEnterFault(FaultReason r) = 0;
  virtual void evCmdDropped(uint32_t seq, DropReason r) = 0;
  virtual void evChuteDeployed(uint16_t open_us) = 0;
  virtual void evChuteAlreadyDeployed() = 0;
  virtual void evUvSeen(UvState st) = 0;
  virtual void evModelRoleMismatch(ServoModel model, ServoRole role) = 0;
};

class ChuteCore {
 public:
  ChuteCore(const ChuteParams& p, IChuteHw& hw, IChuteSink& sink) : m_p(p), m_hw(hw), m_sink(sink) {}
  void configure(const ChuteParams& p) { if (m_state == DrvState::OFF) m_p = p; }  // 只在 OFF 生效
  void start();  // OFF→INIT
  void tick();   // 每個 schedIn 一次
  void cmdIn(const ChuteCmd& c);
  void uvIn(UvState st);

  DrvState drvState() const { return m_state; }
  uint32_t lastSeq() const { return m_lastSeq; }
  bool deployed() const { return m_deployed; }
  uint16_t pulse_us() const { return m_pulse; }
  UvState uvState() const { return m_uv; }
  uint32_t dropCount() const { return m_drop; }

 private:
  uint16_t clampUs(uint16_t v) const;
  bool paramsOk() const;
  void enter(DrvState s);
  void drop(uint32_t seq, DropReason r);
  ChuteParams m_p; IChuteHw& m_hw; IChuteSink& m_sink;
  DrvState m_state = DrvState::OFF;
  uint16_t m_pulse = 0;
  bool m_deployed = false;       // 只開一次：開了就保持 open_us，直到重新開機
  uint32_t m_lastSeq = 0; bool m_haveSeq = false;
  uint32_t m_stateTicks = 0;
  UvState m_uv = UvState::NOMINAL;
  uint32_t m_drop = 0;
  bool m_dropLogged = false;     // 同原因連續丟棄只記第一筆
  DropReason m_lastDrop{};
  bool m_alreadyLogged = false;  // 開傘後重複命令只記第一筆 ChuteAlreadyDeployed
};

}  // namespace ChuteServo
#endif
