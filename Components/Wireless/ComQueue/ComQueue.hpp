// ======================================================================
// \title  ComQueue.hpp
// \brief  comQueue F´ 外殼（passive；run 掛 Core 0 rg100Hz）。P0..P4 規則全在 ComQueueCore。
//
// comIn[k] ＝ 優先層 Pk（埠號就是層號）；guarded → F´ 元件 mutex 已序列化各 comIn。
// run（sync）另用 m_coreLock 跟 comIn 互斥，再把 Core 吐出的幀「放開鎖之後」才往下游送
// （下游 framer → linkDriver.comStatusOut 會同步回呼 comStatusIn，不可在持鎖時呼叫）。
// 每次 run：先 runEmit 取 1 幀（同時推進丟包節流／高水位），之後每送 1 幀就重看 鏈路驅動（linkDriver）忙碌狀態，
// 最多 maxPktsPerRun 幀；鏈路驅動回報忙碌就停，不會把幀取出來又送不出去。
//
// Issue #64：分層排程（tier1＝P0..P2、tier2＝P3..P4）由參數 tier1Slots／tier2Slots 啟用；
// 每 statsPeriod_ticks 自組一幀佇列統計（LogicalPacket type=0x01、apid=kApidQueueStats）
// 入自己的 P3，靠 tier2 保底時槽送出。
// 逐 apid 丟包事件：Core 的 onApidDrop → log_WARNING_LO_ApidDrop；
// 遙測 LastDropApid／LastDropCount 由 writeTlm 寫出。
// Issue #64 後續 F-4：tier1 內份額（參數 tier1ShareP0/P1/P2，預設 1/3/1）；
// 被拒絕時 Core 回呼 onShareConfigRejected → 事件 ShareConfigRejected（保留原設定）；
// 遙測 EventShareDelayed 由 writeTlm 寫出。
// ======================================================================
#ifndef COMPONENTS_WIRELESS_COMQUEUE_HPP
#define COMPONENTS_WIRELESS_COMQUEUE_HPP

#include "Components/Wireless/ComQueue/ComQueueComponentAc.hpp"
#include "Components/Wireless/ComQueue/ComQueueCore.hpp"
#include "Os/Mutex.hpp"

namespace Components {

class ComQueue final : public ComQueueComponentBase, private IComQueueEvents {
 public:
  explicit ComQueue(const char* compName);
  ~ComQueue() override = default;

  //! 遙測寫出間隔（rg100Hz 下 100 拍＝1 Hz）
  static constexpr U32 kTlmEveryTicks = 100;
  //! 佇列統計幀的 apid（待首席對照 TELEMETRY_EVENT_DICTIONARY.md 確認）
  static constexpr U16 kApidQueueStats = 0x031;
  //! 佇列統計幀的 source（DS 0x01）
  static constexpr U8 kQueueStatsSource = 0x01;

 private:
  // ---- 埠
  void comIn_handler(FwIndexType portNum, Fw::Buffer& data, const ComCfg::FrameContext& context) override;
  void run_handler(FwIndexType portNum, U32 context) override;
  void comStatusIn_handler(FwIndexType portNum, Fw::Success& condition) override;

  // ---- 參數
  void parameterUpdated(FwPrmIdType id) override;
  void parametersLoaded() override;
  void loadParams();

  // ---- Core 事件
  void onQueueFullDrop(ComPriority p, uint32_t dropCount) override;
  void onApidDrop(uint16_t apid, uint32_t dropped, uint32_t rejected) override;
  void onTierConfigRejected(uint8_t tier1Slots, uint8_t tier2Slots) override;
  void onShareConfigRejected(uint8_t p0Share, uint8_t p1Share, uint8_t p2Share) override;

  void sendFrame();
  void writeTlm();
  //! 組佇列統計幀並入自己的 P3（呼叫端須持 m_coreLock）
  void enqueueQueueStats();

  ComQueueCore m_core;
  Os::Mutex m_coreLock;
  //! 鏈路驅動（linkDriver）回報的忙碌狀態；開機先當忙碌，等鏈路驅動 READY 送 SUCCESS
  bool m_linkBusy;
  bool m_paramsLoaded;
  U32 m_tlmDiv;
  //! 統計幀節流（拍）
  U32 m_statsDiv;
  //! 統計幀週期（拍）；loadParams() 讀一次參數，run_handler 不再每拍 paramGet
  U32 m_statsPeriod;
  //! 統計幀 seq（此 apid 自己的計數）
  U32 m_statsSeq;
  //! 下游 framer.comIn 在呼叫內同步處理（全鏈被動）→ 單一暫存即可
  ComFrame m_txFrame;
};

}  // namespace Components

#endif
