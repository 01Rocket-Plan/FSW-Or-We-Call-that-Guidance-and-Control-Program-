module Components {

  @ 下行優先層（P0 最高；分層表見 README，Edward 2026-11-08 定案）
  @ （FPP 名用 ComQueuePriority，避免跟 C++ Core 的 Components::ComPriority 撞名）
  enum ComQueuePriority : U8 {
    @ 關鍵事件＋GNSS fix：模式轉移、指令被拒、ABORT 回覆、SEP 分離、開傘、IMU 失效、低壓卸載；
    @ GNSS fix 只留最新一筆（新 fix 覆蓋未送出的舊 fix）
    P0 = 0
    @ 導航：Estimator 姿態／傾角／速度、IMU
    P1 = 1
    @ 健康：flightMode 週期、電源三軌、舵面指令角
    P2 = 2
    @ 診斷：handshake、佇列 HWM／丟包數、GNSS data age
    P3 = 3
    @ 可犧牲：相機縮圖／分塊、除錯文字事件
    P4 = 4
  }

  @ comQueue：P0..P4 嚴格優先 FIFO；Base ID 0x8200
  @ passive＋guarded comIn（多 rate group 入列，元件 mutex）；run＝sync，僅掛 Core 0 rg100Hz
  @ 每 run 最多吐 maxPktsPerRun 幀；全層滿丟最新（登記為只留最新的 apid 除外）；comStatusIn 忙碌不推進
  @ Viktor：若拓樸量測顯示 rg 預算爆掉，再改 active
  passive component ComQueue {

    @ 各優先層入列（多元件／不同 rate group → guarded 互斥）
    guarded input port comIn: [5] Svc.ComDataWithContext

    @ Core 0 rg100Hz；每拍最多 maxPktsPerRun 包
    sync input port run: Svc.Sched

    @ 下一幀 → framer.comIn
    output port buffOut: Svc.ComDataWithContext

    @ 鏈路驅動（linkDriver）忙碌／就緒
    @ F´ v4：通訊狀態埠是 Fw.SuccessCondition（舊 stub 的 Svc.ComStatus 在真 F´ 不存在）
    sync input port comStatusIn: Fw.SuccessCondition

    time get port timeCaller
    param get port prmGetOut
    param set port prmSetOut
    telemetry port tlmOut
    event port logOut
    text event port logTextOut
    command recv port cmdIn
    command reg port cmdRegOut
    command resp port cmdResponseOut

    param depthP0: U8 default 8
    param depthP1: U8 default 8
    param depthP2: U8 default 8
    param depthP3: U8 default 4
    param depthP4: U8 default 4

    @ 單次 run 最多送出的封包數（≥1）
    param maxPktsPerRun: U8 default 4

    telemetry QueueHwmP0: U8
    telemetry QueueHwmP1: U8
    telemetry QueueHwmP2: U8
    telemetry QueueHwmP3: U8
    telemetry QueueHwmP4: U8
    telemetry DropCountTotal: U32
    telemetry HighWater: U8

    event QueueFullDrop(pri: ComQueuePriority, dropCount: U32) \
      severity warning low \
      format "comQueue full drop pri={} count={}"

    event HighWaterMark() \
      severity activity low \
      format "comQueue high water"

    @ ---- Issue #64：分層排程（新參數／遙測／事件一律加在最後，不動既有順序）----

    @ tier1（P0..P2）每週期保留的發送時槽數；與 tier2Slots 皆 0 時關閉分層（舊行為）
    param tier1Slots: U8 default 4

    @ tier2（P3..P4）每週期保留的發送時槽數
    param tier2Slots: U8 default 1

    @ 佇列統計幀（入自己的 P3）的發送間隔（拍，rg100Hz；500＝5 s）
    param statsPeriod_ticks: U16 default 500

    @ 畸形幀總數（長度不足／過長／apid 超過 11 bit）
    telemetry RejectMalformed: U32

    @ tier1 已送出幀數
    telemetry Tier1Sent: U32

    @ tier2 已送出幀數
    telemetry Tier2Sent: U32

    @ 最近一次丟包事件的 apid（0＝未記錄）
    telemetry LastDropApid: U16

    @ 最近一次丟包事件的累計數
    telemetry LastDropCount: U32

    @ 逐 apid 丟包／拒收事件（沿用 1 次／100 tick 節流）
    event ApidDrop(apid: U16, dropped: U32, rejected: U32) \
      severity warning low \
      format "comQueue apid drop apid={} dropped={} rejected={}"

    @ tier1Slots／tier2Slots 設定被拒絕（只有一邊是 0，或總和超過 255）；保留原設定。同一組值只發一次
    event TierConfigRejected(tier1Slots: U8, tier2Slots: U8) \
      severity warning low \
      format "comQueue tier config rejected tier1Slots={} tier2Slots={} (kept previous)"

    @ ---- Issue #64 後續 F-4：tier1 內份額（新參數／遙測／事件一律加在最後）----

    @ tier1 內 P0 保留份額（份額週期格子數）；與 P1／P2 皆 0 時關閉份額（舊行為）。
    @ 部分為 0 或總和超過 255 會被拒絕（保留原設定）
    param tier1ShareP0: U8 default 1

    @ tier1 內 P1 保留份額
    param tier1ShareP1: U8 default 3

    @ tier1 內 P2 保留份額
    param tier1ShareP2: U8 default 1

    @ 事件因份額用完而被延後的總次數（每個事件最多計一次；份額關閉時為 0）
    telemetry EventShareDelayed: U32

    @ tier1ShareP0／P1／P2 設定被拒絕（部分為 0，或總和超過 255）；保留原設定。同一組值只發一次
    event ShareConfigRejected(p0Share: U8, p1Share: U8, p2Share: U8) \
      severity warning low \
      format "comQueue share config rejected p0={} p1={} p2={} (kept previous)"
  }

}
