module Mcu {

  @ 下級斷線互鎖驅動（DsMcu GPIO21 ↔ UsMcu GPIO21 開汲極＋兩級共地，各掛外部 10 kΩ 上拉到 3.3 V）。
  @ Base ID 0x1480（DsMcu 部署空間，FlightMode 0x1400 ＋ 0x80）。接 rg1kHz，排在 flightMode 之後、platform 之前。
  @ Phase 1（架上，PAD_IDLE／ARMED／HANGFIRE）：每 50 ms 在線路 HIGH 時拉低 5 ms 發在線脈衝給上級，
  @   並監看上級 10 Hz 心跳方波（量測時排除自己的脈衝）；
  @   有效方波 → usGoOut(true)；逾 300 ms 無有效半週期（斷電／當機／NO-GO／斷線／短路／雜訊）→ usGoOut(false) 撤掉 RocketStatus.ready。
  @ 開機：異常重開（WATCHDOG／BROWNOUT／PANIC）且 NvFlags dsLiftoffLatched 已記錄離台 → 直接進 Phase 2；
  @   正常上電／軟體重開 → 清除離台紀錄，維持 Phase 1。
  @ Phase 2（離台後）：收到 flightMode 進入飛行態後持續拉低（LOW），供上級分離斷線偵測，並忽略上級狀態。
  @ 不新增遙測頻道。
  passive component DsBreakwireDriver {

    @ rg1kHz（排在 flightMode 之後、platform 之前）
    guarded input port schedIn: Svc.Sched

    @ ← flightMode.modeOut（監看下級自身離台觸發，決定 Phase 1 → Phase 2 交接）
    guarded input port modeIn: RocketTypes.ModePort

    @ → umbilicalLink.usGoIn（上級互鎖結論：true＝GO、false＝NO-GO）
    output port usGoOut: RocketTypes.UsInterlockPort

    @ → nvFlags.dsLiftoffLatchedGet（讀離台紀錄）
    output port dsLiftoffLatchedGetOut: Power.DsLiftoffLatchedGet

    @ → nvFlags.dsLiftoffLatchedSet（寫／清除離台紀錄）
    output port dsLiftoffLatchedSetOut: Power.DsLiftoffLatchedSet

    time get port timeCaller
    event port eventOut
    text event port textEventOut

    @ 架上逾 300 ms 未收到上級有效心跳 → NO-GO（回報地面站並撤掉 RocketStatus.ready）
    event UsInterlockNoGo() severity warning high format "未收到上級狀態，禁止發射"

    @ 架上收到上級有效心跳 → GO（解除上級禁止發射）
    event UsInterlockGo() severity activity high format "已收到上級正常心跳，解除上級禁止發射"

    @ 下級離台，斷線切換為持續拉低（Phase 2）
    event DsBreakwireHoldLow() severity activity high format "下級離台，斷線切換為持續拉低（Phase 2）"

    @ 異常重開且 NvFlags 已記錄離台 → 開機直接持續拉低（Phase 2）
    event DsBreakwireResumeHoldLow() severity warning high format "下級異常重開且已離台，斷線直接持續拉低（Phase 2）"

    @ 離台紀錄寫入或清除失敗
    event DsLiftoffFlagWriteFail() severity warning high format "下級離台紀錄寫入 NvFlags 失敗"
  }

}
