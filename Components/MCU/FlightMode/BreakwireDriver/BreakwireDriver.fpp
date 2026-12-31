module Mcu {

  @ 上級斷線互鎖與分離偵測驅動（UsMcu GPIO21 ↔ DsMcu GPIO21 開汲極＋兩級共地，各掛外部 10 kΩ 上拉到 3.3 V）。
  @ Base ID 0x1480（FlightMode 0x1400 ＋ 0x80）。接 rg1kHz，排在 flightMode 之前。
  @ Phase 1（架上）：GO 送 50 ms／50 ms 心跳方波、NO-GO 釋放；依下級每 50 ms 的 5 ms 在線脈衝判斷連著，
  @   連續 300 ms 沒收到下級脈衝 → 回報 sepSwitchOpen=true（交給 FlightMode 既有去彈跳與退回做法）。
  @ Phase 2（交接後）：偵測下級持續拉低滿 20 ms 後永久釋放輸出，改為純輸入讀斷線（LOW＝連著、HIGH＝斷開）。
  @ 不新增遙測頻道。
  passive component BreakwireDriver {

    @ rg1kHz（排在 flightMode 之前）
    guarded input port schedIn: Svc.Sched

    @ ← flightMode.usNoGoOut（true＝上級自檢 NO-GO，停止心跳並釋放腳位）
    guarded input port noGoIn: RocketTypes.UsNoGoPort

    @ → flightMode.discreteIn（DiscreteSample.sepSwitchOpen）
    output port discreteOut: RocketTypes.DiscreteData

    time get port timeCaller
    event port eventOut
    text event port textEventOut

    @ Phase 1 → Phase 2 交接完成（偵測到下級離台後持續拉低）
    event UsHandoffLatched() severity activity high format "上級斷線偵測已交接進入飛行模式（Phase 2）"

    @ Phase 1 連續 300 ms 沒收到下級在線脈衝 → 回報斷線斷開（交給 FlightMode 既有去彈跳與退回做法）
    event UsDsLinkLost() severity warning high format "上級 300 ms 未收到下級在線脈衝，判定斷線斷開"

    @ 判定斷開後又收到下級在線脈衝
    event UsDsLinkSeen() severity activity high format "上級重新收到下級在線脈衝，判定斷線連著"
  }

}
