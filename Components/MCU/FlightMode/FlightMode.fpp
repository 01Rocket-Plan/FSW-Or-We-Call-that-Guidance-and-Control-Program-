module Mcu {

  @ FlightMode 部署角色（SSS ROLE_DS／ROLE_US）
  enum FmRoleId {
    DS = 0
    US = 1
  }

  @ 飛行模式狀態機。邏輯照 SSS flight_mode.py 移植（Edward 2026-11-14 授權）；未填格見 README。
  @ Base ID 0x1400（docs/conventions.md §5）。DsMcu＝role DS；UsMcu＝role US。
  @ 接 rg1kHz，排在 estimator 之後（用這拍的 StateOut）、controller 之前（給這拍的模式）。
  @ 上下級沒有通訊：各自一顆 MCU，各跑自己的 role。
  passive component FlightMode {

    @ rg1kHz
    guarded input port schedIn: Svc.Sched

    @ estimator → 估態（DS）
    guarded input port stateIn: RocketTypes.StateData

    @ powerMonitor／UvState → 欠壓
    guarded input port uvIn: RocketTypes.UvStatePort

    @ → estimator、controller、umbilicalLink、sdLogger、tlmSend、（備用）
    output port modeOut: [6] RocketTypes.ModePort

    @ [FM-IN-2／3] 箭上離散訊號 → 分離面斷線／開關、本級著地（#43 DiscreteData）
    guarded input port discreteIn: RocketTypes.DiscreteData

    @ [FM-18b] 上級 MPU6050 樣本 ← usMpu6050.mpuOut（US 部署分離尖峰確認與離台偵測）
    guarded input port mpuIn: RocketTypes.Mpu6050Data

    @ [FM-03] 發射架安檢結論（架 → 箭，臍帶）← umbilicalLink.padStatusOut（DS 部署）
    guarded input port padStatusIn: Components.PadToRocketPort

    @ [FM-IN-7] → 開傘驅動（#43 ChuteCmdPort；驅動元件 repo 尚無）
    output port chuteCmdOut: RocketTypes.ChuteCmdPort

    @ [FM-18c] → usBreakwire.noGoIn（US 部署：true＝上級自檢 NO-GO，停止心跳並釋放斷線）
    output port usNoGoOut: RocketTypes.UsNoGoPort

    @ → actuatorMgr（DS 分離）
    output port sepCmdOut: RocketTypes.SepCmdPort

    @ → nvFlags：分離已下令（set-only 閂鎖）
    output port sepCommandedOut: Power.SepCommanded

    @ → nvFlags：DS 傘已下令（set-only 閂鎖）
    output port dsChuteCommandedOut: Power.DsChuteCommanded

    @ → nvFlags：讀／寫飛行階段（[FM-20] 預留；Issue #81 規則不寫 phase，目前沒用）
    output port phaseGetOut: Power.PhaseGet
    output port phaseSetOut: Power.PhaseSet

    time get port timeCaller
    command recv port cmdIn
    command reg port cmdRegOut
    command resp port cmdResponseOut
    telemetry port tlmOut
    event port eventOut
    text event port textEventOut
    param get port prmGetOut
    param set port prmSetOut

    telemetry mode: RocketTypes.FlightModeId
    telemetry role: FmRoleId

    event ModeChanged(fromMode: RocketTypes.FlightModeId, toMode: RocketTypes.FlightModeId) \
      severity activity high format "FlightMode {} → {}"
    event SepCommanded(mask: U8) severity activity high format "FlightMode 下令分離 mask=0x{x}"
    event ChuteDsCommanded() severity activity high format "FlightMode 下令下級開傘"
    event ChuteUsCommanded() severity activity high format "FlightMode 下令上級開傘"
    event UsSepSuspect() severity warning high format "FlightMode 上級斷線可疑（MPU 未確認，待 T_Lock1）"
    event UsBackupChuteCommanded() severity warning high format "FlightMode 上級備援計時器 T_Lock2 到期，立刻開傘"

    @ [FM-18c] 發射台上 MPU6050 自檢不通過（缺資料／過期／非有限／靜置不合理）→ 上級 NO-GO
    event UsMpuNoGo() severity warning high format "上級 MPU 異常，禁止發射"
    @ [FM-18c] NO-GO 後 MPU6050 健康持續滿恢復窗 → 解除 NO-GO
    event UsMpuGo() severity activity high format "上級 MPU 恢復正常，解除禁止發射"

    @ [FM-18c] 發射台上斷線去彈跳後為斷開並持續 → 上級 NO-GO
    event UsBreakwireNoGo() severity warning high format "上級斷線未接好，禁止發射"
    @ [FM-18c] 斷線 NO-GO 後去彈跳後連著持續滿恢復窗 → 解除 NO-GO
    event UsBreakwireGo() severity activity high format "上級斷線恢復接好，解除禁止發射"
    event LogicIncomplete() severity warning high format "FlightMode 中止指令來源 PIL 接（FM-04）"

    @ [FM-20] 看門狗／例外重開 → 已走重啟恢復（舵機回中 → 清掉過期佇列／視窗 → 積分歸零 → 用新值重算；飛行狀態不動）
    event RestartRecovery(reason: ResetReason) severity warning high \
      format "MCU 斷訊，正在重啟（{}）：舵機回中、清掉過期佇列、積分歸零、新值重算（FM-20）"

    @ [FM-20] 欠壓重開 → 已走重啟恢復；地面站只需檢查接線／電力
    event RestartCheckPower(reason: ResetReason) severity warning high \
      format "請檢查接線或電力系統（MCU 欠壓重開 {}；已走 FM-20 重啟恢復）"

    @ 部署角色：DsMcu 設 DS、UsMcu 設 US
    param role: FmRoleId default FmRoleId.DS

    @ [FM-18b] 上級斷線互鎖腳位（UsMcu GPIO21 ↔ DsMcu GPIO21 開汲極＋兩級共地，各掛外部 10 kΩ 上拉到 3.3 V）。
    @ Esp32S3Pins.hpp（PR #100）合併後改引用平台腳位表。
    param usBreakwireGpio: U8 default 21

    @ [FM-18c] 下級斷線互鎖腳位（DsMcu GPIO21 ↔ UsMcu GPIO21 開汲極＋兩級共地，各掛外部 10 kΩ 上拉到 3.3 V）。
    @ Esp32S3Pins.hpp（PR #100）合併後改引用平台腳位表。
    param dsBreakwireGpio: U8 default 21

    # [FM-P] 門檻在 FlightModeCore.hpp FmParams（SSS FlightParams 數字）。要 HIL 現場改再開成 F´ param。
  }

}
