module Components {

  @ tlmSend：遙測取樣與邏輯封包排程；Base ID 0x8000；rg100Hz
  @ CorePack 預設 5 Hz（rateDiv=20）、GPS 1 Hz（rateDiv=100）。不做檔案紀錄、不含任務門檻。
  passive component TlmSend {

    sync input port run: Svc.Sched
    @ GNSS 定位輸入（選接；未接或尚未收到樣本時 GPS 頻道送全 0 佔位版面）
    sync input port gnssIn: RocketTypes.GnssData
    @ 依優先層輸出：pktOut[0..3] ＝ P1..P4，拓樸接 comQueue.comIn[1..4]（context.comQueueIndex＝層號）
    output port pktOut: [4] Svc.ComDataWithContext

    time get port timeCaller
    param get port prmGetOut
    param set port prmSetOut
    telemetry port tlmOut
    event port logOut
    text event port logTextOut
    command recv port cmdIn
    command reg port cmdRegOut
    command resp port cmdResponseOut

    @ 預設 APID 速率（tick 間隔）；0＝停用（不佔頻寬）
    @ P1／P2 佔位頻道預設 0＝停用；P3／P4 維持 100／200
    param APID_RATE_DIV_P1: U32 default 0
    param APID_RATE_DIV_P2: U32 default 0
    param APID_RATE_DIV_P3: U32 default 100
    param APID_RATE_DIV_P4: U32 default 200

    sync command SET_ENABLED(apid: U16, enabled: U8)

    telemetry PktsSent: U32
    telemetry TimeNonMonoCount: U32

    event PktSent(apid: U16, seq: U32) \
      severity activity low \
      format "tlmSend apid={} seq={}"

    @ EVT_TIME_NONMONOTONIC：t_s 倒退仍照常送出
    event TimeNonMonotonic(apid: U16, prev_s: F64, now_s: F64) \
      severity warning low \
      format "tlmSend nonmonotonic apid={} prev={} now={}"

    @ CorePack 速率（tick 間隔）；預設 20 @ rg100Hz ＝ 5 Hz；0＝停用
    param APID_RATE_DIV_CORE: U32 default 20
    @ GPS 速率（tick 間隔）；預設 100 @ rg100Hz ＝ 1 Hz；0＝停用
    param APID_RATE_DIV_GPS: U32 default 100
  }

}
