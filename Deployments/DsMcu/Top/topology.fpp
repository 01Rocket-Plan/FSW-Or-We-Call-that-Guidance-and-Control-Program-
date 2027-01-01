module DsMcu {

  @ rateGroupDriver 輸出埠編號（基準時鐘 1 ms）
  enum Ports_RateGroups {
    rg1kHz
    rg100Hz
    rg1Hz
  }

  @ DS 飛控 MCU — SIL 拓樸（Linux）。ESP32 版本在下一個 PR，連線圖相同、只換時鐘與 HAL。
  deployment topology DsMcu {

    # ------------------------------------------------------------ 子拓樸（F´ v4.4.1）
    import CdhCore.Subtopology
    import ComCcsds.Subtopology
    import FileHandling.Subtopology

    # ------------------------------------------------------------ 實例
    instance chronoTime
    instance rg1kHz
    instance rg100Hz
    instance rg1Hz
    instance rateGroupDriver
    instance systemResources
    instance timer
    instance comDriver

    instance platform
    instance silImuFeed
    instance estimator
    instance controller
    instance actuatorMgr
    instance flightMode
    instance dsBreakwire
    instance baroDriverSim
    instance nvFlags

    instance tlmSend
    instance gnssDriver
    instance comQueue
    instance framer
    instance linkDriver
    instance uplinkAuth
    instance umbilicalLink

    # ------------------------------------------------------------ 樣板連線
    command connections instance CdhCore.cmdDisp
    event connections instance CdhCore.events
    telemetry connections instance CdhCore.tlmSend
    text event connections instance CdhCore.textLogger
    health connections instance CdhCore.$health
    param connections instance FileHandling.prmDb
    time connections instance chronoTime

    # ------------------------------------------------------------ F´ 標準連線（照 v4.4.1 部署範本）
    connections ComCcsds_CdhCore {
      CdhCore.events.PktSend -> ComCcsds.comQueue.comPacketQueueIn[ComCcsds.Ports_ComPacketQueue.EVENTS]
      CdhCore.tlmSend.PktSend -> ComCcsds.comQueue.comPacketQueueIn[ComCcsds.Ports_ComPacketQueue.TELEMETRY]
      ComCcsds.fprimeRouter.commandOut -> CdhCore.cmdDisp.seqCmdBuff
      CdhCore.cmdDisp.seqCmdStatus -> ComCcsds.fprimeRouter.cmdResponseIn
    }

    connections ComCcsds_FileHandling {
      FileHandling.fileDownlink.bufferSendOut -> ComCcsds.comQueue.bufferQueueIn[ComCcsds.Ports_ComBufferQueue.FILE]
      ComCcsds.comQueue.bufferReturnOut[ComCcsds.Ports_ComBufferQueue.FILE] -> FileHandling.fileDownlink.bufferReturn
      ComCcsds.fprimeRouter.fileOut -> FileHandling.fileUplink.bufferSendIn
      FileHandling.fileUplink.bufferSendOut -> ComCcsds.fprimeRouter.fileBufferReturnIn
    }

    connections Communications {
      comDriver.allocate -> ComCcsds.commsBufferManager.bufferGetCallee
      comDriver.deallocate -> ComCcsds.commsBufferManager.bufferSendIn
      comDriver.$recv -> ComCcsds.comStub.drvReceiveIn
      ComCcsds.comStub.drvReceiveReturnOut -> comDriver.recvReturnIn
      ComCcsds.comStub.drvSendOut -> comDriver.$send
      comDriver.ready -> ComCcsds.comStub.drvConnected
    }

    # ------------------------------------------------------------ 速率群組
    connections RateGroups {
      timer.CycleOut -> rateGroupDriver.CycleIn

      # 1 kHz：順序就是資料流順序（README「1 kHz 鏈」）
      rateGroupDriver.CycleOut[Ports_RateGroups.rg1kHz] -> rg1kHz.CycleIn
      rg1kHz.RateGroupMemberOut[0] -> silImuFeed.schedIn
      rg1kHz.RateGroupMemberOut[1] -> estimator.schedIn
      rg1kHz.RateGroupMemberOut[2] -> flightMode.schedIn
      rg1kHz.RateGroupMemberOut[3] -> controller.schedIn
      rg1kHz.RateGroupMemberOut[4] -> actuatorMgr.schedIn
      rg1kHz.RateGroupMemberOut[5] -> dsBreakwire.schedIn
      rg1kHz.RateGroupMemberOut[6] -> platform.schedIn

      # 100 Hz（Core 0）：氣壓；無線下行鏈照資料流順序 tlmSend → comQueue → linkDriver（LINK_PHY 預設 WIFI）
      rateGroupDriver.CycleOut[Ports_RateGroups.rg100Hz] -> rg100Hz.CycleIn
      rg100Hz.RateGroupMemberOut[0] -> baroDriverSim.schedIn
      rg100Hz.RateGroupMemberOut[1] -> tlmSend.run
      rg100Hz.RateGroupMemberOut[2] -> comQueue.run
      rg100Hz.RateGroupMemberOut[3] -> linkDriver.run
      # GNSS 加在既有成員之後，保留原本的速率群組埠編號。
      rg100Hz.RateGroupMemberOut[4] -> gnssDriver.schedIn
      rg100Hz.RateGroupMemberOut[5] -> umbilicalLink.schedIn

      # 1 Hz
      rateGroupDriver.CycleOut[Ports_RateGroups.rg1Hz] -> rg1Hz.CycleIn
      rg1Hz.RateGroupMemberOut[0] -> CdhCore.tlmSend.Run
      rg1Hz.RateGroupMemberOut[1] -> FileHandling.fileDownlink.Run
      rg1Hz.RateGroupMemberOut[2] -> systemResources.run
      rg1Hz.RateGroupMemberOut[3] -> ComCcsds.comQueue.run
      rg1Hz.RateGroupMemberOut[4] -> ComCcsds.aggregator.timeout
      rg1Hz.RateGroupMemberOut[5] -> CdhCore.cmdDisp.run
      rg1Hz.RateGroupMemberOut[6] -> CdhCore.$health.Run
      rg1Hz.RateGroupMemberOut[7] -> ComCcsds.commsBufferManager.schedIn
    }

    # ------------------------------------------------------------ DS 資料流
    connections DsChain {
      # 感測 → 估態
      silImuFeed.imuOut -> estimator.imuIn
      baroDriverSim.baroOut -> estimator.baroIn

      # 估態 → 控制、模式
      estimator.stateOut[0] -> controller.stateIn
      estimator.stateOut[1] -> flightMode.stateIn

      # 模式廣播
      flightMode.modeOut[0] -> estimator.modeIn
      flightMode.modeOut[1] -> controller.modeIn
      flightMode.modeOut[3] -> dsBreakwire.modeIn
      dsBreakwire.dsLiftoffLatchedGetOut -> nvFlags.dsLiftoffLatchedGet
      dsBreakwire.dsLiftoffLatchedSetOut -> nvFlags.dsLiftoffLatchedSet

      # 控制 → 作動
      controller.finCmdOut -> actuatorMgr.finCmdIn
      flightMode.sepCmdOut -> actuatorMgr.sepCmdIn

      # FlightMode → NV 閂鎖
      flightMode.sepCommandedOut -> nvFlags.sepCommanded
      flightMode.dsChuteCommandedOut -> nvFlags.dsChuteCommanded
      flightMode.phaseGetOut -> nvFlags.phaseGet
      flightMode.phaseSetOut -> nvFlags.phaseSet

      # 待接（其他組模組還不能用真 F´ 編譯，見 README「還沒接的」）：
      #   actuatorMgr.servoCmdOut → servoDriverSim.cmdIn
      #   actuatorMgr.sepCmdOut   → sepServoDriverSim.cmdIn
      #   powerMonitor UvState    → actuatorMgr.uvIn／flightMode.uvIn
      #   flightMode.modeOut[3] 已接 dsBreakwire.modeIn；modeOut[5] 待接 sdLogger
    }

    # ------------------------------------------------------------ GNSS（C6）
    # fixOut[0]（遙測）與 fixOut[1]（紀錄）本次都不接線。
    # DsMcu 的 tlmSend 尚無 GNSS 輸入（Issue #87），也尚無 sdLogger。
    # 驅動會略過未接線的輸出；絕不接 estimator。

    # ------------------------------------------------------------ 無線下行鏈（Issue #60）
    connections WirelessDownlink {
      # tlmSend 依優先層輸出 → comQueue 對應層（P0 留給關鍵事件來源）
      tlmSend.pktOut[0] -> comQueue.comIn[1]
      tlmSend.pktOut[1] -> comQueue.comIn[2]
      tlmSend.pktOut[2] -> comQueue.comIn[3]
      tlmSend.pktOut[3] -> comQueue.comIn[4]

      # comQueue → framer → linkDriver；linkDriver 忙碌／就緒回 comQueue
      comQueue.buffOut -> framer.comIn
      framer.framedOut -> linkDriver.dataIn
      linkDriver.comStatusOut -> comQueue.comStatusIn

      # 待接：comQueue.comIn[0] ← P0 事件來源（Issue #87，須另行核准）；
      #       tlmSend 的頻道輸入（tlmIn，合約 §9）；linkDriver.healthOut → 健康監看
    }

    # ------------------------------------------------------------ 無線上行鏈與中止 ACK 回傳
    connections WirelessUplink {
      # 鏈路驅動（載體中性，預設 LINK_PHY=WIFI）上行原始幀 → UplinkAuth 解幀＋HMAC＋防重放＋白名單
      linkDriver.dataOut -> uplinkAuth.dataIn
      # 即時飛行模式 → UplinkAuth（白名單模式檢查用）
      flightMode.modeOut[2] -> uplinkAuth.modeIn
      # 驗證通過之 ACK（type=0x05）→ comQueue.comIn[1]（P1 保證送達 FIFO、先於所有 P1 遙測；
      # 維持 Issue #87 凍結的 comQueue.comIn[0] 不動，待 #87 核准後可單行改接 P0）
      uplinkAuth.ackOut -> comQueue.comIn[1]
    }

    # ------------------------------------------------------------ 臍帶鏈路外殼（#37-3；UART2 GPIO47／48 硬體延後處理）
    connections Umbilical {
      # 飛行模式 → UmbilicalLink（modeOut[3] 已接 dsBreakwire.modeIn）
      flightMode.modeOut[4] -> umbilicalLink.modeIn
      # TODO: umbilicalLink.padStatusOut -> flightMode.padStatusIn
      #   接進 FlightMode 輸入，另開 PR，須 Edward 明確同意並本人合併

      # TODO(無線組 / MCU/us-nogo-ignition-interlock 合併後補接)：
      #   dsBreakwire.usGoOut -> umbilicalLink.usGoIn（上級斷線點火互鎖；usGoIn_handler 已實作，此線尚未接上；接上時同時把 UmbilicalLinkParams 的 requireUsInterlock 設成 true）
      # 待接：
      #   umbilicalLink.uartOut／uartIn ↔ DsMcu UART2（GPIO47／48，PINMAP 標為預留 TBD、延後處理）
      #   BIT 彙整來源 → umbilicalLink.bitIn（目前未接，m_haveBit=false → computeReady() 恆為 false，fail-safe）
    }

  }

}
