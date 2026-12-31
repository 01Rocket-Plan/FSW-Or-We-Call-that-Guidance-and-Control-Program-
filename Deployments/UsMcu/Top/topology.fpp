module UsMcu {

  @ rateGroupDriver 輸出埠編號（基準時鐘 1 ms）
  enum Ports_RateGroups {
    rg1kHz
    rg100Hz
    rg1Hz
  }

  @ US 飛控 MCU — SIL 拓樸（Linux）。不含 Controller／ActuatorMgr／尾翼 ServoDriver，
  @ 不負責級間分離（gate A9）。只管上級自己的傘、紀錄、相機。
  deployment topology UsMcu {

    import CdhCore.Subtopology
    import ComCcsds.Subtopology
    import FileHandling.Subtopology

    instance chronoTime
    instance rg1kHz
    instance rg100Hz
    instance rg1Hz
    instance rateGroupDriver
    instance systemResources
    instance timer
    instance comDriver

    instance platform
    instance flightMode
    instance usMpu6050
    instance usDht22
    instance sdLogger
    instance nvFlags
    instance chuteServoDriverSim
    instance gnssDriver

    command connections instance CdhCore.cmdDisp
    event connections instance CdhCore.events
    telemetry connections instance CdhCore.tlmSend
    text event connections instance CdhCore.textLogger
    health connections instance CdhCore.$health
    param connections instance FileHandling.prmDb
    time connections instance chronoTime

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

    connections RateGroups {
      timer.CycleOut -> rateGroupDriver.CycleIn

      rateGroupDriver.CycleOut[Ports_RateGroups.rg1kHz] -> rg1kHz.CycleIn
      rg1kHz.RateGroupMemberOut[0] -> flightMode.schedIn
      rg1kHz.RateGroupMemberOut[1] -> chuteServoDriverSim.schedIn
      rg1kHz.RateGroupMemberOut[2] -> platform.schedIn

      rateGroupDriver.CycleOut[Ports_RateGroups.rg100Hz] -> rg100Hz.CycleIn
      rg100Hz.RateGroupMemberOut[0] -> usMpu6050.schedIn
      rg100Hz.RateGroupMemberOut[1] -> sdLogger.schedIn
      # GNSS 接在既有成員之後，保留原本的速率群組埠編號。
      rg100Hz.RateGroupMemberOut[2] -> gnssDriver.schedIn

      rateGroupDriver.CycleOut[Ports_RateGroups.rg1Hz] -> rg1Hz.CycleIn
      rg1Hz.RateGroupMemberOut[0] -> CdhCore.tlmSend.Run
      rg1Hz.RateGroupMemberOut[1] -> FileHandling.fileDownlink.Run
      rg1Hz.RateGroupMemberOut[2] -> systemResources.run
      rg1Hz.RateGroupMemberOut[3] -> ComCcsds.comQueue.run
      rg1Hz.RateGroupMemberOut[4] -> ComCcsds.aggregator.timeout
      rg1Hz.RateGroupMemberOut[5] -> CdhCore.cmdDisp.run
      rg1Hz.RateGroupMemberOut[6] -> CdhCore.$health.Run
      rg1Hz.RateGroupMemberOut[7] -> ComCcsds.commsBufferManager.schedIn
      rg1Hz.RateGroupMemberOut[8] -> usDht22.schedIn
    }

    connections UsChain {
      # US 不分離：sepCmdOut、sepCommandedOut 不接
      flightMode.phaseGetOut -> nvFlags.phaseGet
      flightMode.phaseSetOut -> nvFlags.phaseSet

      # S2：上級開傘 SG90（FM-IN-7）。FlightMode 的上級開傘計時到了，chuteCmdOut 送 ChuteCmd(stage=US)
      flightMode.chuteCmdOut -> chuteServoDriverSim.cmdIn
    }

    # GNSS（C6）：目前只送紀錄，不接任何估態或控制元件。
    connections GnssChain {
      # fixOut[0]（遙測）仍不接線：上級下行鏈定案走 WiFi（UsMcu 192.168.4.12:4212），但 UsMcu 目前還沒有自訂 tlmSend，也沒有接 WiFi 下行；之後由無線組另開 PR 接上。
      gnssDriver.fixOut[1] -> sdLogger.gnssIn
    }

    connections UsRecord {
      usMpu6050.mpuOut -> sdLogger.mpu6050In
      usDht22.humTempOut -> sdLogger.humTempIn
    }

  }

}
