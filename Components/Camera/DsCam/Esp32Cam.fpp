@ 相機驅動（上下級 XIAO ESP32S3 共用；原為下級 ESP32-CAM）：飛控側驅動（I2C → ICamLink）
@ 狀態機 1 Hz；錄影通知（recFrameCount／CamStatus.frameCount）100 Hz。ICamLink 無像素；影像走 imageOut 2KB 分塊（Components.CamImageOut，與上級相機同一個埠型別）。imageOut.frameNumber 是照片連續編號，不與錄影共用（issue #75）。
@ 完整錄影（640×480 JPEG）亦可落相機板本機 SD；地面預覽走獨立 IGroundPreviewLink（HTTP 144P）。
@ 型號預設 XIAO_ESP32S3；角色由參數 ROLE 選 DS_CAM（預設）或 US_CAM。共用 CamTypes／CamChunkFlag。
@ 開機 POWER_ON 時做感測器自動偵測（OV2640／OV3660，依 sensor PID），成功發事件 CamSensorDetected；失敗走既有 FaultRaised（ID_MISMATCH）。
module Components {

  constant Esp32Cam_DECLARED_MODEL = CamModel.XIAO_ESP32S3
  constant Esp32Cam_DECLARED_ROLE = CamRole.DS_CAM
  @ 單次 imageOut 分塊大小（bytes）＝CAM_IMAGE_CHUNK_MAX
  constant Esp32Cam_FRAME_BUF_MAX = CAM_IMAGE_CHUNK_MAX
  @ CamLink I2C（docs/hardware/PINMAP.md）：本元件部署在相機板 DsCam，腳位參數預設為相機側 XIAO ESP32S3 D4／GPIO5（SDA）／D5／GPIO6（SCL）。
  @ 飛控側是 GPIO8（SDA）／GPIO9（SCL）；在 XIAO 上 GPIO8／9 是 microSD 的 SPI 腳。
  @ 相機側（XIAO ESP32S3）腳位 D4／GPIO5（SDA）、D5／GPIO6（SCL）與從機位址 0x2A 見 ICamLink.hpp。規格書選定，未實測。

  passive component Esp32Cam {

    @ 1 Hz 狀態機 tick
    sync input port sched1Hz: Svc.Sched
    @ 100 Hz 擷取／幀數 tick
    sync input port sched100Hz: Svc.Sched

    @ I2C 寫入（實體驅動；腳位／位址見參數）
    output port i2cWrite: Drv.I2c
    @ I2C 先寫後讀
    output port i2cWriteRead: Drv.I2cWriteRead
    @ 2KB 分塊影像（接本機 SD logger／下游）；不經遙測
    output port imageOut: CamImageOut

    sync command POWER_ON()
    sync command RESET()
    sync command CAPTURE_START()
    sync command CAPTURE_STOP()
    @ STOP（自舊上級 OV7670 驅動移入）：回到 OFF 並停止擷取；不清 frameCount、不清 fault（與 RESET 不同）
    sync command STOP()


    @ 電傳：僅 CamStatus（camState / fault / frameCount＝錄影通知次數 / model+role）。照片張數不進 CamStatus（欄位不變，issue #75）
    telemetry Status: CamStatus

    event StateChanged(from: CamState, to: CamState) \
      severity activity high \
      format "Esp32Cam {} -> {}"

    event FaultRaised(code: CamFault, detail: U32) \
      severity warning high \
      format "Esp32Cam fault {} detail={}"

    @ 幀超過 FRAME_MAX_BYTES：最後分塊標 TRUNCATED，本幀不計 photoCount，狀態維持 READY
    event FrameTruncated(frameNumber: U32, sentBytes: U32) \
      severity warning high \
      format "Esp32Cam frame {} truncated after {} bytes"

    @ FAULT 自動重試：每次自動重進 INIT 前發出（attempt＝1..R）。自舊上級 OV7670 驅動移入
    event RecoverAttempt(attempt: U32, limit: U32) \
      severity activity high \
      format "camera recover attempt {}/{}"

    @ 開機感測器自動偵測成功（POWER_ON 與 FAULT 自動重試時，每次偵測成功各發一次）。sensorPid：OV2640＝0x26、OV3660＝0x3660（esp32-camera sensor.h）
    event CamSensorDetected(sensor: CamSensor, sensorPid: U16) \
      severity activity high \
      format "camera sensor detected {} pid=0x{x}"

    @ 影像埠成功送出一張完整照片（issue #75）。photoNumber 從 1 連續編號；recFrameRef 是送出時已收到的本機錄影幀數（0＝還沒有錄影幀）。不改 CamImageOut／CamStatus／ICamLink。
    event PhotoEmitted(photoNumber: U32, recFrameRef: U32) \
      severity activity high \
      format "Esp32Cam photo {} follows rec frame {}"

    param MODEL: CamModel default CamModel.XIAO_ESP32S3
    param ROLE: CamRole default CamRole.DS_CAM
    @ 鏈路無回應門檻 N（SELFTEST）
    param MISS_LIMIT: U8 default 3
    @ 幀逾時門檻 M（100 Hz ticks）
    param FRAME_LIMIT: U32 default 20
    @ 超過此長度：最後分塊 TRUNCATED，不計 photoCount
    param FRAME_MAX_BYTES: U32 default 65536
    @ I2C 時脈 Hz（預設 400 kHz）
    param I2C_CLOCK_HZ: U32 default 400000
    @ 相機（I2C 從機）7-bit 位址；預設 0x2A（ICamLink.hpp kAddr7）
    param I2C_ADDR: U8 default 0x2A
    @ 相機側 XIAO ESP32S3 SDA GPIO；預設 5（D4，ICamLink.hpp kXiaoPinSda）
    param I2C_PIN_SDA: U8 default 5
    @ 相機側 XIAO ESP32S3 SCL GPIO；預設 6（D5，ICamLink.hpp kXiaoPinScl）
    param I2C_PIN_SCL: U8 default 6
    @ 相機感測器韌體 esp32-camera 的 jpeg_quality（沿用原 ESP32-CAM 模組內建 OV2640 的設定）（0–63，越小畫質越好）。預設 12＝esp32-camera README 範例值。
    @ 相機組可再改；送到相機板的 ICamLink 指令待定（CamLinkPacket.md）。見 CamTiming.hpp
    param JPEG_QUALITY: U8 default 12
    @ FAULT 自動重試開關（自舊上級 OV7670 驅動移入）：0＝關、1＝開、其他值＝依角色（US_CAM 開、DS_CAM 關；預設）
    param FAULT_RECOVER: U8 default 2
    @ FAULT 自動重試：1 Hz 每 K tick 重跑 INIT（舊 OV7670 預設 5；0 當作 1）
    param FAULT_RECOVER_K: U32 default 5
    @ FAULT 自動重試上限；超過後鎖在 FAULT，僅 RESET 可清（舊 OV7670 預設 3）
    param FAULT_RECOVER_R: U32 default 3

    time get port timeCaller
    command recv port cmdIn
    command reg port cmdRegOut
    command resp port cmdResponseOut
    event port logOut
    text event port logTextOut
    telemetry port tlmOut
    param get port prmGetOut
    param set port prmSetOut
  }

  @ Sim：同一 Esp32CamCore + Esp32CamSimDevice（host／HITL）。型號／角色由 configureIdentity() 設定（預設 XIAO_ESP32S3、DS_CAM）。
  passive component Esp32CamSim {

    sync input port sched1Hz: Svc.Sched
    sync input port sched100Hz: Svc.Sched

    output port imageOut: CamImageOut

    sync command POWER_ON()
    sync command RESET()
    sync command CAPTURE_START()
    sync command CAPTURE_STOP()
    @ STOP（自舊上級 OV7670 驅動移入）：回到 OFF 並停止擷取；不清 frameCount、不清 fault（與 RESET 不同）
    sync command STOP()

    sync command SIM_INJECT(fault: U8)
    @ SIM_SET_FRAME（自舊 OV7670 Sim 移入）：enable=0 時模擬器件不再推幀通知；非 0 恢復
    sync command SIM_SET_FRAME(enable: U8)

    telemetry Status: CamStatus

    event StateChanged(from: CamState, to: CamState) \
      severity activity high \
      format "Esp32CamSim {} -> {}"

    event FaultRaised(code: CamFault, detail: U32) \
      severity warning high \
      format "Esp32CamSim fault {} detail={}"

    event FrameTruncated(frameNumber: U32, sentBytes: U32) \
      severity warning high \
      format "Esp32CamSim frame {} truncated after {} bytes"

    @ FAULT 自動重試：每次自動重進 INIT 前發出（attempt＝1..R）。自舊上級 OV7670 驅動移入
    event RecoverAttempt(attempt: U32, limit: U32) \
      severity activity high \
      format "camera recover attempt {}/{}"

    @ 開機感測器自動偵測成功（POWER_ON 與 FAULT 自動重試時，每次偵測成功各發一次）。sensorPid：OV2640＝0x26、OV3660＝0x3660（esp32-camera sensor.h）
    event CamSensorDetected(sensor: CamSensor, sensorPid: U16) \
      severity activity high \
      format "camera sensor detected {} pid=0x{x}"

    @ 同 Esp32Cam.PhotoEmitted（issue #75）：照片連續編號＋錄影對時參考
    event PhotoEmitted(photoNumber: U32, recFrameRef: U32) \
      severity activity high \
      format "Esp32CamSim photo {} follows rec frame {}"

    param FRAME_MAX_BYTES: U32 default 65536
    @ 同 Esp32Cam.JPEG_QUALITY（esp32-camera README 範例 12；0–63）。Sim 不做 JPEG 編碼，只保留參數。相機組可再改
    param JPEG_QUALITY: U8 default 12
    @ FAULT 自動重試開關（自舊上級 OV7670 驅動移入）：0＝關、1＝開、其他值＝依角色（US_CAM 開、DS_CAM 關；預設）
    param FAULT_RECOVER: U8 default 2
    @ FAULT 自動重試：1 Hz 每 K tick 重跑 INIT（舊 OV7670 預設 5；0 當作 1）
    param FAULT_RECOVER_K: U32 default 5
    @ FAULT 自動重試上限；超過後鎖在 FAULT，僅 RESET 可清（舊 OV7670 預設 3）
    param FAULT_RECOVER_R: U32 default 3

    time get port timeCaller
    command recv port cmdIn
    command reg port cmdRegOut
    command resp port cmdResponseOut
    event port logOut
    text event port logTextOut
    telemetry port tlmOut
    param get port prmGetOut
    param set port prmSetOut
  }

}
