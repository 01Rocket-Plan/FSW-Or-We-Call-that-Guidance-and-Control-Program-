module UsMcu {

  # Base ID：照 docs/conventions.md §5（與 DsMcu 同表，兩個部署各自一份 ID 空間）

  module Default {
    constant QUEUE_SIZE = 10
    constant STACK_SIZE = 64 * 1024
  }

  # ---------------------------------------------------------------- 主動元件
  @ 1 kHz：flightMode（US 精簡狀態）→ chuteServoDriverSim（上級開傘）→ platform
  instance rg1kHz: Svc.ActiveRateGroup base id 0x0100 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 50

  @ 100 Hz：usMpu6050 → sdLogger.flush →gnssDriver→ tlmSend → comQueue → linkDriver
  instance rg100Hz: Svc.ActiveRateGroup base id 0x0200 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 45

  @ 1 Hz：遙測、指令、健康
  instance rg1Hz: Svc.ActiveRateGroup base id 0x0300 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 40

  # ---------------------------------------------------------------- 被動元件（F´）
  instance rateGroupDriver: Svc.RateGroupDriver base id 0x0400
  instance chronoTime: Svc.ChronoTime base id 0x0500
  instance timer: Svc.LinuxTimer base id 0x0600
  instance systemResources: Svc.SystemResources base id 0x0700
  instance comDriver: Drv.TcpClient base id 0x0800

  # ---------------------------------------------------------------- MCU 組（US 不含控制律）
  instance platform: Mcu.Platform base id 0x1000
  instance flightMode: Mcu.FlightMode base id 0x1400
  instance usBreakwire: Mcu.BreakwireDriver base id 0x1480

  # ---------------------------------------------------------------- 環境感測／紀錄（SIL 用 Sim；真機換本尊：UsMpu6050 0x4200、UsDht22 0x4300、SdLogger 0x2000）
  @ US MPU6050（僅記錄）。Base ID 0x4280 ＝ 0x4200 + 0x80
  instance usMpu6050: Components.UsMpu6050Sim base id 0x4280

  @ US DHT22（僅記錄）。Base ID 0x4380 ＝ 0x4300 + 0x80
  instance usDht22: Components.UsDht22Sim base id 0x4380

  @ 上級 SD 紀錄器（SIL：SdCardSimDevice）。Base ID 0x2080 ＝ 0x2000 + 0x80
  instance sdLogger: Components.SdLoggerSim base id 0x2080

  # ---------------------------------------------------------------- 其他組
  instance nvFlags: Components.NvFlags base id 0x6100 \
  {
    phase Fpp.ToCpp.Phases.instances """
    ::NvFlags::RamNvStore nvFlagsStore;
    Components::NvFlags nvFlags(FW_OPTIONAL_NAME("nvFlags"), nvFlagsStore);
    """
    phase Fpp.ToCpp.Phases.configComponents """
    UsMcu::nvFlags.configure();
    """
  }

  # ---------------------------------------------------------------- 伺服組（S2）
  @ 上級開傘 SG90（PINMAP §4：GPIO4，LEDC ch 0）。SIL 用 Sim；真機換 ChuteServoDriver 0x3200。
  @ Base ID 0x3280 ＝ 0x3200 + 0x80（0x3200 原為已取消的雲台實例）
  instance chuteServoDriverSim: Components.ChuteServoDriverSim base id 0x3280
  # ---------------------------------------------------------------- GNSS（docs/hardware/PINMAP.md）
  @ 上下級共用的 GNSS 真驅動；UART1 GPIO17（TX→GNSS RX）、GPIO18（RX←GNSS TX）
  @ 型號暫沿用 TEL0157；各級最終型號 TBD，待 Edward 決定。
  @ Linux SIL：真驅動沒有硬體 UART，只接受 uartRecv 注入（本拓樸未接 uartRecv）。
  instance gnssDriver: Components.GnssDriver base id 0x5000

  # ---------------------------------------------------------------- 無線組下行鏈（WiFi STA＋UDP，192.168.4.12:4212）
  # 全部 passive，run 掛 rg100Hz；本 PR 不含上行與 UplinkAuth。
  @ 遙測排程（UsMcu：TlmSource::US，停用 CorePack）：pktOut[0..3] ＝ P1..P4 → comQueue.comIn[1..4]
  instance tlmSend: Components.TlmSend base id 0x8000
  @ 空中幀組幀（§2；標頭 26 B＋酬載＋CRC-32 4 B）
  instance framer: Components.Framer base id 0x8100
  @ P0..P4 下行優先佇列（guarded comIn）
  instance comQueue: Components.ComQueue base id 0x8200
  # 鏈路驅動實例 linkDriver 定義於 link_driver_instance.fpp（由 CMake LINK_PHY 產生，預設 WIFI＝WifiDriverSim 0x8980）

}
