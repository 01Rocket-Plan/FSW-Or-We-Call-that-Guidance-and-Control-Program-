module DsMcu {

  # ----------------------------------------------------------------------
  # Base ID：照 docs/conventions.md §5
  #   0x0000–0x0FFF F´ 標準元件（本檔）；子拓樸 CdhCore 0x01000000、ComCcsds 0x02000000、
  #   FileHandling 0x05000000（F´ v4.4.1 預設）；其餘照各組段位。
  # ----------------------------------------------------------------------

  module Default {
    constant QUEUE_SIZE = 10
    constant STACK_SIZE = 64 * 1024
  }

  # ---------------------------------------------------------------- 主動元件
  @ 1 kHz 鏈：imu → estimator → flightMode → controller → actuatorMgr → platform（Core 1）
  instance rg1kHz: Svc.ActiveRateGroup base id 0x0100 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 50

  @ 100 Hz：氣壓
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
  @ SIL：Linux timerfd 當 1 ms 基準時鐘（ESP32 部署換成 esp_timer，下一個 PR）
  instance timer: Svc.LinuxTimer base id 0x0600
  instance systemResources: Svc.SystemResources base id 0x0700
  instance comDriver: Drv.TcpClient base id 0x0800

  # ---------------------------------------------------------------- MCU 組
  instance platform: Mcu.Platform base id 0x1000
  @ SIL 佔位 IMU（EnvSensing ImuDriverSim 能用真 F´ 編譯後換掉）
  instance silImuFeed: Mcu.SilImuFeed base id 0x1080
  instance estimator: Mcu.Estimator base id 0x1100
  instance controller: Mcu.Controller base id 0x1200
  instance actuatorMgr: Mcu.ActuatorMgr base id 0x1300
  instance flightMode: Mcu.FlightMode base id 0x1400
  @ 下級斷線互鎖驅動（GPIO21 開汲極；SIL 用 SimDsBreakwireHal 模擬上級 10 Hz 心跳）
  instance dsBreakwire: Mcu.DsBreakwireDriver base id 0x1480

  # ---------------------------------------------------------------- 其他組
  @ 環境感測組 BaroDriverSim（BaroDriver 0x4100 + 0x80）
  instance baroDriverSim: Components.BaroDriverSim base id 0x4180

  # ---------------------------------------------------------------- 無線組下行鏈（Issue #60）
  # 全部 passive，run 掛 rg100Hz（合約 v0.1 §1：鏈路跑 Core 0、rg100Hz）。
  @ 遙測排程：pktOut[0..3] ＝ P1..P4 → comQueue.comIn[1..4]
  instance tlmSend: Components.TlmSend base id 0x8000
  @ 空中幀組幀（§2；單幀上限 255 B）
  instance framer: Components.Framer base id 0x8100
  @ P0..P4 下行優先佇列（guarded comIn）
  instance comQueue: Components.ComQueue base id 0x8200
  # 鏈路驅動實例 linkDriver 定義於 link_driver_instance.fpp（由 CMake LINK_PHY 產生，預設 WIFI＝WifiDriverSim 0x8980；LoRa 已移除）

  @ 上行解幀＋HMAC-SHA256＋防重放＋白名單＋冪等中止＋ACK；SIL 用 RAM 後端（無預設金鑰＝fail-closed；ESP32 換 NVS 後端）
  instance uplinkAuth: Components.UplinkAuth base id 0x8300 \
  {
    phase Fpp.ToCpp.Phases.instances """
    ::UplinkAuth::RamAuthNvStore uplinkAuthStore;
    Components::UplinkAuth uplinkAuth(FW_OPTIONAL_NAME("uplinkAuth"), uplinkAuthStore);
    """
    phase Fpp.ToCpp.Phases.configComponents """
    DsMcu::uplinkAuth.configure();
    """
  }

  @ 箭體 ↔ 發射架 臍帶鏈路外殼（#37-3；UART2 GPIO47／48 硬體延後處理，未接 bitIn／UART 前維持 fail-safe）
  instance umbilicalLink: Components.UmbilicalLink base id 0x8500

  @ 電源組 NvFlags；SIL 用 RAM 後端（ESP32 換 NVS 後端）
  instance nvFlags: Components.NvFlags base id 0x6100 \
  {
    phase Fpp.ToCpp.Phases.instances """
    ::NvFlags::RamNvStore nvFlagsStore;
    Components::NvFlags nvFlags(FW_OPTIONAL_NAME("nvFlags"), nvFlagsStore);
    """
    phase Fpp.ToCpp.Phases.configComponents """
    DsMcu::nvFlags.configure();
    """
  }

  # ---------------------------------------------------------------- GNSS（docs/hardware/PINMAP.md）
  @ 上下級共用的 GNSS 真驅動；UART1 GPIO17（TX→GNSS RX）、GPIO18（RX←GNSS TX）
  @ 型號暫沿用 TEL0157；各級最終型號 TBD，待 Edward 決定。
  @ Linux SIL：真驅動沒有硬體 UART，只接受 uartRecv 注入（本拓樸未接 uartRecv）。
  instance gnssDriver: Components.GnssDriver base id 0x5000

}
