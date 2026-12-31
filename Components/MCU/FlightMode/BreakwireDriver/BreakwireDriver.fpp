module Mcu {

  @ 上級分離斷線偵測驅動（UsMcu GPIO21，外部 10 kΩ 上拉到 3.3 V，環路接 GND；LOW＝連著、HIGH＝斷開）。
  @ Base ID 0x1480（FlightMode 0x1400 ＋ 0x80）。接 rg1kHz，排在 flightMode 之前。
  @ 硬體路徑（ESP_PLATFORM）讀 usBreakwireGpio；SIL 用預設連著的 SimBreakwireHal。不新增遙測頻道。
  passive component BreakwireDriver {

    @ rg1kHz（排在 flightMode 之前）
    guarded input port schedIn: Svc.Sched

    @ → flightMode.discreteIn（DiscreteSample.sepSwitchOpen）
    output port discreteOut: RocketTypes.DiscreteData

    time get port timeCaller
  }

}
