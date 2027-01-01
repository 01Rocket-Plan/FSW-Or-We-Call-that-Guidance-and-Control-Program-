// ======================================================================
// \title  UmbilicalLinkShellTest.cpp
// \brief  UmbilicalLink F´ 外殼單元測試（#37-3）：
//         驗證未接埠 fail-safe、節流週期、modeIn/bitIn/uartOut/uartIn/padStatusOut 端對端轉接。
// ======================================================================
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>

#include "Components/Wireless/UmbilicalLink/UmbilicalLink.hpp"
#include "Fw/Buffer/BufferSendPortAc.hpp"
#include "Fw/Prm/PrmGetPortAc.hpp"
#include "Fw/Time/TimePortAc.hpp"

namespace {

struct TestHarness {
  Components::UmbilicalLink dut{"umbilicalLink", 7};
  Fw::InputTimePort timeIn;
  Fw::InputPrmGetPort prmGetIn;
  Fw::InputBufferSendPort uartCapture;
  Components::InputPadToRocketPortPort padStatusCapture;

  U32 nowSec = 0;
  U32 nowUsec = 0;

  U32 txCount = 0;
  U8 lastTx[PadLink::kMaxFrameBytes] = {};
  std::size_t lastTxLen = 0;

  U32 padOutCount = 0;
  Components::PadState lastPadState = Components::PadState::SAFE;
  F32 lastCountdown_s = 0.0f;
  U8 lastFlags = 0;
  bool lastLinkOk = false;

  static Fw::ParamValid onPrmGet(Fw::PassiveComponentBase*, FwIndexType, FwPrmIdType, Fw::ParamBuffer&) {
    return Fw::ParamValid::DEFAULT;
  }

  static void onTime(Fw::PassiveComponentBase* comp, FwIndexType, Fw::Time& t) {
    auto* self = reinterpret_cast<TestHarness*>(comp);
    t.set(self->nowSec, self->nowUsec);
  }

  static void onUartOut(Fw::PassiveComponentBase* comp, FwIndexType, Fw::Buffer& buf) {
    auto* self = reinterpret_cast<TestHarness*>(comp);
    ++self->txCount;
    const std::size_t n = static_cast<std::size_t>(buf.getSize());
    self->lastTxLen = (n <= sizeof(self->lastTx)) ? n : sizeof(self->lastTx);
    if (self->lastTxLen > 0 && buf.getData() != nullptr) {
      std::memcpy(self->lastTx, buf.getData(), self->lastTxLen);
    }
  }

  static void onPadStatus(Fw::PassiveComponentBase* comp, FwIndexType,
                          const Components::PadState& st, F32 cd, U8 flags, bool ok) {
    auto* self = reinterpret_cast<TestHarness*>(comp);
    ++self->padOutCount;
    self->lastPadState = st;
    self->lastCountdown_s = cd;
    self->lastFlags = flags;
    self->lastLinkOk = ok;
  }

  void setTime_ms(U32 ms) {
    nowSec = ms / 1000u;
    nowUsec = (ms % 1000u) * 1000u;
  }

  void init(bool connectUartAndPadOut) {
    dut.init(0);
    timeIn.init();
    timeIn.addCallComp(reinterpret_cast<Fw::PassiveComponentBase*>(this), onTime);
    dut.set_timeCaller_OutputPort(0, &timeIn);

    prmGetIn.init();
    prmGetIn.addCallComp(reinterpret_cast<Fw::PassiveComponentBase*>(this), onPrmGet);
    dut.set_prmGetOut_OutputPort(0, &prmGetIn);

    if (connectUartAndPadOut) {
      uartCapture.init();
      uartCapture.addCallComp(reinterpret_cast<Fw::PassiveComponentBase*>(this), onUartOut);
      dut.set_uartOut_OutputPort(0, &uartCapture);

      padStatusCapture.init();
      padStatusCapture.addCallComp(reinterpret_cast<Fw::PassiveComponentBase*>(this), onPadStatus);
      dut.set_padStatusOut_OutputPort(0, &padStatusCapture);
    }
    dut.loadParameters();
  }
};

}  // namespace

TEST(UmbilicalLinkShell, UnconnectedFailSafeAndNoCrash) {
  TestHarness h;
  h.init(false);

  // 未接 bitIn／uartOut／uartIn：computeReady 恆為 false，寫入失敗只計數不當機
  h.setTime_ms(100);
  h.dut.get_schedIn_InputPort(0)->invoke(0);
  EXPECT_FALSE(h.dut.ready(0.1));
  EXPECT_FALSE(h.dut.padLinkOk(0.1));
  EXPECT_EQ(0u, h.dut.sentFrames());
  EXPECT_EQ(1u, h.dut.writeFailures());

  // 週期未滿 0.1 s（50 ms 後）不重複送出
  h.setTime_ms(150);
  h.dut.get_schedIn_InputPort(0)->invoke(0);
  EXPECT_EQ(1u, h.dut.writeFailures());

  // 超過 0.1 s 再觸發一次
  h.setTime_ms(210);
  h.dut.get_schedIn_InputPort(0)->invoke(0);
  EXPECT_EQ(2u, h.dut.writeFailures());
  EXPECT_FALSE(h.dut.ready(0.21));
}

TEST(UmbilicalLinkShell, EndToEndTxAndRxForwarding) {
  TestHarness h;
  h.init(true);

  // 餵入模式與硬擋全過 BIT
  h.setTime_ms(1000);
  h.dut.get_modeIn_InputPort(0)->invoke(RocketTypes::FlightModeId::ARMED);
  h.dut.get_bitIn_InputPort(0)->invoke(PadLink::kRocketBitHardMask, 11.8f);
  h.dut.get_schedIn_InputPort(0)->invoke(0);

  ASSERT_EQ(1u, h.txCount);
  EXPECT_EQ(1u, h.dut.sentFrames());
  EXPECT_EQ(0u, h.dut.writeFailures());
  EXPECT_TRUE(h.dut.ready(1.0));

  // 解開送出的 RocketStatus 幀，確認內容與 bootCount
  PadLink::DecodedFrame df;
  ASSERT_TRUE(PadLink::decodeFrame(h.lastTx, h.lastTxLen, df));
  EXPECT_EQ(PadLink::PadMsgType::ROCKET_STATUS, df.type);
  PadLink::RocketStatusMsg rs;
  ASSERT_TRUE(PadLink::unpackRocketStatus(df.payload, df.len, rs));
  EXPECT_EQ(static_cast<std::uint8_t>(RocketTypes::FlightModeId::ARMED), rs.flightMode);
  EXPECT_EQ(PadLink::kRocketBitHardMask, rs.bitFlags);
  EXPECT_TRUE(rs.ready);
  EXPECT_EQ(11800u, rs.battV_mV);
  EXPECT_EQ(7u, rs.bootCount);

  // 未收到架幀前 padStatusOut 回報 SAFE 且 linkOk=false
  ASSERT_EQ(1u, h.padOutCount);
  EXPECT_EQ(Components::PadState::SAFE, h.lastPadState);
  EXPECT_FALSE(h.lastLinkOk);

  // 餵入合法 PadToRocket 幀（COUNTDOWN、剩 3.5 s、PTR_ROCKET_LINK_OK）
  PadLink::PadToRocketMsg ptr{};
  ptr.padState = static_cast<std::uint8_t>(Components::PadState::COUNTDOWN);
  ptr.countdown_ds = 35;
  ptr.flags = PadLink::PTR_ROCKET_LINK_OK;
  std::uint8_t payload[PadLink::kPadToRocketBytes];
  std::uint8_t frame[PadLink::kMaxFrameBytes];
  const std::size_t plen = PadLink::packPadToRocket(ptr, payload, sizeof(payload));
  const std::size_t flen =
      PadLink::encodeFrame(PadLink::PadMsgType::PAD_TO_ROCKET, 1, payload, plen, frame, sizeof(frame));
  ASSERT_GT(flen, 0u);

  h.setTime_ms(1050);
  Fw::Buffer rxBuf(frame, static_cast<Fw::Buffer::SizeType>(flen));
  h.dut.get_uartIn_InputPort(0)->invoke(rxBuf);
  EXPECT_EQ(1u, h.dut.rxFrames());
  EXPECT_EQ(0u, h.dut.rxCrcErrors());

  // 下一拍（1.1 s）應經 padStatusOut 轉交給 FlightMode
  h.setTime_ms(1100);
  h.dut.get_schedIn_InputPort(0)->invoke(0);
  ASSERT_EQ(2u, h.padOutCount);
  EXPECT_EQ(Components::PadState::COUNTDOWN, h.lastPadState);
  EXPECT_NEAR(3.5f, h.lastCountdown_s, 1e-3f);
  EXPECT_EQ(PadLink::PTR_ROCKET_LINK_OK, h.lastFlags);
  EXPECT_TRUE(h.lastLinkOk);

  // 逾時（超過 padLinkTimeout_s=1.0 s 與 bitMaxAge_s=0.5 s）→ ready=false 且 padLinkOk=false
  h.setTime_ms(2200);
  h.dut.get_schedIn_InputPort(0)->invoke(0);
  EXPECT_FALSE(h.dut.ready(2.2));
  EXPECT_FALSE(h.dut.padLinkOk(2.2));
  EXPECT_FALSE(h.lastLinkOk);
}
