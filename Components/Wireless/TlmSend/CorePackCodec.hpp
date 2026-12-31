// ======================================================================
// \title  CorePackCodec.hpp
// \brief  CorePack／GpsPack 酬載編解碼（header-only 純函式，不配置記憶體、不讀時間）。
//
// 版面（大端）：
//   CorePack（18 B）
//     [0..7]   4×U16 舵機脈寬 µs（pulse1_us..pulse4_us）
//     [8..15]  4×I16 姿態四元數 w,x,y,z，縮放 ×32767（已歸一化；超範圍夾住）
//     [16]     旗標 bit0＝估態已對準（aligned）、bit1＝舵機鎖定（locked）
//     [17]     保留 0
//   GpsPack（16 B）
//     [0..3]   I32 緯度 1e-7°
//     [4..7]   I32 經度 1e-7°
//     [8..11]  I32 高度 mm
//     [12]     U8 fix 型態
//     [13]     U8 衛星數
//     [14..15] U16 hdop×100（無單位的水平精度因子 hdop 乘 100；不是水平精度 cm）
//
// 風格同 Components/Wireless/Ports/LogicalPacket.hpp：namespace Components::CorePack／GpsPack。
// ======================================================================
#ifndef WIRELESS_COREPACKCODEC_HPP
#define WIRELESS_COREPACKCODEC_HPP

#include <cstddef>
#include <cstdint>

namespace Components {
namespace CorePack {

static constexpr size_t kPayloadBytes = 18;

//! 四元數分量縮放：已歸一化分量 ∈ [-1, 1] → I16
static constexpr double kQuatScale = 32767.0;

//! 旗標位
static constexpr uint8_t kFlagAligned = 0x01;
static constexpr uint8_t kFlagLocked = 0x02;

struct Pack {
  uint16_t pulse_us[4] = {0, 0, 0, 0};
  double quat[4] = {0.0, 0.0, 0.0, 0.0};  //!< w,x,y,z（已歸一化）
  bool aligned = false;
  bool locked = false;
};

//! 四元數分量 → I16：夾在 [-1, 1] 再 ×32767，四捨五入
constexpr int16_t quatToI16(double v) {
  if (v != v) return 0;  // NaN：double→int16 轉型是未定義行為，一律當 0（Review #64）
  if (v > 1.0) v = 1.0;
  if (v < -1.0) v = -1.0;
  const double scaled = v * kQuatScale;
  // 四捨五入（正負對稱）
  const double rounded = (scaled >= 0.0) ? (scaled + 0.5) : (scaled - 0.5);
  return static_cast<int16_t>(rounded);
}

//! I16 → 四元數分量（÷32767）
inline double i16ToQuat(int16_t v) {
  return static_cast<double>(v) / kQuatScale;
}

inline void putU16(uint8_t* out, size_t off, uint16_t v) {
  out[off] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  out[off + 1] = static_cast<uint8_t>(v & 0xFFu);
}

inline void putI16(uint8_t* out, size_t off, int16_t v) {
  putU16(out, off, static_cast<uint16_t>(v));
}

inline uint16_t getU16(const uint8_t* in, size_t off) {
  return static_cast<uint16_t>((static_cast<uint16_t>(in[off]) << 8) | in[off + 1]);
}

inline int16_t getI16(const uint8_t* in, size_t off) {
  return static_cast<int16_t>(getU16(in, off));
}

//! 編碼；out 需 ≥ kPayloadBytes。回傳寫入長度（固定 18），失敗回 0
inline size_t encode(const Pack& p, uint8_t* out, size_t cap) {
  if (out == nullptr || cap < kPayloadBytes) return 0;
  for (size_t i = 0; i < 4; ++i) putU16(out, i * 2, p.pulse_us[i]);
  for (size_t i = 0; i < 4; ++i) putI16(out, 8 + i * 2, quatToI16(p.quat[i]));
  uint8_t flags = 0;
  if (p.aligned) flags |= kFlagAligned;
  if (p.locked) flags |= kFlagLocked;
  out[16] = flags;
  out[17] = 0;
  return kPayloadBytes;
}

//! 解碼；len 需 ≥ kPayloadBytes。成功回 true
inline bool decode(const uint8_t* in, size_t len, Pack& p) {
  if (in == nullptr || len < kPayloadBytes) return false;
  for (size_t i = 0; i < 4; ++i) p.pulse_us[i] = getU16(in, i * 2);
  for (size_t i = 0; i < 4; ++i) p.quat[i] = i16ToQuat(getI16(in, 8 + i * 2));
  const uint8_t flags = in[16];
  p.aligned = (flags & kFlagAligned) != 0;
  p.locked = (flags & kFlagLocked) != 0;
  return true;
}

}  // namespace CorePack

namespace GpsPack {

static constexpr size_t kPayloadBytes = 16;

struct Pack {
  int32_t lat_1e7 = 0;   //!< 緯度 1e-7°
  int32_t lon_1e7 = 0;   //!< 經度 1e-7°
  int32_t alt_mm = 0;    //!< 高度 mm
  uint8_t fixType = 0;   //!< fix 型態
  uint8_t sats = 0;      //!< 衛星數
  uint16_t hdop_x100 = 0;  //!< hdop×100（無單位 hdop 乘 100）
};

inline void putU32(uint8_t* out, size_t off, uint32_t v) {
  out[off] = static_cast<uint8_t>((v >> 24) & 0xFFu);
  out[off + 1] = static_cast<uint8_t>((v >> 16) & 0xFFu);
  out[off + 2] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  out[off + 3] = static_cast<uint8_t>(v & 0xFFu);
}

inline uint32_t getU32(const uint8_t* in, size_t off) {
  return (static_cast<uint32_t>(in[off]) << 24) | (static_cast<uint32_t>(in[off + 1]) << 16) |
         (static_cast<uint32_t>(in[off + 2]) << 8) | static_cast<uint32_t>(in[off + 3]);
}

inline void putU16(uint8_t* out, size_t off, uint16_t v) {
  out[off] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  out[off + 1] = static_cast<uint8_t>(v & 0xFFu);
}

inline uint16_t getU16(const uint8_t* in, size_t off) {
  return static_cast<uint16_t>((static_cast<uint16_t>(in[off]) << 8) | in[off + 1]);
}

//! 由 RocketTypes::GnssFix 欄位（rad／m／hdop）轉成 GpsPack::Pack。
//! 緯度／經度／高度為 NaN 時轉為 0，無窮大與超範圍夾在上下限，避免 double→int32 未定義行為。
//! [14..15] 依定義填 hdop×100＝clamp(round(hdop * 100), 0, 65535)（hdop 為 NaN／≤0 時填 0）。
inline Pack fromRadAndMeters(double lat_rad, double lon_rad, float altMsl_m, uint8_t fixType, uint8_t sats,
                             float hdop) {
  Pack p{};
  constexpr double kRadTo1e7Deg = (180.0 / 3.14159265358979323846) * 1e7;
  auto toClampedI32 = [](double v, double lo, double hi) -> int32_t {
    if (v != v) return 0;  // NaN
    if (v > hi) v = hi;
    if (v < lo) v = lo;
    return static_cast<int32_t>(v >= 0.0 ? (v + 0.5) : (v - 0.5));
  };
  p.lat_1e7 = toClampedI32(lat_rad * kRadTo1e7Deg, -900000000.0, 900000000.0);
  p.lon_1e7 = toClampedI32(lon_rad * kRadTo1e7Deg, -1800000000.0, 1800000000.0);
  p.alt_mm = toClampedI32(static_cast<double>(altMsl_m) * 1000.0, -2000000000.0, 2000000000.0);
  p.fixType = fixType;
  p.sats = sats;
  const double hd = static_cast<double>(hdop);
  if (hd != hd || hd <= 0.0) {
    p.hdop_x100 = 0u;
  } else {
    const double scaled = hd * 100.0;
    p.hdop_x100 = (scaled >= 65535.0) ? 65535u : static_cast<uint16_t>(scaled + 0.5);
  }
  return p;
}

//! 編碼；out 需 ≥ kPayloadBytes。回傳寫入長度（固定 16），失敗回 0
inline size_t encode(const Pack& p, uint8_t* out, size_t cap) {
  if (out == nullptr || cap < kPayloadBytes) return 0;
  putU32(out, 0, static_cast<uint32_t>(p.lat_1e7));
  putU32(out, 4, static_cast<uint32_t>(p.lon_1e7));
  putU32(out, 8, static_cast<uint32_t>(p.alt_mm));
  out[12] = p.fixType;
  out[13] = p.sats;
  putU16(out, 14, p.hdop_x100);
  return kPayloadBytes;
}

//! 解碼；len 需 ≥ kPayloadBytes。成功回 true
inline bool decode(const uint8_t* in, size_t len, Pack& p) {
  if (in == nullptr || len < kPayloadBytes) return false;
  p.lat_1e7 = static_cast<int32_t>(getU32(in, 0));
  p.lon_1e7 = static_cast<int32_t>(getU32(in, 4));
  p.alt_mm = static_cast<int32_t>(getU32(in, 8));
  p.fixType = in[12];
  p.sats = in[13];
  p.hdop_x100 = getU16(in, 14);
  return true;
}

}  // namespace GpsPack
}  // namespace Components
#endif
