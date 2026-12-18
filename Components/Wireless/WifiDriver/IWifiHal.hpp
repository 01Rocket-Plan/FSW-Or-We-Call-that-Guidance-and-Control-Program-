// ======================================================================
// \title  IWifiHal.hpp
// \author 無線組（Viktor）
// \brief  WiFi HAL 介面（非阻塞、可注入）
//
//   WifiLinkCore 不得 #include 任何 ESP-IDF 或平台 HAL 頭檔；本介面是唯一
//   平台邊界。真機由平台以 esp_wifi + lwIP UDP 實作；測試用 WifiHalSim。
//   堆疊事件回呼（如 WIFI_EVENT_STA_DISCONNECTED）只設旗標或通知獨立重連任務，
//   絕不可在控制迴圈或 run() 內阻塞等待連線。
// ======================================================================
#ifndef WIRELESS_IWIFIHAL_HPP
#define WIRELESS_IWIFIHAL_HPP

#include <cstdint>

namespace Components {

//! 工作模式（與 FPP WifiMode 數值對齊）
enum class WifiHalMode : uint8_t { STA = 0, SOFT_AP = 1 };

//! 硬體型號（與 FPP WifiHwModel 數值對齊）
enum class WifiHwKind : uint8_t {
  UNSUPPORTED = 0,
  ESP32_INTERNAL_WIFI = 1,
};

//! 交給 HAL 的無線設定（來自 prmDb＋憑證介面；不含飛行金鑰）
struct WifiRadioConfig {
  WifiHwKind hwModel = WifiHwKind::ESP32_INTERNAL_WIFI;
  WifiHalMode mode = WifiHalMode::STA;
  uint8_t channel = 0;       //!< 0＝交給堆疊／AP；SoftAP 強制 1–13
  int8_t txPower_dBm = 20;   //!< 由 clampWifiConfig 夾到 8–20；HAL 可視板級再夾
  uint16_t localPort = 4211;
  //! IPv4 位址格式（peerIp／staticIp／subnetMask／gatewayIp 皆同）：
  //! 主機整數表示的大端序四段 (a<<24)|(b<<16)|(c<<8)|d（位元 31–24＝第一段 a），
  //! 例如 192.168.4.1＝0xC0A80401、255.255.255.0＝0xFFFFFF00（非小端序記憶體位元組序）。
  uint32_t peerIp = 0;
  uint16_t peerPort = 4211;
  bool learnPeerFromRx = false;
  //! STA 固定靜態 IPv4（0＝沿用 DHCP；非 0 時須搭配合法連續遮罩與同網段閘道）。
  uint32_t staticIp = 0;
  uint32_t subnetMask = 0;   //!< 例如 255.255.255.0＝0xFFFFFF00（staticIp==0 時忽略）
  uint32_t gatewayIp = 0;    //!< 例如 192.168.4.1＝0xC0A80401（0＝不設閘道；staticIp==0 時忽略）
  char ssid[33] = {0};
  char password[65] = {0};
};

//! WiFi HAL。全部非阻塞。
class IWifiHal {
 public:
  virtual ~IWifiHal() = default;

  //! 依設定啟動 STA 或 SoftAP（含靜態 IP 或 DHCP）並建立 UDP socket。失敗回 false。
  virtual bool stackStart(const WifiRadioConfig& cfg) = 0;
  //! 協定堆疊是否仍在運作（不是「已關聯」）
  virtual bool stackAlive() = 0;
  //! 無副作用自檢（例如讀 MAC）
  virtual bool selftest() = 0;
  //! 鏈路是否可用：STA 已關聯且有對端；SoftAP 至少一個客戶端且有對端
  virtual bool linkUp() = 0;
  //! 對目前對端送一個 UDP 資料報。緩衝滿或未就緒回 false（本資料尚未送出）。
  virtual bool send(const uint8_t* data, uint32_t len) = 0;
  //! 非阻塞取一個資料報。沒有回 0。
  //! 若資料報比 maxLen 長：消耗掉該包、不越界寫入，並回傳實際長度（＞maxLen），
  //! 讓上層計入溢位、不交半幀。learnPeerFromRx 時可在此更新對端。
  virtual int32_t pollRecv(uint8_t* data, uint32_t maxLen) = 0;
  //! 可選：RSSI（dBm）。沒有就回 0。
  virtual int8_t rssi_dBm() { return 0; }
  //! 可選：發起一次非阻塞 STA 重連（例如送給獨立重連任務或呼叫非阻塞 esp_wifi_connect()）。
  //! 絕不可在呼叫內阻塞等待連線完成。
  virtual bool requestReconnect() { return false; }
};

}  // namespace Components

#endif
