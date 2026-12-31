// ESP32-S3 環境感測硬體常數，依據 docs/hardware/PINMAP.md（fad283e）。
// DsMcu 與 UsMcu 各有自己的 I2C0；此檔只記錄常數，不初始化匯流排。
// PINMAP 未指定 I2C 時脈，因此這裡不設定。
#ifndef ENVSENSING_ENVSENSINGPINS_HPP
#define ENVSENSING_ENVSENSINGPINS_HPP

namespace Components {
namespace EnvSensingPins {

constexpr int DS_I2C_PORT = 0;   // DsMcu I2C0：ICM-20948、BME680、CamLink（位址未定）
constexpr int DS_I2C_SDA = 8;
constexpr int DS_I2C_SCL = 9;

constexpr int US_I2C_PORT = 0;   // UsMcu I2C0：MPU6050、CamLink（位址未定）
constexpr int US_I2C_SDA = 8;
constexpr int US_I2C_SCL = 9;

constexpr int US_DHT22_GPIO = 5; // UsMcu DHT22，RMT 單線；DsMcu GPIO5 是尾翼舵機

}  // namespace EnvSensingPins
}  // namespace Components
#endif
