# Test fixture

## 3. DsMcu（下級，ESP32-S3-WROOM-1-N8R8）腳位表

| GPIO | 功能 | 週邊 | 方向 | 狀態 |
|---|---|---|---|---|
| 4 | 尾翼 SG90 #1（TAIL_1） | LEDC ch 0，timer 0，50 Hz | 輸出 | 分配 |
| 5 | 尾翼 SG90 #2（TAIL_2） | LEDC ch 1 | 輸出 | 分配 |
| 6 | 尾翼 SG90 #3（TAIL_3） | LEDC ch 2 | 輸出 | 分配 |
| 7 | 尾翼 SG90 #4（TAIL_4） | LEDC ch 3 | 輸出 | 分配 |
| 15 | 分離 MG92B 左（SEP_L） | LEDC ch 4 | 輸出 | 分配 |
| 16 | 分離 MG92B 右（SEP_R） | LEDC ch 5 | 輸出 | 分配 |
| 8 | I2C0 SDA：ICM-20948（0x69）、BME680（0x77）、CamLink（DsCam 的 XIAO ESP32S3，位址 TBD） | I2C0 | 雙向 | 分配；CamLink 確定用 I2C |
| 9 | I2C0 SCL | I2C0 | 輸出 | 分配 |
| 17 | GNSS UART1 TX → GNSS RX | UART1 | 輸出 | 分配 |
| 18 | GNSS UART1 RX ← GNSS TX | UART1 | 輸入 | 分配 |
| 10 | 電池電壓 ADC（ADC1_CH9），經分壓 | ADC1 | 類比輸入 | 分配；分壓比 TBD（電源組） |
| 47 | 臍帶 UART2 TX（箭→架） | UART2 | 輸出 | **預留，TBD**（延後處理） |
| 48 | 臍帶 UART2 RX（架→箭） | UART2 | 輸入 | **預留，TBD**（延後處理） |
| 11 | SD SPI MOSI | SPI2 | 輸出 | 分配 |
| 12 | SD SPI SCK | SPI2 | 輸出 | 分配 |
| 13 | SD SPI MISO | SPI2 | 輸入 | 分配 |
| 14 | SD SPI CS | SPI2 | 輸出 | 分配 |
| 43、44 | UART0 主控台 | UART0 | — | 保留 |
| 19、20 | USB | — | — | 保留 |
| 1、2、21、38～42 | 未分配 | — | — | 備用 |

尾翼編號 TAIL_1..4 對應實體哪一片尾翼，沿用 Controller 的分配（1／3 片管俯仰、2／4 片管偏航），安裝方向由 ActuatorMgr 的 `dir` 參數處理。

## 4. UsMcu（上級，ESP32-S3-WROOM-1-N8R8）腳位表

| GPIO | 功能 | 週邊 | 方向 | 狀態 |
|---|---|---|---|---|
| 4 | 上級開傘 SG90 | LEDC ch 0，timer 0，50 Hz | 輸出 | 分配（驅動元件尚未有） |
| 8 | I2C0 SDA：MPU6050（0x68）、CamLink（UsCam 的 XIAO ESP32S3，位址 TBD） | I2C0 | 雙向 | 分配 |
| 9 | I2C0 SCL | I2C0 | 輸出 | 分配 |
| 5 | DHT22 資料線 | RMT（單線） | 雙向 | 分配 |
| 11 | SD SPI MOSI | SPI2 | 輸出 | 分配 |
| 12 | SD SPI SCK | SPI2 | 輸出 | 分配 |
| 13 | SD SPI MISO | SPI2 | 輸入 | 分配 |
| 10 | SD SPI CS | SPI2 | 輸出 | 分配 |
| 1 | 電池電壓 ADC（ADC1_CH0），經分壓 | ADC1 | 類比輸入 | 分配；分壓比 TBD |
| 17 | GNSS UART1 TX → GNSS RX | UART1 | 輸出 | 分配 |
| 18 | GNSS UART1 RX ← GNSS TX | UART1 | 輸入 | 分配 |
| 43、44 | UART0 主控台 | UART0 | — | 保留 |
| 19、20 | USB | — | — | 保留 |
| 2、6、7、14～16、21、38～42、47、48 | 未分配 | — | — | 備用 |

上級雲台取消，所以 UsMcu 沒有雲台 PWM。

