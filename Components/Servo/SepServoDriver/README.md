# SepServoDriver

- Owner: servo group (Evgeny)
- 通道：**2 顆**，左右各一：SEP_L（bit0，GPIO15，LEDC ch 4）、SEP_R（bit1，GPIO16，LEDC ch 5）；通道遮罩 0x03（`docs/hardware/PINMAP.md` §1、§3）
- 硬體：**2×MG92B**（取代舊的 3×MG996R）。分離時長臂往外轉 5～10° 釋放上級
- 兩顆**同一拍一起釋放**，沒有錯開。FlightMode 仍送遮罩 0x07（FlightMode 不改），bit2 在這裡被遮掉、忽略
- Formal identity: `model=MG92B`, `role=SEP` (ServoTypes); mismatch → FAULT + `ModelRoleMismatch`（舊的 `MG996R` 也會 FAULT）
- 控制方式照舊：同樣的 `SepCmd`（valid、seq 遞增）、握手 OFF→INIT→SELFTEST→READY／FAULT、只釋放一次（`Power.NvFlags`）、`fire_hold_s` 後停在 `fire_us`、開機時已釋放的通道輸出 `lock_us` 不重發、NV 寫入失敗維持 `lock_us` 可重試
- 參數預設：`lock_us` = 1500 µs（中位）、`fire_us` = 1542 µs（= 1500 + 42 µs，約 7.5°，取 PINMAP 5～10° 的中間值）。鎖定／釋放的脈寬與方向是 PINMAP §8 第 5 項 TBD：預設假設脈寬變大時長臂往外轉；左右若因鏡像安裝而方向相反，目前只有一組 `lock_us`／`fire_us` 給兩顆共用，需要台上確認
- Instance: DS `sepServoDriver` 0x3100; fire-once via `Power.SepReleasedGet`/`Set`
- PWM: shared `Components/Servo/Pwm`（ESP32-S3 LEDC low-speed）；SEP pins `ServoPwmPins::SEP_*`
- Topology proposal: `Components/Servo/INTEGRATION.md`
- Per-model core: `Mg92bCore`（`Components/Servo/ModelCores/`）；Sim 版 `SepServoDriverSim`（0x3180）用 `SepSimCore` + `Mg92bSimDevice`
