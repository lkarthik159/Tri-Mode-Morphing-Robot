# Wiring Diagram & Pin Reference — Astra Quad

Complete electrical pinout, I2C bus topology, power distribution schematic, and connector reference derived from [`src/raspberry_pi/config.py`](../src/raspberry_pi/config.py), [`src/firmware/stm32_flight/flight_controller.cpp`](../src/firmware/stm32_flight/flight_controller.cpp), and [`src/firmware/esp32_comm/telemetry.cpp`](../src/firmware/esp32_comm/telemetry.cpp).

---

## 1. Pin Mapping Tables

### 1.1 Raspberry Pi 4B GPIO Pinout (BCM Numbering)

| BCM Pin | Physical Pin | Direction | Signal / Constant (`config.py`) | Connected Device / Notes |
| :---: | :---: | :---: | :--- | :--- |
| **GPIO 2** | 3 | Bidirectional | `I2C1_SDA` | Shared I2C Bus 1 Data (400 kHz, 3.3 V) |
| **GPIO 3** | 5 | Output | `I2C1_SCL` | Shared I2C Bus 1 Clock (400 kHz, 3.3 V) |
| **GPIO 4** | 7 | Input (`PUD_UP`) | `ESTOP_INPUT` | Hardware E-Stop switch (Active-LOW to GND) |
| **GPIO 5 / 6** | 29 / 31 | Out / In | `ULTRASONIC_FRONT_TRIG` / `ECHO` | Front HC-SR04 pod (`ECHO` via 5 V→3.3 V divider) |
| **GPIO 12 / 13** | 32 / 33 | Out / In | `ULTRASONIC_REAR_TRIG` / `ECHO` | Rear HC-SR04 pod (`ECHO` via 5 V→3.3 V divider) |
| **GPIO 14 / 15** | 8 / 10 | TX / RX | `STM32_PORT` (`/dev/ttyAMA0`) | STM32 F405 UART (`115200 baud`, MSP v1) |
| **GPIO 0 / 1** | 27 / 28 | TX / RX | `LORA_PORT` (`/dev/ttyAMA2`) | UART2 to ESP32 Bridge (`GPIO 16/17`, `115200 baud`) |
| **GPIO 16 / 19** | 36 / 35 | Out / In | `ULTRASONIC_LEFT_TRIG` / `ECHO` | Left HC-SR04 pod (`ECHO` via 5 V→3.3 V divider) |
| **GPIO 20 / 21** | 38 / 40 | Out / In | `ULTRASONIC_RIGHT_TRIG` / `ECHO` | Right HC-SR04 pod (`ECHO` via 5 V→3.3 V divider) |
| **GPIO 17 / 27 / 22** | 11 / 13 / 15 | Out / Out / In | `LORA_M0` / `LORA_M1` / `LORA_AUX` | Direct Ebyte E22 mode & busy control (when direct-wired) |
| **GPIO 18** | 12 | PWM0 Out | `LED_HEADLIGHT_PWM` | Nose gimbal LED headlight driver (MOSFET gate) |
| **GPIO 23** | 16 | Output | `SURVIVOR_STROBE_PIN` | High-intensity survivor/gas-hazard beacon strobe |
| **GPIO 24** | 18 | Output | `STATUS_BUZZER_PIN` | Piezo hazard & mode-transition buzzer |
| **GPIO 25** | 22 | Output | `HEARTBEAT_LED_PIN` | Companion computer alive indicator |
| **GPIO 26** | 37 | Input | `HARDSTOP_SWITCH_PIN` | Hall/limit switch confirming $0^\circ$ femur hard-stop |

### 1.2 Dual PCA9685 Channel Mapping (`50 Hz`, `500–2500 µs`)

| Channel | PCA9685 `#0` (`0x40` — Left) | PCA9685 `#1` (`0x41` — Right) |
| :---: | :--- | :--- |
| **Ch 0 / 1 / 2** | `FL` Leg — Coxa / Femur / Tibia | `FR` Leg — Coxa / Femur / Tibia |
| **Ch 3 / 4 / 5** | `ML` Leg — Coxa / Femur / Tibia | `MR` Leg — Coxa / Femur / Tibia |
| **Ch 6 / 7 / 8** | `RL` Leg — Coxa / Femur / Tibia | `RR` Leg — Coxa / Femur / Tibia |
| **Ch 9 / 10 / 11** | `FL` / `ML` / `RL` Omni-Wheels (`1100–1900 µs`) | `FR` / `MR` / `RR` Omni-Wheels (`1100–1900 µs`) |
| **Ch 12 / 13** | Spare | Nose Gimbal **Yaw** (`Ch 12`) / **Pitch** (`Ch 13`) |
| **Ch 14 / 15** | Spare | Spare |

### 1.3 Co-Processor Pinouts (`STM32 F405` & `ESP32`)

| MCU | Pins | Peripheral / Function |
| :--- | :--- | :--- |
| **STM32F405** | `PA0, PA1, PA2, PA3, PB0, PB1` | 6× ESC PWM/DShot600 outputs (`M1–M6`, 400 Hz / 12-bit) |
| **STM32F405** | `PC13` / `PC14` | `LED_STATUS_PIN` (Mode blink) / `LED_ARM_PIN` (Solid when armed) |
| **STM32F405** | Internal `I2C` (`0x68`, `0x76`) | `MPU6050`/`ICM20689` IMU (`0x68`) + `BMP280` Barometer (`0x76`) |
| **ESP32** | `GPIO 16 (RX1)` / `GPIO 17 (TX1)` | `RpiSerial` (`UART1` ↔ Raspberry Pi `ttyAMA2` @ `115200`) |
| **ESP32** | `GPIO 26 (RX2)` / `GPIO 27 (TX2)` | `LoraSerial` (`UART2` ↔ Ebyte E22 TX/RX @ `115200`) |
| **ESP32** | `GPIO 32` / `33` / `34` | Ebyte E22 `M0` / `M1` (LOW=Transparent) / `AUX` (Input) |

---

## 2. I2C Bus Layout (Raspberry Pi Bus 1 @ 400 kHz)

```mermaid
flowchart LR
    RPI_I2C["Raspberry Pi 4B\nSDA (GPIO2) / SCL (GPIO3)\n4.7k Pull-ups to 3.3V"] --- BUS(("I2C Bus 1\n400 kHz"))
    BUS --- PCA0["0x40: PCA9685 #0\nLeft Legs + Left Wheels\n(A0-A5 = 000000)"]
    BUS --- PCA1["0x41: PCA9685 #1\nRight Legs + Right Wheels + Gimbal\n(A0 = 1 bridged)"]
    BUS --- INA["0x44: INA226\nBattery Voltage & Current"]
    BUS --- ADS["0x48: ADS1115\n16-bit Gas ADC (CH4/CO/H2S/O2)"]
    BUS --- OPT_IMU["0x68: Aux IMU (Optional)\n0x76: Aux Baro (Optional)"]
```

---

## 3. Power Distribution Schematic

```mermaid
flowchart TD
    BAT["6S 6000-8000 mAh LiPo\n(or 4S 4500 mAh) - XT90-S"] --> SW["Main Fuse / Kill Relay"]
    SW --> PDB["Main PDB + INA226 Shunt (0x44)"]

    PDB -- "Unregulated VBAT (14.8-25.2V)" --> ESC_BUS["6x 35A-45A BLHeli_32 ESCs\n(+ 1000uF 35V Cap each)"]
    ESC_BUS --> MOTORS["6x 2809 1250KV Brushless Motors"]

    PDB --> B1["200W 20A Buck #1 -> 5.0V Clean Logic Rail"]
    B1 --> RPI_P["Raspberry Pi 4B (5V Header + 5A Fuse)"]
    B1 --> MCU_P["STM32 F405 + ESP32 + E22 LoRa"]
    B1 --> SENS_P["RPLidar A1M8 + D435i + IWR1443 + Gas + 4x HC-SR04"]

    PDB --> B2["200W 20A Buck #2 -> 6.0-7.4V Actuator Rail"]
    B2 --> PCA_V["PCA9685 #0 & #1 V+ Screw Terminals"]
    PCA_V --> SERVO_P["18x Leg Servos + 2x Gimbal + 6x Omni-Wheels"]

    PDB -. "Star Ground Reference (GND)" .- B1
    PDB -. "Star Ground Reference (GND)" .- B2
```

---

## 4. Connector Reference

| Connection | Recommended Connector | Wire Gauge | Purpose / Polarity Note |
| :--- | :--- | :---: | :--- |
| **Main Battery Input** | **XT90-S** (Anti-Spark) | `10–12 AWG` | Prevents inrush arc when plugging 6S LiPo into PDB caps |
| **PDB → Buck Converters** | **XT60** or **M3 Ring Lugs** | `14 AWG` | High-vibration locking disconnect for power stages |
| **PDB → ESCs / Motors** | **3.5 mm Bullet** / Direct Solder | `16–18 AWG` | Direct solder at PDB; 3.5 mm bullets optional on motor phases |
| **Servo & Omni-Wheel Leads** | **3-pin JR / Futaba Dupont** | `22 AWG` | `Brown/Black = GND`, `Red = V+ (6–7.4 V)`, `Orange/Yellow = PWM` |
| **I2C & UART Harnesses** | **JST-GH 4-pin** (Pixhawk std) | `26–28 AWG` | Latching friction lock prevents disconnection during flight vibration |
| **HC-SR04 & Switches** | **JST-XH 2.54 mm** (2/4-pin) | `24–26 AWG` | Keyed headers on carrier board; `ECHO` uses `1 kΩ / 2 kΩ` divider |
| **RealSense D435i** | **USB-C Locking → USB 3.0 A** | Shielded USB 3 | Use thumbscrew-locking USB-C cable into Pi 4B blue USB 3.0 port |
| **Ebyte E22 LoRa Antenna** | **SMA Female → IPEX/U.FL** | `50 Ω` Coax | Never power E22 module without a matched 433/915 MHz antenna |
