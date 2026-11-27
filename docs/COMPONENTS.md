# Detailed Component Guide — Astra Quad

This guide documents every hardware component, interface, electrical rating, weight allocation, and Raspberry Pi 4B setup detail for the **Astra Quad** Tri-Mode Morphing Robot.

---

## 1. Master Hardware Component Inventory

### 1.1 Compute, Control & Telemetry Electronics

| Component | Model / Part | Key Specifications | Interface | Purpose in Astra Quad |
| :--- | :--- | :--- | :--- | :--- |
| **Companion Computer** | Raspberry Pi 4B (4 GB / 8 GB) | Quad-core Cortex-A72 @ 1.8 GHz, 4/8 GB RAM, Dual-band WiFi | USB 3.0, I2C, UART, GPIO | Runs Python 3.10+ autonomy loop (50 Hz), 18-DOF IK, SLAM, sensor fusion, Flask HUD |
| **Flight Controller** | STM32F405RGT6 FC Board | 168 MHz ARM Cortex-M4F, 1 MB Flash, 192 KB SRAM | UART0 (`115200`), 6× PWM/DShot | 500 Hz IMU/Baro attitude fusion, cascaded PID stabilization, hex-star motor mixing |
| **Telemetry Bridge** | ESP32-WROOM-32 DevKit | Dual-core LX6 @ 240 MHz, 4 MB Flash, 802.11n WiFi | UART1/UART2, WiFi SoftAP | Bridges 26-byte RPi packets to E22 LoRa, hosts `:80` telemetry page & `ArduinoOTA` |
| **PWM Servo Drivers (×2)** | PCA9685 16-Ch 12-Bit Boards | 40–1000 Hz, 4096-step resolution, 2.3–5.5 V logic | I2C Bus 1 (`0x40`, `0x41`) | Drives 18 leg servos, 6 omni-wheels, and 2 nose gimbal servos at 50 Hz |
| **LoRa Transceiver** | Ebyte E22-400T22D / 900T22D | 433 / 915 MHz SX1262/SX1268, +22 dBm TX, 2400 bps air rate | UART (`115200`) + `M0/M1/AUX` | Penetrates curved mine tunnels to stream gas alarms and survivor vitals to surface GCS |
| **Power Monitor** | TI INA226 Module | 0–36 V bus sense, 16-bit current/power ADC, programmable alert | I2C Bus 1 (`0x44`) | Tracks pack voltage & draw for `14.4 V` (4S) / `21.6 V` (6S) low-battery landing triggers |

### 1.2 Actuation, Propulsion & Mechanical Structure

| Component | Model / Spec | Qty | Interface / Rating | Purpose in Astra Quad |
| :--- | :--- | :---: | :--- | :--- |
| **Leg Servos (Std)** | RDS3225 / DS3235SG Metal-Gear | 18 | 50 Hz PWM (`500–2500 µs`), `25–35 kg·cm` @ 6.0 V | 3-DOF articulation per leg for `3.2–4.0 kg` prototype builds |
| **Leg Servos (Heavy)** | HV Brushless Digital Servo | 18 | 50 Hz PWM (`500–2500 µs`), `70–80 kg·cm` @ 7.4 V | Heavy-lift `6.0–7.0 kg` rescue builds under Tripod gait loads |
| **Gimbal Servos** | MG90S / DS929 Metal-Gear Micro | 2 | PCA9685 `#1` Ch `12, 13` (`4.8–6.0 V`) | 2-axis pan/tilt stabilization for Nose RGB + IR Thermal unit |
| **Brushless Motors** | 2809 `1250 KV` Outrunners | 6 | 3-phase AC via ESC, 6S (`22.2 V`), `2.50 kgf` max | Distal-femur hexacopter propulsion (`3× CW` + `3× CCW`) |
| **Flight ESCs** | 35A–45A BLHeli_32 (4S–6S) | 6 | STM32 `PA0–PA3, PB0–PB1` (DShot600 / 400 Hz PWM) | High-rate throttle modulation, active braking, and RPM telemetry |
| **Folding Propellers** | 7" (`177.8 mm`) Carbon-Nylon | 6 sets | M5 / T-mount hub (3 CW, 3 CCW) | Fold flush along femurs in ground modes; centrifugally deploy in flight |
| **Motorized Omni-Wheels** | 60–80 mm Roller Omni-Wheels | 6 | PCA9685 Ch `9–11` (`1100–1900 µs`) | Holonomic ground drive (`1.8 m/s`) in Lock & Roll mode |
| **Space-Frame & Bearings** | 6061-T6 / PETG-CF + 695ZZ | 1 + 18 | `5×13×4 mm` radial ball bearings | Rigid chassis (`~850 g` std) with CNC/reinforced $0^\circ$ thrust hard-stops |

---

## 2. Raspberry Pi 4B Setup

### 2.1 OS, Cooling & Power Conditioning
- **Operating System:** Flash **Raspberry Pi OS (64-bit, Bookworm or Bullseye)** onto a high-endurance `32 GB+` MicroSD card (`A2` rating). Ensure Python `>= 3.10` is active.
- **Thermal Management:** Install an anodized aluminum heatsink with a 5 V blower fan. Continuous RealSense point-cloud alignment, OpenCV thermal colormapping, and 50 Hz IK execution sustain `3.5–5.5 W` SoC load inside an enclosed mine-rated shell.
- **Clean 5 V Supply:** Power the Pi via Buck #1 (`5.05 V` tuned under load) directly through the 5 V GPIO header pins (protected by a `5 A` inline blade fuse) or a short high-gauge USB-C pigtail to prevent undervoltage (`vcgencmd get_throttled == 0x0`).

### 2.2 Kernel Interface Configuration
Run `sudo raspi-config` → **Interface Options**, and configure:
1. **I2C:** Enable ARM I2C (`dtparam=i2c_arm=on,i2c_arm_baudrate=400000` in `/boot/firmware/config.txt`).
2. **Serial / UART:** Disable login shell over serial; enable serial port hardware (`enable_uart=1`). Add `dtoverlay=disable-bt` (dedicates `/dev/ttyAMA0` to STM32 F405) and `dtoverlay=uart2` (exposes `/dev/ttyAMA2` on `GPIO 0/1` for ESP32/LoRa).
3. **Verify Buses:**
   ```bash
   sudo apt update && sudo apt install -y i2c-tools python3-pip python3-venv git
   i2cdetect -y 1   # Expect 0x40, 0x41, 0x44, 0x48
   ls -l /dev/ttyAMA* /dev/ttyUSB* /dev/ttyACM*
   ```

---

## 3. Sensor Specifications & Datasheet Links

| Sensor | Measurement Range & Specs | Software Parameters & Thresholds | Official Datasheet / Reference |
| :--- | :--- | :--- | :--- |
| **Slamtec RPLidar A1M8** | `0.15–12.0 m` range, `8000 samples/s`, $1^\circ$ angular res, 5.5–10 Hz scan, `5 V / 400 mA` | `/dev/ttyUSB0 @ 115200`, `LIDAR_OBSTACLE_STOP_M = 0.65 m`, `LIDAR_RUBBLE_VARIANCE_THRESHOLD = 0.18` | [Slamtec RPLidar A1M8 Datasheet](https://www.slamtec.com/en/Lidar/A1) |
| **Intel RealSense D435i** | Active IR stereo depth (`0.3–3.0 m+`), $87^\circ \times 58^\circ$ FOV, global shutter, integrated Bosch BMI055 IMU, USB 3.0 | `640×480 @ 30 fps` Z16/BGR8, `PIT_DROPOFF_DEPTH_M = 1.45 m`, `OVERHEAD_CLEARANCE_MIN_M = 1.10 m` | [Intel RealSense D435i Datasheet](https://www.intelrealsense.com/depth-camera-d435i/) |
| **TI IWR1443 mmWave** | 60 / 76–81 GHz FMCW radar, `0.2–8.0 m` through-rubble micro-Doppler, dual USB-UART | `/dev/ttyACM0` (cfg) & `/dev/ttyACM1` (data @ `921600`), RR `0.10–0.60 Hz`, HR `0.80–2.50 Hz`, conf `>= 0.70` | [TI IWR1443 Datasheet (PDF)](https://www.ti.com/lit/ds/symlink/iwr1443.pdf) |
| **Nose RGB + IR Thermal** | `640×480` low-light optical RGB + LWIR thermal core (`-20 to 120 °C`, Ironbow LUT) | `/dev/video0` & `/dev/video2`, human lock `31.0–40.5 °C`, LED headlight `BCM 18` PWM | [OpenCV V4L2 Capture Docs](https://docs.opencv.org/4.x/) |
| **Multi-Gas Array + ADS1115** | Catalytic/NDIR $\text{CH}_4$ (`0–5%` LEL) + electrochemical $\text{CO}$, $\text{H}_2\text{S}$, $\text{O}_2$ via 16-bit ADC | I2C `0x48`; warn limits: $\text{CH}_4 \ge 1.0\%$ LEL, $\text{CO} \ge 25$ ppm, $\text{H}_2\text{S} \ge 10$ ppm, $\text{O}_2 \le 19.5\%$ | [TI ADS1115 16-Bit ADC Datasheet](https://www.ti.com/lit/ds/symlink/ads1115.pdf) |
| **4× HC-SR04 Pods** | `0.02–4.00 m` ultrasonic range, `±3 mm` resolution, 40 kHz burst, `5 V` | `30 ms` timeout, `ULTRASONIC_WARN_M = 1.50 m`, `ULTRASONIC_CRITICAL_M = 0.55 m` | [HC-SR04 Ultrasonic Datasheet](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf) |
| **MPU6050 / ICM20689** | 6-axis IMU: $\pm 8\text{ g}$ (`4096 LSB/g`), $\pm 500^\circ/\text{s}$ (`65.5 LSB/°/s`) | STM32 I2C `0x68` @ 400 kHz, 500 Hz complementary filter ($\alpha = 0.98$) | [InvenSense MPU-6050 Datasheet](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Datasheet1.pdf) |
| **BMP280 Barometer** | `300–1100 hPa`, $\pm 0.12\text{ hPa}$ ($\pm 1\text{ m}$ relative), `1.8–3.6 V` | STM32 I2C `0x76` (`0xF4 = 0x57`), low-pass $\alpha = 0.08$ altitude hold | [Bosch BMP280 Datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp280-ds001.pdf) |
| **Ebyte E22 LoRa** | SX1262/68 LoRa, `433/915 MHz`, `+22 dBm`, `-148 dBm` sensitivity | `UART 115200`, Ch `23`, `M0=0, M1=0` transparent mode, 26-byte CRC-16 frame | [Ebyte E22 Series User Manual](https://www.ebyte.com/en/product-view-news.html?id=445) |

---

## 4. Motor and ESC Specifications

### 4.1 Hexacopter Propulsion Matrix (6× Motors)
Astra Quad targets a **minimum 2.0:1 Thrust-to-Weight Ratio (TWR)** to handle mine-shaft downdrafts and carry rescue sensors safely:

| Motor & Prop Config (×6) | Cell Count | Max Thrust / Motor | Total Max Thrust | Safe Max AUW (2:1 TWR) | TWR @ 6.5 kg | Peak Current (6×) | Min Arm Radius | Min Tunnel Width |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **2306 1700KV** (5" 3-blade) | 4S (`14.8 V`) | `1.35 kgf` | `8.10 kgf` | `4.05 kg` | `1.25` *(Unsafe)* | ~192 A | `198.5 mm` | `1.12 m` |
| **2807 1700KV** (6" 3-blade) | 4S (`14.8 V`) | `2.00 kgf` | `12.00 kgf` | `6.00 kg` | `1.85` *(Marginal)* | ~252 A | `211.2 mm` | `1.17 m` |
| **2809 1250KV** (7" 3-blade) *(Default)* | 6S (`22.2 V`) | `2.50 kgf` | `15.00 kgf` | `7.50 kg` | **`2.31`** *(Safe)* | ~270 A | `223.9 mm` | `1.23 m` |
| **3115 900KV** (9" folding) | 6S (`22.2 V`) | `3.60 kgf` | `21.60 kgf` | `10.80 kg` | **`3.32`** *(Strong)* | ~312 A | `253.6 mm` | `1.34 m` |

- **Flight ESCs:** 6× **35A–45A BLHeli_32** ESCs rated for 4S–6S (`14.8–25.2 V`), configured for **DShot600** (or 400 Hz PWM `1000–2000 µs` in `flight_controller.cpp`, idle `1080 µs`, hover ~`48%`). Active braking (`Damped Light`) stops propellers rapidly upon landing.
- **Rotation Layout:** `FL: CW`, `ML: CCW`, `RL: CW`, `FR: CCW`, `MR: CW`, `RR: CCW` for zero net yaw torque.
- **Omni-Wheel Drive (×6):** Integrated geared wheel motors driven via bidirectional ESCs on PCA9685 channels `9–11` (`1100–1900 µs`, `1500 µs` neutral, `1.8 m/s` max speed).

---

## 5. Servo Specifications & Hard-Stop Engineering

- **PWM Timing (`ServoConfig`):** `50 Hz` (`20 ms` period), `500–2500 µs` pulse span mapped across `0–180°` (12-bit PCA9685 = `~4.88 µs` step resolution), slew-limited to `240°/s`.
- **Joint Ranges:** Coxa `45°–135°` (home `90°`, $\pm 15^\circ$ sector clamp in Crawl; `60°/90°/120°` hex-star in Fly), Femur `15°–165°` (home `90°`), Tibia `10°–170°` (home `110°`).
- **Worst-Case Tripod Torque Sizing:** With 3 legs supporting the robot ($N = 3$) and dynamic shock factor $SF = 1.5$:
  $$\tau_{\text{femur}} = \left(\frac{W_{\text{AUW}}}{3}\right) \times L_{\text{eff}} \times 1.5$$
  - `3.2 kg` prototype ($L_{\text{eff}} = 10\text{ cm}$): `16.0 kg·cm` → use **25–35 kg·cm** servos.
  - `6.5 kg` heavy-lift ($L_{\text{eff}} = 15\text{ cm}$): `48.75 kg·cm` → use **70–80 kg·cm** HV servos (or Wave gait $N=5$ for `29.25 kg·cm`).
- **Mechanical $0^\circ$ Hard-Stop Hinge:** In Flight mode, femurs rotate to `90°` against structural chassis hard-stops (`HARDSTOP_SWITCH_PIN` verified on `BCM 26`). Upward rotor thrust bypasses the servo gearboxes completely.

---

## 6. Power Distribution Details

- **Primary Battery:** **6S `6000–8000 mAh` ($\ge 45\text{C}$) LiPo** (`22.2 V` nominal, `133–177 Wh`) for heavy-lift 7"/9" builds, or **4S `4500 mAh` LiPo** (`14.8 V`) for lightweight prototypes.
- **Three Isolated Power Domains:**
  1. **Unregulated VBAT Bus:** XT90-S → `150 A` PDB + `INA226` shunt → 6× BLHeli_32 ESCs (each bypassed with a `1000 µF 35V` low-ESR capacitor).
  2. **Clean 5.0 V Logic Bus (200W 20A Buck #1):** Powers Raspberry Pi 4B, STM32 F405, ESP32, Ebyte E22, RPLidar, RealSense D435i, IWR1443, gas array, and 4× HC-SR04 pods.
  3. **High-Current 6.0–7.4 V Actuator Bus (200W 20A Buck #2):** Powers PCA9685 `#0` and `#1` `V+` servo rails exclusively so `25–40 A` leg stall spikes cannot brown out the companion computer.
- **Battery Thresholds (`config.py`):** 4S warn `14.4 V` / critical auto-land `13.6 V` (scale to `21.6 V` / `20.4 V` for 6S). Estimated endurance: ~`35–45 min` Roll, ~`20–28 min` Crawl, ~`8–12 min` Flight.

---

## 7. Weight Budget Breakdown

| Subsystem | Standard Prototype (4S / 5"–6") | Heavy-Lift Rescue (6S / 7"–9") | % of Heavy AUW | Engineering Notes |
| :--- | :---: | :---: | :---: | :--- |
| **Chassis, Legs & 18× 695ZZ Bearings** | `850 g` | `1,350 g` | `20.8%` | PETG-CF limbs + 6061-T6 decks & hard-stops |
| **18× Leg Servos + Brackets + 2× Gimbal** | `1,080 g` | `1,520 g` | `23.4%` | `60 g/servo` (Std) vs. `80 g/servo` HV (Heavy) |
| **6× Brushless Motors + ESCs + Folding Props** | `480 g` | `920 g` | `14.2%` | `2807` + 35A ESCs vs. `2809` + 45A ESCs |
| **6× Motorized Omni-Wheels + Hubs** | `360 g` | `640 g` | `9.8%` | Geared micro-drives + lateral roller wheels |
| **Compute & PCBs (RPi, STM32, ESP32, PCA, PDB)** | `240 g` | `310 g` | `4.8%` | Includes heatsinks, buck converters & harness |
| **Rescue Sensor Suite (All 6 Modalities)** | `390 g` | `780 g` | `12.0%` | LiDAR, D435i, IWR1443, RGB+IR, Gas, 4× Sonar |
| **LiPo Battery Pack** | `450 g` (4S 4500) | `980 g` (6S 7000) | `15.1%` | Center-mounted under CG for neutral trim |
| **Total All-Up Weight (AUW)** | **`3,850 g` (`3.85 kg`)** | **`6,500 g` (`6.50 kg`)** | **`100.0%`** | **TWR = `2.31×` (Heavy 2809/6S) / `3.12×` (Std 2807)** |
