# System Architecture — Astra Quad

**Astra Quad** is an 18-DOF Tri-Mode Morphing Hexapod-to-Hexacopter Rescue Robot built for GPS-denied subterranean environments (collapsed coal mines, rubble galleries, flooded vertical shafts). Rather than carrying redundant ground and aerial propulsion assemblies, Astra Quad reuses the same six articulated limbs across three locomotion domains: **Crawl** (18-DOF IK hexapod), **Lock & Roll** (6-wheel omnidirectional drive), and **Transform & Fly** (symmetric $60^\circ$ hexacopter).

---

## 1. Overall System Block Diagram

```mermaid
flowchart TD
    subgraph PWR["Power Distribution Subsystem"]
        BATT["4S/6S LiPo Battery Pack"] --> PDB["Main PDB + INA226 Current/Voltage (0x44)"]
        PDB --> BUCK_LOGIC["200W 20A Buck #1 (5.0 V Regulated Rail)"]
        PDB --> BUCK_SERVO["200W 20A Buck #2 (6.0-7.4 V Servo Rail)"]
        PDB --> ESCS["6x 35A-45A BLHeli_32 ESCs (Unregulated VBAT)"]
    end

    subgraph COMPUTE["Companion Compute & Co-Processors"]
        RPI["Raspberry Pi 4B (4/8 GB) - Python Autonomy Stack"]
        STM["STM32 F405 Flight Controller (500 Hz PID Loop)"]
        ESP["ESP32 Telemetry Bridge (WiFi AP + OTA)"]
        RPI <-- "UART /dev/ttyAMA0 (MSP v1 @ 115200)" --> STM
        RPI <-- "UART /dev/ttyAMA2 (26B Binary @ 115200)" --> ESP
    end

    subgraph SENSORS["Subterranean Rescue Sensor Suite"]
        LIDAR["RPLidar A1M8 (USB-UART /dev/ttyUSB0)"] --> RPI
        D435["Intel RealSense D435i (USB 3.0)"] --> RPI
        RADAR["TI IWR1443 60 GHz mmWave (/dev/ttyACM0-1)"] --> RPI
        GIMBAL_CAM["Nose Gimbal RGB + IR Thermal (USB/V4L2)"] --> RPI
        GAS["CH4/CO/H2S/O2 Array via ADS1115 (I2C 0x48)"] --> RPI
        SONAR["4x HC-SR04 Ultrasonic Pods (BCM GPIO)"] --> RPI
        IMU_BARO["MPU6050 (0x68) + BMP280 (0x76) (I2C)"] --> STM
    end

    subgraph ACTUATION["Ground & Morphing Actuation"]
        PCA_L["PCA9685 Left (I2C 0x40, 50 Hz)"]
        PCA_R["PCA9685 Right (I2C 0x41, 50 Hz)"]
        SERVOS["18x Leg Servos (FL/ML/RL, FR/MR/RR) + 2x Gimbal"]
        WHEELS["6x Motorized Omni-Wheels"]
        RPI -- "I2C Bus 1 (400 kHz)" --> PCA_L
        RPI -- "I2C Bus 1 (400 kHz)" --> PCA_R
        BUCK_SERVO --> PCA_L
        BUCK_SERVO --> PCA_R
        PCA_L --> SERVOS
        PCA_R --> SERVOS
        PCA_L --> WHEELS
        PCA_R --> WHEELS
    end

    subgraph FLIGHT["Hexacopter Propulsion"]
        MOTORS["6x Brushless Motors (2809 1250KV) + Folding Props"]
        STM -- "TIM2/TIM3 PWM / DShot600" --> ESCS
        ESCS --> MOTORS
    end

    subgraph COMMS["Surface Command Link"]
        LORA["Ebyte E22 LoRa 433/915 MHz (UART2)"]
        GCS["Surface Rescue Ground Control Station"]
        ESP <-- "UART2 Transparent Mode" --> LORA
        LORA <-. "Long-Range Subterranean RF" .-> GCS
        ESP <-. "WiFi SoftAP (AstraQuad-Rescue-AP)" .-> GCS
    end

    BUCK_LOGIC --> RPI
    BUCK_LOGIC --> STM
    BUCK_LOGIC --> ESP
```

---

## 2. Hardware Architecture

Astra Quad partitions hard real-time stabilization from high-level perception and kinematics across three cooperating processors:

1. **Primary Companion Computer — Raspberry Pi 4B (ARMv8 Cortex-A72, 4/8 GB RAM):**
   - Runs Raspberry Pi OS (64-bit) and the Python 3.10+ autonomy stack (`src/raspberry_pi/main.py`).
   - Interfaces directly with high-bandwidth USB sensors (`RealSense D435i`, `RPLidar A1M8`, `IWR1443` radar, RGB/Thermal cameras) and low-speed I2C/GPIO buses (`2× PCA9685`, `ADS1115`, `INA226`, `4× HC-SR04`, hardware E-Stop, and $0^\circ$ hard-stop limit switch).
2. **Real-Time Flight Co-Processor — STM32F405RGT6 (`src/firmware/stm32_flight/flight_controller.cpp`):**
   - Executes a deterministic **500 Hz (`2000 µs`)** attitude and altitude control loop.
   - Reads the IMU (`MPU6050`/`ICM20689` @ `0x68`) via complementary filter ($\alpha = 0.98$) and barometer (`BMP280` @ `0x76`) over 400 kHz I2C, runs cascaded Roll/Pitch/Yaw/Alt PID controllers, and drives the 6 ESCs (`PA0–PA3, PB0–PB1`) in a $60^\circ$ symmetric hex-star mixer.
   - Enforces a **600 ms** MSP link-loss failsafe that executes an automatic controlled descent and motor disarm.
3. **Communications Co-Processor — ESP32 Bridge (`src/firmware/esp32_comm/telemetry.cpp`):**
   - Offloads RF packet framing, **CRC-16/CCITT-FALSE** validation, Ebyte E22 `AUX` flow-control gating, WiFi SoftAP telemetry serving (`AstraQuad-Rescue-AP`), and `ArduinoOTA` wireless firmware updates.

---

## 3. Software Architecture (Layered Stack)

The onboard control software (`src/raspberry_pi/`) is structured into five decoupled layers, paired with a standalone Three.js WebGL Digital Twin (`index.html`) for kinematics validation and mission simulation:

```mermaid
flowchart TB
    L5["Layer 5: Mission & Operator UI\nmain.py CLI · Flask (:5000) · ESP32 Web/OTA · index.html 3D Twin"]
    L4["Layer 4: AI & Autonomy\nnavigation.py (2D SLAM + A*) · human_detection.py (mmWave FFT) · Autonomy Fusion"]
    L3["Layer 3: Controllers & Kinematics\nservo_controller.py (18-DOF IK, Gaits) · motor_controller.py · AstraQuadController"]
    L2["Layer 2: Device Drivers\nflight_controller.py (MSP v1) · lidar_sensor.py · depth_sensor.py · gas_sensor.py"]
    L1["Layer 1: Hardware Abstraction (HAL)\nconfig.py (Pinouts/I2C) · adafruit_pca9685 · smbus2 · pigpio · RPi.GPIO · Sim Fallbacks"]

    L5 --> L4 --> L3 --> L2 --> L1
```

| Layer | Responsibility | Key Modules / Files |
| :--- | :--- | :--- |
| **5. Mission & Operator UI** | Autonomous 4-phase search-and-rescue sequencing, Flask telemetry API (`/health`, `/telemetry`), 3D WebGL Digital Twin | `src/raspberry_pi/main.py`, `index.html`, `src/firmware/esp32_comm/telemetry.cpp` |
| **4. AI & Autonomy** | 2D SLAM occupancy grid (`0.5 m` cells), A* obstacle-avoiding path planner, mode selection (`select_mode`), survivor vital-sign micro-Doppler FFT (`0.10–0.60 Hz` RR, `0.80–2.50 Hz` HR) | `modules/navigation.py`, `modules/human_detection.py`, `main.py` (`_evaluate_autonomy`) |
| **3. Controllers & Kinematics** | 50 Hz control loop, 18-DOF analytical IK with $\pm 15^\circ$ radial sector clamping, Tripod/Ripple/Wave gait generators, 3-axis body leveling, holonomic wheel mixing | `modules/servo_controller.py`, `modules/motor_controller.py`, `main.py` (`AstraQuadController`) |
| **2. Device Drivers** | Protocol framing & parsing: MSP v1 (`$M<` / `$M>`), 26-byte LoRa binary packets, RPLidar scan thread, RealSense aligned depth frames, I2C ADC calibration | `modules/flight_controller.py`, `modules/lidar_sensor.py`, `modules/depth_sensor.py`, `modules/gas_sensor.py` |
| **1. Hardware Abstraction (HAL)** | Bus & pin configuration (`config.py`), `adafruit_pca9685`, `smbus2`, `pigpio`, `RPi.GPIO`, `pyserial`, plus deterministic simulation fallbacks for CI/bench testing | `src/raspberry_pi/config.py`, `ServoAndWheelBus`, `SensorSuite` |

---

## 4. Communication Protocols

| Bus / Link | Physical Layer & Speed | Addressing / Port | Protocol & Payload |
| :--- | :--- | :--- | :--- |
| **I2C Bus 1** | 3.3 V Open-Drain (`SDA` GPIO2, `SCL` GPIO3), **400 kHz** | `0x40`, `0x41` (PCA9685); `0x48` (ADS1115); `0x44` (INA226); `0x68` (IMU); `0x76` (BMP280) | 12-bit PWM register writes (50 Hz servo frames) and 16-bit sensor register reads |
| **UART0 (Pi ↔ STM32)** | 3.3 V TTL Serial, **115200 baud** (`8N1`) | `/dev/ttyAMA0` (or `/dev/serial0`) | **MSP v1** (`$M<` / `$M>` with XOR checksum): `MSP_IDENT` (100), `MSP_MOTOR` (104), `MSP_ATTITUDE` (108), `MSP_ALTITUDE` (109), `MSP_SET_RAW_RC` (200) |
| **UART2 (Pi ↔ ESP32 ↔ E22)** | 3.3 V TTL Serial, **115200 baud** (`8N1`) | `/dev/ttyAMA2` → ESP32 UART1 (`GPIO16/17`) → UART2 (`GPIO26/27`) | **26-byte packed binary frame** (`sync=0xAA55`, `seq`, `mode`, `flags`, attitude, alt, battery mV, gas ppm, O2, HR, `CRC-16/CCITT-FALSE`) |
| **LoRa RF Link** | Sub-GHz **433 MHz** (Ch 23, 2400 bps air rate, +22 dBm TX) | Ebyte E22 Transparent Mode (`M0=0, M1=0`) | Bidirectional telemetry downlink (5–10 Hz) and GCS override uplink gated by `AUX` pin |
| **USB 3.0 & USB-UART** | 5 Gbps USB 3.0 + CDC/CP2102 Serial | RealSense D435i; RPLidar (`/dev/ttyUSB0` @ 115200); IWR1443 (`/dev/ttyACM0` cfg / `ACM1` data @ 921600) | Aligned `640×480` Z16/BGR8 frames; 360° laser rays; TLV binary packets (`MAGIC_WORD` `0201040306050807`) |
| **SPI (Auxiliary)** | 3.3 V SPI0 (`MOSI/MISO/SCLK/CE0`) | Reserved expansion header | Available for high-speed IMU/SD blackbox or optional display |
| **Wi-Fi HTTP / OTA** | 2.4 GHz 802.11n SoftAP (`AstraQuad-Rescue-AP`) | RPi Flask `:5000`; ESP32 WebServer `:80` & ArduinoOTA | REST JSON (`/telemetry`, `/health`, `/api/telemetry`) for surface/bench diagnostics |

---

## 5. Data Flow Diagrams

```mermaid
flowchart LR
    subgraph S1["Perception (10-30 Hz)"]
        L["RPLidar A1M8"] --> SLAM["2D Occupancy Grid & Roughness"]
        D["RealSense D435i"] --> PIT["Pit Drop-Off & Clearance"]
        R["IWR1443 mmWave"] --> VIT["Micro-Doppler FFT (HR/RR)"]
        G["Multi-Gas + HC-SR04"] --> HAZ["Hazard & Proximity Alerts"]
    end

    subgraph S2["Decision & Morphing (50 Hz)"]
        SLAM --> FUS["SensorSnapshot Fusion"]
        PIT --> FUS
        VIT --> FUS
        HAZ --> FUS
        FUS --> AUT["Autonomy & A* Navigator"]
        AUT --> FSM["Mode Supervisor"]
    end

    subgraph S3["Actuation & Telemetry"]
        FSM -- "CRAWL" --> IK["18-DOF IK + Tripod/Ripple/Wave"] --> PCA["Dual PCA9685 (0x40/0x41)"]
        FSM -- "ROLL" --> MIX["Holonomic Wheel Mixer"] --> PCA
        FSM -- "FLY" --> MSP["MSP_SET_RAW_RC (UART)"] --> STM_PID["STM32 500 Hz PID + Hex Mixer"] --> ESC_OUT["6x ESCs"]
        FUS -- "5 Hz" --> LORA_TX["26B Binary / JSON Packet"] --> RF["Ebyte E22 LoRa + WiFi AP"]
    end
```

---

## 6. Mode Transition State Machine

```mermaid
stateDiagram-v2
    [*] --> BOOT: Power-On & Self-Check
    BOOT --> CRAWL: PCA9685 Home (90°/90°/110°) & Sensors Ready

    CRAWL --> LOCK_AND_ROLL: Flat Corridor (roughness < 0.18)
    LOCK_AND_ROLL --> CRAWL: Rubble / Obstacle (roughness >= 0.18)

    CRAWL --> TRANSFORM_AND_FLY: Pit Drop-Off (> 1.45 m) & Overhead >= 1.10 m
    LOCK_AND_ROLL --> TRANSFORM_AND_FLY: Pit Drop-Off / Emergency Lift-Off

    state TRANSFORM_AND_FLY {
        [*] --> SPREAD_HEX_STAR: Coxa to 60°/90°/120° Symmetric Star
        SPREAD_HEX_STAR --> ENGAGE_HARDSTOP: Femur to 90° (0° Thrust Hard-Stop) + Tibia Skid (145°)
        ENGAGE_HARDSTOP --> ARM_AND_SPOOL: Verify HARDSTOP_SWITCH_PIN -> Arm STM32 -> Unfold Props
        ARM_AND_SPOOL --> IN_FLIGHT: Hover / Alt-Hold (500 Hz PID)
    }

    TRANSFORM_AND_FLY --> CRAWL: Touchdown (< 0.25 m) -> Disarm -> Unlock Hard-Stops
    TRANSFORM_AND_FLY --> LOCK_AND_ROLL: Touchdown (< 0.25 m) -> Disarm -> Low-CG (+9°) Stance

    CRAWL --> FAILSAFE: Critical Battery / Gas Explosion Risk
    LOCK_AND_ROLL --> FAILSAFE: Critical Battery / E-Stop
    TRANSFORM_AND_FLY --> FAILSAFE: MSP Timeout (> 600 ms) or Batt <= 13.6 V (4S)
    FAILSAFE --> ESTOP: Auto-Land Touchdown & Disarm All Motors
    ESTOP --> [*]: Hardware E-Stop (BCM4 LOW) Cuts PWM & ESCs
```

### Safe Morphing Sequence Guarantees
- **Ground → Flight:** The controller never arms the STM32 F405 until coxa joints settle into the $60^\circ$ symmetric star (`FL:60°, ML:90°, RL:120°, FR:120°, MR:90°, RR:60°`), femurs seat firmly against the $0^\circ$ horizontal mechanical thrust hard-stops (`HARDSTOP_SWITCH_PIN` verified), and tibias tuck to $145^\circ$ landing skids (`morph_settle_time_s = 1.2 s`).
- **Flight → Ground:** Ultrasonic/barometer confirmation (`altitude <= 0.25 m`) precedes `MSP_SET_RAW_RC` disarm (`AUX1 = 1000`), allowing folding propellers to stop before unloading the femur hard-stops.
- **Hardware E-Stop & Failsafe:** Triggering `ESTOP_INPUT` (`BCM4`, active-low) halts the 50 Hz loop, cuts omni-wheel PWM, and disarms all 6 brushless motors immediately. On link loss exceeding `600 ms` during flight, the STM32 F405 firmware enters `MODE_FAILSAFE` and ramps throttle down at `35 µs/s` while holding level attitude until touchdown.
