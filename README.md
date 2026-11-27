<div align="center">

<!-- Banner / Hero Header -->
<img src="https://capsule-render.vercel.app/api?type=waving&color=0:0b0e14,50:0369a1,100:0284c7&height=210&section=header&text=ASTRA%20QUAD&fontSize=56&fontColor=ffffff&fontAlignY=38&desc=Tri-Mode%20Morphing%20Hexapod-to-Hexacopter%20Rescue%20Robot&descAlignY=62&descSize=18" alt="Astra Quad Banner" width="100%" />

<h3>An 18-DOF Amphibious-Terrain Search &amp; Rescue Platform: Crawl · Lock &amp; Roll · Transform &amp; Fly</h3>

<p>
  <a href="https://www.python.org/downloads/"><img src="https://img.shields.io/badge/Python-3.10%2B-3776AB?style=for-the-badge&logo=python&logoColor=white" alt="Python 3.10+"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-22c55e?style=for-the-badge&logo=opensourceinitiative&logoColor=white" alt="License: MIT"></a>
  <a href="https://lkarthik159.github.io/Tri-Mode-Morphing-Robot-3D-Simulation-/"><img src="https://img.shields.io/badge/GitHub%20Pages-Live%203D%20Sim-0ea5e9?style=for-the-badge&logo=githubpages&logoColor=white" alt="GitHub Pages Live 3D Simulation"></a>
  <a href="https://github.com/lkarthik159/Tri-Mode-Morphing-Robot/stargazers"><img src="https://img.shields.io/github/stars/lkarthik159/Tri-Mode-Morphing-Robot?style=for-the-badge&color=f59e0b&logo=github" alt="GitHub Stars"></a>
  <a href="https://threejs.org/"><img src="https://img.shields.io/badge/Three.js-r128%20WebGL-000000?style=for-the-badge&logo=threedotjs&logoColor=white" alt="Three.js r128"></a>
</p>

<p>
  <a href="https://lkarthik159.github.io/Tri-Mode-Morphing-Robot-3D-Simulation-/"><strong>🚀 Launch Live 3D Simulation</strong></a>
  ·
  <a href="#-tri-mode-locomotion-architecture"><strong>🔄 Tri-Mode Architecture</strong></a>
  ·
  <a href="#-complete-hardware-components"><strong>🔩 Hardware Specs</strong></a>
  ·
  <a href="#-bill-of-materials-bom"><strong>🧾 BOM</strong></a>
  ·
  <a href="#-installation--setup-guide-raspberry-pi"><strong>🍓 Raspberry Pi Setup</strong></a>
</p>

</div>

---

## 🌟 Overview & Key Features

**Astra Quad** is an **18-DOF Tri-Mode Morphing Hexapod-to-Hexacopter Rescue Robot** purpose-built for hazardous, GPS-denied subterranean environments—including collapsed underground coal mines, rubble-choked galleries, flooded vertical shafts, and narrow cave passages.

Instead of carrying separate wheel, leg, and rotor assemblies with dead-weight penalties, Astra Quad **reuses the same six articulated limbs** across all three locomotion domains:

- 🕷️ **18-DOF Analytical Inverse Kinematics (`CRAWL`)** — Radial-sector-clamped ($\pm 15^\circ$) IK solver with **Tripod**, **Ripple**, and **Wave** gaits, 3-axis body attitude stabilization (Pitch/Roll/Yaw), and guaranteed zero leg-to-leg collisions.
- 🛞 **6-Wheel Omnidirectional Drive (`LOCK & ROLL`)** — Legs fold into a rigid low-CG chassis stance while six motorized omni-wheels deliver high-speed, low-power traversal along haulage floors and mine rails.
- 🚁 **Hexacopter Morphing Flight (`TRANSFORM & FLY`)** — Coxa joints index into a symmetric $60^\circ$ hex-star, femurs lock level against **mechanical $0^\circ$ thrust hard-stops** (bypassing servo gearboxes), tibia claws tuck into landing skids, and six folding carbon propellers unfold from the femur segments to clear flooded pits and vertical obstacles.
- 📡 **Subterranean Rescue Sensor Suite** — Real-time fusion of **360° 2D/3D LiDAR SLAM**, **Intel RealSense D435i RGB-D depth mapping**, **60 GHz mmWave through-rubble human radar**, **Nose Gimbal RGB + Ironbow IR thermal imaging**, **Multi-Gas hazard telemetry** ($\text{CH}_4, \text{CO}, \text{H}_2\text{S}, \text{O}_2$), and **4× ultrasonic proximity pods**.
- 📶 **Long-Range Underground Telemetry** — **Ebyte E22 LoRa** link transmits compressed gas hazard logs, survivor vitals, and telemetry back to the surface rescue command post.
- 🌐 **Interactive WebGL 3D Digital Twin** — Full browser-based Three.js simulation featuring an autonomous 4-phase search-and-rescue mission, live offscreen nose camera rendering, CAD explode view, X-ray shell, and real-time HUD overlays.

---

## 📑 Table of Contents

1. [Overview & Key Features](#-overview--key-features)
2. [Tri-Mode Locomotion Architecture](#-tri-mode-locomotion-architecture)
3. [System Architecture](#-system-architecture)
4. [Complete Hardware Components](#-complete-hardware-components)
5. [Software Architecture](#-software-architecture)
6. [Sensor Suite & Capabilities](#-sensor-suite--capabilities)
7. [Thrust, Lift & Tunnel Clearance Calculations](#-thrust--lift--tunnel-clearance-calculations)
8. [Servo Torque & Hard-Stop Engineering](#-servo-torque--hard-stop-engineering)
9. [Bill of Materials (BOM)](#-bill-of-materials-bom)
10. [Project Directory Structure](#-project-directory-structure)
11. [Installation & Setup Guide (Raspberry Pi)](#-installation--setup-guide-raspberry-pi)
12. [How to Run the 3D Simulation](#-how-to-run-the-3d-simulation)
13. [Controls Reference](#-controls-reference)
14. [Screenshots & Demo](#-screenshots--demo)
15. [CI/CD & Quality Workflows](#-cicd--quality-workflows)
16. [Contributing](#-contributing)
17. [License](#-license)
18. [Credits & Acknowledgments](#-credits--acknowledgments)

---

## 🔄 Tri-Mode Locomotion Architecture

| Mode | Key | Kinematic Configuration | Propulsion / Actuation | Optimal Terrain & Mission Role |
| :--- | :---: | :--- | :--- | :--- |
| **1. CRAWL** | `1` | 18-DOF analytical IK with $\pm 15^\circ$ radial sector clamping, 3-axis body leveling (Pitch/Roll/Yaw), zero leg crossing | 18× High-Torque Digital Servos (3-DOF/leg: Coxa, Femur, Tibia) via 2× PCA9685 | Collapsed coal rubble, steep rocky inclines, timber debris, uneven cave floors |
| **2. LOCK & ROLL** | `2` | Coxa neutral, femurs angled at $+9^\circ$ low-CG stance, tibias tucked vertically to plant wheel axles | 6× Motorized Omni-Wheels with lateral rollers (differential + holonomic strafe) | Flat haulage corridors, steel mine rails, long-distance battery-saving approach |
| **3. TRANSFORM & FLY** | `3` | Coxa spreads to $60^\circ$ symmetric star; femurs lock horizontally ($0^\circ$) into mechanical thrust hard-stops; tibias tuck as landing skids | 6× Brushless Outrunners (2807–3115 KV) + 6× Folding Carbon Props + STM32 F405 FC | Flooded mine pits, vertical ventilation shafts, impassable rockfall chasms |

---

## 🏗️ System Architecture

```mermaid
flowchart TD
    subgraph PWR["⚡ Power Distribution Subsystem"]
        LIPO["4S / 6S LiPo Battery Pack"] --> PDB["Main Power Distribution Board + Current Sensor"]
        PDB --> BUCK1["Dual 200W 20A Buck Converters (5V / 6V-7.4V)"]
        PDB --> ESC["6x 35A-45A BLHeli_32 ESCs"]
    end

    subgraph COMPUTE["🧠 High-Level Autonomy (Raspberry Pi 4B - Python)"]
        RPI["Raspberry Pi 4B Companion Computer"]
        SLAM["360° SLAM & Path Planner"]
        IK["18-DOF Analytical IK & Gait Engine"]
        FSM["Tri-Mode Morphing State Machine"]
        FUSION["Hazard & Survivor Sensor Fusion"]
        RPI --> SLAM --> FSM --> IK
        RPI --> FUSION
    end

    subgraph SENSORS["🛰️ Subterranean Rescue Sensor Suite"]
        LIDAR["RPLidar A1M8 (360° UART/USB)"] --> RPI
        REALSENSE["Intel RealSense D435i RGB-D (USB 3.0)"] --> RPI
        MMWAVE["60 GHz mmWave Radar IWR1443 (UART)"] --> RPI
        GIMBAL["Nose Gimbal RGB + Ironbow IR Thermal"] --> RPI
        GAS["Multi-Gas Array: CH4, CO, H2S, O2 (I2C/ADC)"] --> RPI
        ULTRA["4x HC-SR04 Ultrasonic Pods (GPIO)"] --> RPI
    end

    subgraph ACTUATE["🦾 Ground & Morphing Actuation"]
        PCA["2x PCA9685 16-Ch PWM Drivers (I2C)"]
        SERVOS["18x High-Torque Digital Servos (25-80 kg·cm)"]
        WHEELS["6x Motorized Omni-Wheels"]
        RPI -- "I2C Bus (400 kHz)" --> PCA
        BUCK1 -- "Regulated 6V-7.4V Rail" --> PCA
        PCA --> SERVOS
        PCA --> WHEELS
    end

    subgraph FLIGHT["🚁 Flight Control & Propulsion"]
        FC["STM32 F405 Flight Controller (Betaflight / INAV)"]
        MOTORS["6x Brushless Motors (2807-3115 KV) + Folding Props"]
        RPI <-- "MAVLink / MSP over UART" --> FC
        FC -- "DShot600" --> ESC
        ESC --> MOTORS
    end

    subgraph COMMS["📡 Surface Rescue Link"]
        LORA["Ebyte E22 LoRa Transceiver (UART)"]
        GCS["Ground Control Station (Telemetry & Alerts)"]
        RPI <-- "Encrypted LoRa Packet Stream" --> LORA
        LORA <-. "Long-Range RF" .-> GCS
    end
```

---

## 🔩 Complete Hardware Components

### 1. Compute, Control & Telemetry
| Component | Model / Spec | Interface | Role in Astra Quad |
| :--- | :--- | :--- | :--- |
| **Companion Computer** | Raspberry Pi 4B (4 GB / 8 GB RAM) | USB 3.0, I2C, UART, GPIO | Runs Python autonomy, IK/gait engine, SLAM, mmWave/gas fusion, and telemetry |
| **Flight Controller** | STM32 F405 (Betaflight / INAV) | UART (MSP/MAVLink), DShot600 | High-rate PID attitude stabilization, barometer/IMU fusion, motor mixing in Flight Mode |
| **PWM Servo Drivers** | 2× PCA9685 16-Channel 12-bit | I2C (`0x40`, `0x41`) | Drives 18 leg servos + 6 omni-wheel ESCs/drivers + nose gimbal pitch/yaw |
| **Long-Range Telemetry** | Ebyte E22 LoRa Module (433/915 MHz) | UART (`115200 baud`) | Penetrates tunnel bends to relay survivor locks, gas alarms, and health metrics |

### 2. Actuation, Propulsion & Power
| Component | Specification | Quantity | Key Engineering Detail |
| :--- | :--- | :---: | :--- |
| **Leg Joint Servos** | High-Torque Metal-Gear Digital (`25–80 kg·cm`) | 18 | 3-DOF per leg (Coxa yaw, Femur pitch, Tibia pitch) sized for 3.2–7.0 kg AUW |
| **Brushless Motors** | `2807` – `3115 KV` Outrunners | 6 | Mounted at distal femur ends; 3× CW and 3× CCW rotation for torque balance |
| **Folding Propellers** | `5"–9"` Carbon-Nylon Folding Blades (3 CW / 3 CCW) | 6 sets | Fold flush along femurs during Crawl/Roll; centrifugally unfold in Fly mode |
| **Flight ESCs** | 35A–45A BLHeli_32 (4S–6S capable) | 6 | DShot600 digital throttle control with RPM telemetry & active braking |
| **Omni-Wheels** | Motorized Omni-Wheels with Free-Spinning Rollers | 6 | Enables zero-radius turning and lateral strafing in Lock & Roll mode |
| **Power System** | 4S (4500 mAh) or 6S (6000–8000 mAh) LiPo + 2× 200W 20A Buck | 1 + 2 | Splits high-current flight bus from noise-isolated 6.0–7.4 V servo bus |
| **Chassis & Bearings** | 6061 Aluminum / PETG-CF Space-Frame + 695ZZ Bearings (`5×13×4 mm`) | 18 bearings | Lightweight (~850 g) frame with integrated $0^\circ$ mechanical thrust hard-stops |

---

## 💻 Software Architecture

Astra Quad is designed with a **dual-layer software architecture**: an onboard Python/STM32 robotics control stack for physical hardware, paired with a zero-dependency Three.js **3D Digital Twin** (`index.html`) for simulation, kinematics validation, and operator training.

```mermaid
stateDiagram-v2
    [*] --> CRAWL: Boot & Servo Home
    CRAWL --> LOCK_AND_ROLL: Mode [2] / Flat Corridor Detected
    LOCK_AND_ROLL --> CRAWL: Mode [1] / Rubble Detected
    CRAWL --> TRANSFORM_AND_FLY: Mode [3] / Flooded Pit or Shaft
    LOCK_AND_ROLL --> TRANSFORM_AND_FLY: Mode [3] / Emergency Lift-Off
    TRANSFORM_AND_FLY --> CRAWL: Touchdown + Prop Fold + Unlock Hard-Stops
    TRANSFORM_AND_FLY --> LOCK_AND_ROLL: Touchdown + Low-CG Stance
```

### Onboard Hardware Stack (Raspberry Pi 4B + STM32 F405)
- **Kinematic & Gait Engine (`Python / NumPy`)** — Analytical 3-DOF leg IK solver with $\pm 15^\circ$ radial sector clamping to guarantee adjacent legs never collide. Supports dynamic transitions between **Tripod** (fast, 3-leg support), **Ripple** (balanced), and **Wave** (5-leg support, minimum servo torque) gaits.
- **Mode & Morphing Supervisor** — Coordinates safe sequencing:
  - *Ground → Flight:* Spreads coxa joints to $60^\circ$ star → levels femurs against $0^\circ$ mechanical hard-stops → tucks tibia claws → arms STM32 F405 → spools brushless motors to unfold props.
  - *Flight → Ground:* Confirms ultrasonic/baro touchdown → cuts DShot throttle → folds blades → disengages hard-stop preload → resumes IK stance.
- **Perception & Hazard Pipeline** — Ingests RPLidar A1M8 2D scans, RealSense D435i point clouds, IWR1443 mmWave micro-Doppler FFT peaks (breathing/heartbeat), and multi-gas ADC thresholds to trigger emergency survivor strobes and LoRa alerts.

### Interactive 3D Digital Twin (`index.html`)
- Built with **Three.js r128** + `OrbitControls`, **ACES Filmic Tone Mapping**, and a custom dual-environment scene (**Underground Coal Mine** with rails, timber props, coal dust particles, flooded pit, and trapped survivor vs. **CAD Lab Grid**).
- Features an offscreen `THREE.WebGLRenderTarget` (`250×132`) rendering a real-time **Nose Gimbal Feed** switchable between **LED-lit RGB** and **false-color Ironbow IR Thermal**, plus live **72-ray LiDAR SLAM**, **Depth Heatmap**, **mmWave Vitals**, **Ultrasonic**, and **Multi-Gas** panels.

---

## 🛰️ Sensor Suite & Capabilities

| Sensor | Model / Hardware | Telemetry Output | Underground Rescue Capability |
| :--- | :--- | :--- | :--- |
| **360° LiDAR Turret** | Slamtec **RPLidar A1M8** | 72-ray (sim) / 360° 2D-3D scan | Maps dark tunnel walls, timber supports, and rockfalls for real-time SLAM navigation |
| **RGB-D Depth Camera** | **Intel RealSense D435i** | Forward depth frustum + heatmap | Measures floor drop-offs, flooded mine pit edges, and boulder clearance heights |
| **mmWave Human Radar** | **TI IWR1443 (60 GHz)** | Distance lock + HR (bpm) & RR (rpm) | Penetrates coal dust and collapsed rubble to detect trapped survivors via micro-Doppler chest motion |
| **Nose Gimbal Camera** | Optical RGB + **Ironbow IR Thermal** | Live video + timestamped HUD | Dual-mode nose gimbal with LED headlights; Ironbow palette highlights body heat in zero-visibility smoke |
| **Multi-Gas Hazard Array** | Electrochemical / Catalytic Sensors | $\text{CH}_4$ (% LEL), $\text{CO}$ (ppm), $\text{H}_2\text{S}$ (ppm), $\text{O}_2$ (%) | Logs explosive methane pockets, toxic carbon monoxide, and oxygen depletion prior to human entry |
| **Ultrasonic Proximity** | **4× HC-SR04** (Front/Rear/Left/Right) | Distance (m) + `< 1.5 m` warning vignette | Short-range omnidirectional collision avoidance inside tight mine shafts (`< 1.2 m` alert) |

---

## 🚀 Thrust, Lift & Tunnel Clearance Calculations

To maintain agile flight control, hover recovery, and payload margin in turbulent mine drafts, Astra Quad targets a **minimum 2:1 Thrust-to-Weight Ratio (TWR)**.

### Hexacopter Propulsion Matrix (6× Motors)

| Motor & Prop Config (×6) | Max Thrust / Motor | Total Max Thrust | Safe Max AUW (2:1 TWR) | TWR @ 6.0 kg | TWR @ 7.0 kg | Peak Total Current |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **2306 1700KV** (5" 3-blade, 4S) | `1.35 kgf` | `8.10 kgf` | **4.05 kg** | `1.35` *(Unsafe)* | `1.16` *(Cannot fly)* | ~192 A |
| **2807 1700KV** (6" 3-blade, 4S) | `2.00 kgf` | `12.00 kgf` | **6.00 kg** | `2.00` *(At limit)* | `1.71` *(Marginal)* | ~252 A |
| **2809 1250KV** (7" 3-blade, 6S) | `2.50 kgf` | `15.00 kgf` | **7.50 kg** | `2.50` *(Safe)* | `2.14` *(Safe)* | ~270 A |
| **3115 900KV** (9" folding, 6S) | `3.60 kgf` | `21.60 kgf` | **10.80 kg** | `3.60` *(Strong)* | `3.09` *(Strong)* | ~312 A |

> [!TIP]
> For a full sensor-equipped **6–7 kg All-Up Weight (AUW)** build, the **2809 1250KV (7", 6S)** or **3115 900KV (9" folding, 6S)** propulsion setups are strongly recommended to preserve a $\ge 2.14$ TWR safety margin.

### Arm Radius & Safe Mine Tunnel Clearances

| Propeller Diameter | Min Arm Radius (Center → Motor) | Motor-to-Motor Diameter | Tip-to-Tip Wingspan | Min Safe Tunnel Width |
| :--- | :---: | :---: | :---: | :---: |
| **5" (`127.0 mm`)** | `198.5 mm` | `397.0 mm` | `52.4 cm` | **1.12 m** |
| **6" (`152.4 mm`)** | `211.2 mm` | `422.4 mm` | `57.5 cm` | **1.17 m** |
| **7" (`177.8 mm`)** | `223.9 mm` | `447.8 mm` | `62.6 cm` | **1.23 m** |
| **9" (`228.6 mm`)** | `253.6 mm` | `507.2 mm` | `73.6 cm` | **1.34 m** |

---

## ⚙️ Servo Torque & Hard-Stop Engineering

The worst-case static and dynamic torque on each **Femur** servo occurs during the **Tripod Gait** (only 3 legs supporting the full vehicle weight simultaneously) with a dynamic shock multiplier ($SF \approx 1.5$):

$$\tau_{\text{femur}} = \left(\frac{W_{\text{AUW}}}{N_{\text{support}}}\right) \times L_{\text{eff}} \times SF$$

| Build Class | All-Up Weight ($W_{\text{AUW}}$) | Effective Lever Arm ($L_{\text{eff}}$) | Tripod Dynamic Load ($N=3, SF=1.5$) | Recommended Servo Rating | Wave Gait Alternative ($N=5$) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Standard Prototype** | `3.2 kg` | `10 cm` | **`16.0 kg·cm`** | **25–35 kg·cm** Metal-Gear Digital | `9.6 kg·cm` |
| **Heavy-Lift Rescue** | `6.0 – 7.0 kg` | `15 cm` | **`45.0 – 52.5 kg·cm`** | **70–80 kg·cm** Brushless/High-Voltage Digital | **45–50 kg·cm** servos viable |

> [!IMPORTANT]
> **Mechanical $0^\circ$ Thrust Hard-Stop Hinge:** In **Transform & Fly** mode, each femur rotates upward until its structural shoulder contacts a CNC/reinforced **mechanical hard-stop at $0^\circ$ horizontal**. All upward rotor lift and high-frequency flight vibrations transfer directly into the central 6061 aluminum space-frame—**zero flight thrust loads pass through the servo gearboxes**, preventing stripped gears mid-flight.

---

## 🧾 Bill of Materials (BOM)

*Estimated costs reflect typical single-unit prototyping prices in USD and vary by servo torque tier and sensor sourcing.*

| Subsystem | Qty | Component / Specification | Est. Unit Cost | Est. Subtotal |
| :--- | :---: | :--- | :---: | :---: |
| **Compute** | 1 | Raspberry Pi 4B (4 GB / 8 GB) + MicroSD + Cooling | \$65 | \$65 |
| **Flight Control** | 1 | STM32 F405 Flight Controller (Betaflight / INAV) | \$45 | \$45 |
| **PWM Drivers** | 2 | PCA9685 16-Channel 12-bit I2C Servo Driver | \$8 | \$16 |
| **Leg Actuators** | 18 | High-Torque Metal-Gear Digital Servos (`25–80 kg·cm`) | \$18–\$45 | \$324–\$810 |
| **Propulsion** | 6 | Brushless Outrunner Motors (`2807`–`3115 KV`) | \$28 | \$168 |
| **ESCs** | 6 | 35A–45A BLHeli_32 4S–6S ESCs | \$20 | \$120 |
| **Propellers** | 6 sets | Folding Carbon-Nylon Propellers (3 CW, 3 CCW) | \$14 | \$84 |
| **Omni-Wheels** | 6 | Motorized Omni-Wheels with Lateral Rollers + Hubs | \$22 | \$132 |
| **RGB-D Camera** | 1 | Intel RealSense D435i Depth Camera | \$290 | \$290 |
| **LiDAR** | 1 | Slamtec RPLidar A1M8 360° Laser Scanner | \$99 | \$99 |
| **mmWave Radar** | 1 | TI IWR1443 / 60 GHz Human Presence Radar Module | \$140 | \$140 |
| **Thermal + RGB** | 1 | Nose Gimbal Optical Camera + IR Thermal Module + LEDs | \$110 | \$110 |
| **Gas + Ultrasonic** | 1 + 4 | Multi-Gas Array ($\text{CH}_4/\text{CO}/\text{H}_2\text{S}/\text{O}_2$) + 4× HC-SR04 | \$85 | \$85 |
| **Telemetry** | 2 | Ebyte E22 LoRa Transceiver Modules (Robot + GCS) | \$18 | \$36 |
| **Power** | 1 + 2 | 4S 4500 mAh / 6S 6000–8000 mAh LiPo + 2× 200W 20A Buck | \$110 | \$110 |
| **Frame & Hardware** | 1 lot | 6061 Aluminum / PETG-CF Frame (~850 g), 18× 695ZZ Bearings, M3 Kit | \$95 | \$95 |
| **Total Estimated Build** | — | **Complete Tri-Mode Prototype (depending on servo/sensor tier)** | — | **\$1,819 – \$2,305** |

---

## 📁 Project Directory Structure

The repository currently hosts the complete interactive Three.js 3D Digital Twin and engineering documentation, alongside the target companion software & hardware directory structure for physical Raspberry Pi deployment:

```text
Tri-Mode-Morphing-Robot/
├── index.html                  # ✅ Live Three.js 3D Simulation & Sensor HUD (1,351 lines)
├── README.md                   # ✅ Project documentation, engineering specs & BOM
├── LICENSE                     # ✅ MIT License (Copyright 2024-2026 Karthik L)
├── .gitignore                  # ✅ Workspace ignore rules
│
├── docs/                       # 📸 Documentation assets & screenshots (planned)
│   └── images/
│       ├── crawl-mode.png
│       ├── roll-mode.png
│       ├── fly-mode.png
│       ├── sensor-hud.png
│       └── auto-mission.gif
│
└── companion_stack/            # 🍓 Target Raspberry Pi 4B & STM32 codebase layout (planned)
    ├── requirements.txt        # Python dependencies (PCA9685, RealSense, RPLidar, etc.)
    ├── config/
    │   ├── kinematics.yaml     # Leg link lengths, sector clamps (±15°), hard-stop angles
    │   └── sensors.yaml        # I2C addresses, UART ports, gas alarm thresholds
    ├── src/
    │   ├── main.py             # Top-level autonomy loop & tri-mode state machine
    │   ├── kinematics/
    │   │   ├── ik_solver.py    # 18-DOF analytical IK + 3-axis attitude stabilizer
    │   │   └── gaits.py        # Tripod, Ripple & Wave gait phase generators
    │   ├── drivers/
    │   │   ├── pca9685_bus.py  # Dual PCA9685 I2C servo & omni-wheel controller
    │   │   ├── stm32_bridge.py # MAVLink/MSP bridge to STM32 F405 flight controller
    │   │   └── lora_link.py    # Ebyte E22 LoRa packet telemetry & command parser
    │   └── perception/
    │       ├── lidar_slam.py   # RPLidar A1M8 360° scan & occupancy grid
    │       ├── realsense.py    # Intel RealSense D435i depth obstacle detector
    │       ├── mmwave_radar.py # 60 GHz IWR1443 micro-Doppler vital signs extractor
    │       └── gas_array.py    # CH4, CO, H2S, O2 hazard monitor
    └── firmware/
        └── stm32_f405/         # Betaflight / INAV hexacopter mixer & DShot600 profile
```

---

## 🍓 Installation & Setup Guide (Raspberry Pi)

Follow these steps to configure a **Raspberry Pi 4B** running **Raspberry Pi OS (64-bit / Bookworm or Bullseye)** as the onboard companion computer:

### 1. Enable Hardware Interfaces
```bash
sudo raspi-config
```
Navigate to **Interface Options** and enable:
- **I2C** (for `2× PCA9685` servo drivers & gas ADC)
- **Serial Port / UART** (disable login shell over serial; enable serial hardware for `STM32 F405`, `IWR1443`, and `Ebyte E22 LoRa`)
- **SPI** (optional auxiliary expansion)

Verify both PCA9685 boards appear on the I2C bus (`0x40` and `0x41`):
```bash
sudo apt update && sudo apt install -y i2c-tools python3-pip python3-venv git
i2cdetect -y 1
```

### 2. Clone Repository & Create Python Environment
```bash
git clone https://github.com/lkarthik159/Tri-Mode-Morphing-Robot.git
cd Tri-Mode-Morphing-Robot

python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
```

### 3. Install Core Robotics & Sensor Libraries
```bash
# I2C & PCA9685 PWM control
pip install smbus2 adafruit-circuitpython-pca9685

# Sensor & Telemetry stack
pip install numpy pyserial pymavlink rplidar-roboticia opencv-python

# Intel RealSense D435i SDK (if using prebuilt wheel / librealsense2)
pip install pyrealsense2
```

### 4. Bench Safety Checklist Before First Power-On
1. **Remove all 6 folding propellers** prior to bench testing ESCs or STM32 F405 motor direction.
2. Confirm the **6V–7.4V servo buck rail** is isolated from the Pi 5V rail and shares a common ground.
3. Verify each femur stops cleanly against its **0° mechanical hard-stop** before arming the flight controller.

---

## 🌐 How to Run the 3D Simulation

### Option A — Instant Live Web Demo (Recommended)
Open the deployed GitHub Pages simulation directly in any modern WebGL-enabled browser (Chrome, Edge, Firefox, Safari):

👉 **[https://lkarthik159.github.io/Tri-Mode-Morphing-Robot-3D-Simulation-/](https://lkarthik159.github.io/Tri-Mode-Morphing-Robot-3D-Simulation-/)**

### Option B — Run Locally
Because [`index.html`](index.html) is a self-contained Three.js application, you can run it locally in seconds with zero build step:

```bash
git clone https://github.com/lkarthik159/Tri-Mode-Morphing-Robot.git
cd Tri-Mode-Morphing-Robot

# Python 3 built-in HTTP server
python3 -m http.server 8080
```
Then open **`http://localhost:8080`** in your browser *(or use `npx serve .` / VS Code Live Server)*.

---

## 🎮 Controls Reference

### Keyboard & Mouse Controls
| Input | Action | Applicable Mode(s) |
| :--- | :--- | :--- |
| `1` / `2` / `3` | Morph between **Crawl**, **Lock & Roll**, and **Transform & Fly** | All Modes |
| `W` `A` `S` `D` or `↑` `←` `↓` `→` | Move forward/backward & strafe left/right | All Modes |
| `Q` / `E` | Rotate heading (Yaw) left / right | All Modes |
| `Space` / `Shift` | Ascend / Descend altitude | Transform & Fly |
| `Mouse Drag` / `Scroll` | Orbit 3D camera & zoom (`OrbitControls`) | All Modes |

### Interactive HUD & Simulation Panels
| UI Control | Location | Function |
| :--- | :--- | :--- |
| **▶ Auto Mission** | Top Bar | Runs autonomous 4-phase rescue: Roll along rails → Crawl over coal rubble → Lock survivor → Fly over flooded pit |
| **Env: Coal Mine / CAD Lab** | Top Bar | Toggles between enclosed underground coal mine and clean CAD engineering grid |
| **Gait (`Tripod` / `Ripple` / `Wave`)** | Left Panel | Switches live hexapod gait timing pattern |
| **Speed & Height Sliders** | Left Panel | Adjusts locomotion speed (`0.4x – 2.2x`) and body clearance (`0.55 m – 1.15 m`) |
| **3-Axis Attitude (`Pitch`/`Roll`/`Yaw` + `Level`)** | Left Panel | Independently tilts chassis while keeping feet planted via 18-DOF IK |
| **Visual Overlays (`LiDAR`/`Depth`/`Gas`/`Dust`)** | Left Panel | Toggles 3D laser rays, depth frustum, gas clouds, and 480-particle coal dust |
| **CAD Explode & X-Ray Shell** | Left Panel | Explodes upper shell/LiDAR assembly (`0–100%`) or turns chassis translucent for internal inspection |
| **Nose Gimbal (`RGB` / `IR Thermal`)** | Right Panel | Switches live offscreen nose camera between LED-lit optical vision and Ironbow thermal heatmap |

---

## 📸 Screenshots & Demo

> [!NOTE]
> Add captured screenshots and recordings from the live 3D simulation into `docs/images/` to populate the gallery below.

| **1. Crawl Mode (18-DOF IK)** | **2. Lock & Roll (6-Wheel Omni)** |
| :---: | :---: |
| ![Crawl Mode over Coal Rubble](docs/images/crawl-mode.png)<br>*Tripod/Ripple/Wave gait navigating uneven coal rubble* | ![Lock and Roll on Mine Rails](docs/images/roll-mode.png)<br>*Low-CG stance rolling along underground haulage tracks* |
| **3. Transform & Fly (Hexacopter)** | **4. Live Rescue Sensor HUD** |
| ![Hexacopter Flight Over Flooded Pit](docs/images/fly-mode.png)<br>*Femurs locked at 0° hard-stops, 6 folding props deployed* | ![Multi-Sensor Telemetry HUD](docs/images/sensor-hud.png)<br>*360° LiDAR SLAM, Ironbow IR Thermal, Depth & mmWave vitals* |

<div align="center">

**Autonomous 4-Phase Rescue Mission Demo**

![Auto Mission Walkthrough](docs/images/auto-mission.gif)

</div>

---

## ⚙️ CI/CD & Quality Workflows

<p>
  <a href="https://lkarthik159.github.io/Tri-Mode-Morphing-Robot-3D-Simulation-/"><img src="https://img.shields.io/badge/Deploy-GitHub%20Pages-22c55e?style=flat-square&logo=githubactions&logoColor=white" alt="GitHub Pages Deploy"></a>
  <img src="https://img.shields.io/badge/Simulation-Three.js%20WebGL%20Validated-38bdf8?style=flat-square&logo=webgl&logoColor=white" alt="WebGL Validated">
  <img src="https://img.shields.io/badge/Python-PEP8%20%2F%20Flake8%20Ready-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python Lint">
  <img src="https://img.shields.io/badge/Firmware-STM32%20F405%20INAV%2FBetaflight-f59e0b?style=flat-square&logo=stmicroelectronics&logoColor=white" alt="STM32 Firmware">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-blue?style=flat-square" alt="MIT License"></a>
</p>

- **Static Simulation Hosting:** [`index.html`](index.html) deploys cleanly via **GitHub Pages** with zero external build pipeline required.
- **Recommended Repo Checks:** HTML5 validation, JavaScript syntax checks (`node --check`), and Python linting (`flake8` / `black`) when adding companion stack modules.

---

## 🤝 Contributing

Contributions to both the **3D WebGL Simulation** and the **Raspberry Pi / STM32 Hardware Stack** are warmly welcomed!

1. **Fork** the repository (`lkarthik159/Tri-Mode-Morphing-Robot`).
2. **Create a feature branch:**
   ```bash
   git checkout -b feature/your-feature-name
   ```
3. **Test thoroughly:**
   - For simulation changes: verify `60 FPS` rendering, all 3 locomotion transitions (`1`/`2`/`3`), `Auto Mission`, and responsive HUD behavior.
   - For kinematics/hardware PRs: document servo torque margins and verify sector clamping prevents leg intersections.
4. **Commit & open a Pull Request** with clear descriptions and screenshots/logs.

---

## 📄 License

This project is licensed under the **MIT License** — see the [`LICENSE`](LICENSE) file for full details.

```text
Copyright (c) 2024-2026 Karthik L
```

---

## 🙏 Credits & Acknowledgments

- **Creator & Lead Engineer:** [Karthik L (`@lkarthik159`)](https://github.com/lkarthik159)
- **3D Rendering & Physics Visualization:** [Three.js](https://threejs.org/) (`r128`) & `OrbitControls`
- **Flight & Robotics Ecosystems:** [Betaflight](https://betaflight.com/) / [INAV](https://github.com/iNavFlight/inav), [Intel RealSense SDK](https://github.com/IntelRealSense/librealsense), [Slamtec RPLidar](https://www.slamtec.com/), [TI mmWave Radar](https://www.ti.com/sensors/mmwave-radar/overview.html), and [Adafruit CircuitPython](https://circuitpython.org/)
- **Inspiration:** Built for next-generation subterranean search-and-rescue teams operating in high-risk coal mines and collapsed structures.
