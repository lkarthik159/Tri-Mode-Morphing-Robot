# Tri-Mode Morphing Hexapod-to-Hexacopter Rescue Robot

Interactive Three.js 3D simulation and engineering specification for an **18-DOF Tri-Mode Morphing Search-and-Rescue Robot** (Crawl · 6-Wheel Omni-Roll · 6-Rotor Hexacopter Flight) engineered for underground coal mines, collapsed tunnels, and narrow caves.

**🚀 Live Simulation:** [https://lkarthik159.github.io/Tri-Mode-Morphing-Robot/](https://lkarthik159.github.io/Tri-Mode-Morphing-Robot/)

---

## 1. Tri-Mode Locomotion Architecture

| Mode | Mechanism | Use Case |
|:-----|:----------|:---------|
| **[1] Crawl** (18-DOF IK) | Radial-sector-clamped (±15°) analytical Inverse Kinematics · Tripod / Ripple / Wave gaits · 3-axis attitude (Pitch, Roll, Yaw) · zero leg crossing | Rocky rubble, uneven mine floors |
| **[2] Lock & Roll** (6-Wheel Omni) | Six legs lock into low-CG stance · six motorized omni-wheels drive omnidirectionally | Flat haulage floors, rail corridors — max battery endurance |
| **[3] Transform & Fly** (Hexacopter) | Coxa joints spread to 60° star · femurs level against thrust hard-stops · tibia claws tuck as landing skids · 6 folding propellers unfold & spin | Flooded pits, vertical shafts, collapsed zones |

## 2. Live Underground Rescue Sensor Suite

| Sensor | Function |
|:-------|:---------|
| **360° 2D/3D LiDAR Turret** | 72-ray real-time laser sweep driving a live 2D SLAM radar mini-map |
| **RGB-D Depth Sensor** | Forward 3D frustum visualization and real-time depth heatmap |
| **Nose Gimbal RGB + Ironbow IR Thermal Camera** | Switchable optical camera with LED headlights and false-color thermal imaging highlighting trapped survivor body heat |
| **60 GHz mmWave Human Radar** | Through-rubble human presence detection with distance lock, 3D beacon, and simulated micro-Doppler ECG/respiration telemetry |
| **4× Ultrasonic Pods** | Proximity collision alerts (< 1.2 m) on four sides |
| **Multi-Gas Hazard Array** | Live CH₄ (% LEL), CO (ppm), H₂S (ppm), and O₂ (%) monitoring |

## 3. Propulsion, Clearance & Torque Calculations

### Thrust & 6–7 kg Lift Capability (Minimum 2:1 Thrust-to-Weight Ratio)
| Motor & Prop Config (×6 Motors) | Max Thrust / Motor | Total Max Thrust | Safe Max AUW (2:1 TWR) | TWR @ 6 kg | TWR @ 7 kg | Peak Current |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **2306 1700KV** (5" 3-blade, 4S) | 1.35 kgf | 8.10 kgf | **4.05 kg** | 1.35 (Unsafe) | 1.16 (Cannot fly) | ~192 A |
| **2807 1700KV** (6" 3-blade, 4S) | 2.00 kgf | 12.00 kgf | **6.00 kg** | 2.00 (At limit) | 1.71 (Marginal) | ~252 A |
| **2809 1250KV** (7" 3-blade, 6S) | 2.50 kgf | 15.00 kgf | **7.50 kg** | 2.50 (Safe) | 2.14 (Safe) | ~270 A |
| **3115 900KV** (9" folding, 6S) | 3.60 kgf | 21.60 kgf | **10.80 kg** | 3.60 (Strong) | 3.09 (Strong) | ~312 A |

### Arm Radius & Safe Tunnel Clearances
| Propeller Size | Min Arm Radius (Center to Motor) | Motor-to-Motor Diameter | Tip-to-Tip Wingspan | Min Safe Tunnel Width |
| :--- | :---: | :---: | :---: | :---: |
| **5" (127.0 mm)** | 198.5 mm | 397.0 mm | 52.4 cm | **1.12 m** |
| **6" (152.4 mm)** | 211.2 mm | 422.4 mm | 57.5 cm | **1.17 m** |
| **7" (177.8 mm)** | 223.9 mm | 447.8 mm | 62.6 cm | **1.23 m** |
| **9" (228.6 mm)** | 253.6 mm | 507.2 mm | 73.6 cm | **1.34 m** |

### Servo Torque & Mechanical Hard-Stop Protection
* **3.2 kg Standard Prototype (`L = 10 cm`):** `16.0 kg·cm` dynamic Tripod load → requires `25–35 kg·cm` metal-gear digital servos.
* **6.0–7.0 kg Heavy-Lift Build (`L = 15 cm`):** `45.0–52.5 kg·cm` dynamic Tripod load → requires `70–80 kg·cm` servos (or `45–50 kg·cm` in 5-leg Wave gait).
* **Thrust Hard-Stop Hinge:** Mechanical hard-stops at `0°` horizontal bypass upward rotor lift directly into the central chassis so flight thrust and vibration never strip the servo gearboxes.

## 4. Bill of Materials (BOM)
* **Chassis & Hardware:** 3D-printed PETG-SF / 6061 aluminum space-frame (~850 g), 18× 695ZZ ball bearings (5×13×4 mm), M3 fastener kit.
* **Actuation & Compute:** 18× high-torque digital metal-gear servos, 2× PCA9685 16-channel I2C PWM drivers, ESP32 / Raspberry Pi companion compute, STM32 F405 flight controller, Ebyte E22 LoRa / NRF24L01+ telemetry.
* **Flight Propulsion & Power:** 6× 2807–3115 brushless outrunner motors, 6× folding carbon propellers (3 CW, 3 CCW), 6× 35A–45A BLHeli_32 ESCs, 2× 200W 20A CC buck converters, 1× 4S 4500 mAh or 6S 6000–8000 mAh Li-Po pack.

## 5. Controls

| Key | Action |
|:----|:-------|
| `1` / `2` / `3` | Switch between Crawl, Lock & Roll, and Transform & Fly modes |
| `W` `A` `S` `D` | Move / Strafe |
| `Q` `E` | Rotate left / right |
| `Space` / `Shift` | Fly up / descend |
| **▶ Auto Mission** | Autonomous demo: rolls → crawls over rubble → locks survivor → flies over flooded pit |
| **Mouse drag** | Orbit camera |

## 6. Improvements Over Original Spec

| Enhancement | Description |
|:------------|:------------|
| **Fixed script URLs** | Original used markdown link syntax `[text](url)` in `<script src>` — browsers silently fail to load those. Fixed to plain URLs. |
| **Mine ceiling** | Added overhead coal slab for enclosed underground atmosphere |
| **Dust particle system** | 480-particle falling coal dust (toggle with the "Dust" overlay button) |
| **Compass HUD** | Top-right rotating compass showing N/S/E/W relative to robot heading |
| **FPS counter** | Top-left real-time performance monitor (green ≥50, yellow ≥30, red <30) |
| **Mission status overlay** | Shows current auto-mission phase name and elapsed timer (T+ mm:ss) |
| **Proximity warning vignette** | Screen-edge red flash when any ultrasonic sensor reads < 1.5 m |
| **Emergency strobe** | Red strobe on robot body activates when mmWave locks onto survivor |
| **Realistic vitals** | Survivor heart rate and respiration now vary sinusoidally within realistic ranges |
| **Hover micro-drift** | Dual-frequency random drift in flight for realistic copter feel |
| **ACES filmic tone mapping** | Richer, more cinematic lighting throughout the scene |
| **Camera timestamp** | Live HH:MM:SS watermark on nose camera feed |
| **Hemisphere fill light** | Subtle blue underlight for underground ambience |
| **Responsive layout** | Side panels hide on screens < 960px for mobile viewing |
| **Favicon** | Robot emoji favicon for browser tab |

## License

MIT
