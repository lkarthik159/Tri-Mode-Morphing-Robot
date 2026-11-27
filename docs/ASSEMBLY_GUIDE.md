# Step-by-Step Assembly Guide — Astra Quad

Follow this build sequence to fabricate, wire, calibrate, and validate a physical **Astra Quad** Tri-Mode Morphing Robot.

> [!CAUTION]
> **Mandatory Bench Safety Rule:** Keep all **6 folding propeller blades removed** from the brushless motors during every power-on test, ESC calibration, and software dry run until Section 8 flight-direction verification is complete.

---

## 1. Tools & Consumables Required

- **Mechanical Tools:** Precision hex drivers (`1.5 mm`, `2.0 mm`, `2.5 mm`), M3 stainless socket-head screw kit (`M3×8` to `M3×25`), M3 nylon-insert locknuts, Loctite 243 (blue threadlocker), digital calipers, bearing press / vise, needle-nose pliers.
- **Electrical & Soldering:** Temperature-controlled soldering iron (`60W+` with chisel tip for 10–12 AWG XT90 joints), `63/37` rosin-core solder, flux pen, heat-shrink tubing (`2–12 mm`), wire strippers (`12–28 AWG`), digital multimeter, inline XT60/XT90 smoke-stopper.
- **Bench & Programming:** Current-limited DC bench supply (`12–24 V`, `3 A` limit), micro-HDMI cable + monitor (or SSH workstation), USB-C data cables for flashing the STM32 F405 and ESP32.

---

## 2. 3D Printing & Frame Preparation

1. **Print Structural Parts:**
   - Material: **PETG-CF** (carbon-fiber PETG) or **PA12-CF** (nylon-CF) for stiffness and heat resistance near ESCs/motors.
   - Slicer Settings: `0.20 mm` layer height, `4–5` perimeters, `45–60%` gyroid infill. Override to **`100%` infill** on the femur $0^\circ$ hard-stop shoulder bosses, coxa clevises, and distal motor mounts.
2. **CNC Space-Frame Decks (Heavy-Lift 6S Builds):**
   - Cut upper and lower hex-star central plates from `2.5 mm` **6061-T6 aluminum** or `3.0 mm` carbon fiber so center-to-motor arm radius meets $\ge 223.9\text{ mm}$ for 7" props (`>= 253.6 mm` for 9" props).
3. **Press Radial Bearings:**
   - Press **18× `695ZZ` (`5×13×4 mm`) flanged/radial bearings** into the lower coxa pivot bores and knee hinge clevises until flush. Check smooth, zero-play rotation with an M5 shoulder bolt.
4. **Dry-Fit $0^\circ$ Hard-Stops:**
   - Assemble one test femur onto its coxa hinge and confirm that rotating upward to $90^\circ$ (`0°` horizontal) contacts the structural hard-stop shoulder cleanly across the full face without binding.

---

## 3. Servo Installation & Calibration

Never fasten servo horns before electronically centering every servo to `90.0°`:

1. **Pre-Center All 18 Leg Servos:**
   - Connect PCA9685 `#0` (`0x40`) and `#1` (`0x41`) to the Raspberry Pi 4B I2C bus and power the servo rail at `6.0 V` via Buck #2 (with bench current limit set to `3 A`).
   - Run `ServoController.center_all()` (`src/raspberry_pi/modules/servo_controller.py`) to command `1500 µs` (`90.0°`) on all 18 channels.
2. **Mount Coxa Servos (`0..5`):**
   - Install the 6 coxa servos into the perimeter chassis bays (`FL, ML, RL` → `0x40`; `FR, MR, RR` → `0x41`) with horns aligned perpendicular to each leg's radial axis.
3. **Mount Femur & Tibia Servos:**
   - Attach femur horns so **`90.0°` seats the femur horizontal against the $0^\circ$ mechanical thrust hard-stop**.
   - Attach tibia horns so **`110.0°`** matches the neutral Crawl stance (`145.0°` tucked skid for Fly, `165.0°` vertical axle for Roll).
4. **Trim Calibration & Sector Clamping:**
   - Fine-tune per-servo trim offsets and persist them via `ServoController.save_calibration()`.
   - Run a gentle range-of-motion sweep and confirm radial sector clamping (`±15°` around coxa home in Crawl) prevents adjacent legs from colliding.
5. **Install Hard-Stop Limit Switch:**
   - Mount the hall/micro-limit switch (`HARDSTOP_SWITCH_PIN`, `BCM 26`) on the reference femur shoulder and verify continuity only when the femur is fully seated at $0^\circ$.

---

## 4. Motor & Omni-Wheel Mounting

1. **Mount Brushless Flight Motors (×6):**
   - Bolt the `2809 1250KV` (or `2807`/`3115`) motors onto the distal femur brackets with M3 screws and blue Loctite. Visually inspect beneath the stator to guarantee screw tips do not touch copper windings.
2. **Assign CW / CCW Positions:**
   - Install **CW** motors on `FL, RL, MR` and **CCW** motors on `ML, FR, RR`. Route 3-phase motor wires through braided abrasion sleeving along the femur channel to the **35A–45A BLHeli_32 ESCs** mounted on the inner space-frame.
3. **Mount Motorized Omni-Wheels (×6):**
   - Secure the 6 omni-wheel drives to the lower tibia axle hubs (`FL, ML, RL` → `PCA0 Ch 9–11`; `FR, MR, RR` → `PCA1 Ch 9–11`). Verify lateral free-spinning rollers clear the tibia skid tip at `165°` Roll posture.
4. **Hold Propellers:** Leave all 6 folding propeller blades uninstalled until Section 8.

---

## 5. Wiring Guide

1. **High-Current Power Bus:**
   - Solder the `XT90-S` anti-spark battery lead, `INA226` current shunt (`0x44`), and 6 ESC `VBAT`/`GND` pads to the main PDB. Solder a `1000 µF 35V` low-ESR capacitor across each ESC's power pads.
2. **Regulated Rails & Star Ground:**
   - Connect Buck #1 (`5.05 V`) to the Raspberry Pi 4B (`5 V` header + `5 A` fuse), STM32 F405, ESP32, and powered USB sensor hub.
   - Connect Buck #2 (`6.0–7.4 V`) solely to the `V+` screw terminals of PCA9685 `#0` and `#1`.
   - Tie all logic, sensor, and actuator grounds to the single PDB star ground point to avoid ground loops.
3. **Signal Harness:**
   - **I2C Bus 1 (`BCM 2/3`):** Daisy-chain `SDA/SCL` to `0x40`, `0x41`, `0x44` (INA226), and `0x48` (ADS1115).
   - **UART0 (`BCM 14/15`):** Wire `/dev/ttyAMA0` to STM32 F405 `RX/TX` (cross `TX↔RX`) for 115200 baud MSP v1.
   - **UART2 (`BCM 0/1`):** Wire `/dev/ttyAMA2` to ESP32 `GPIO 16/17`, and ESP32 `GPIO 26/27/32/33/34` to the Ebyte E22 LoRa transceiver.
   - **Ultrasonics & Safety GPIO:** Wire 4× `HC-SR04` pods using `1 kΩ / 2 kΩ` voltage dividers on every `ECHO` line (`5 V → 3.3 V`), plus `ESTOP_INPUT` (`BCM 4`), `LED_HEADLIGHT_PWM` (`BCM 18`), `SURVIVOR_STROBE_PIN` (`BCM 23`), `STATUS_BUZZER_PIN` (`BCM 24`), and `HEARTBEAT_LED_PIN` (`BCM 25`).

---

## 6. Sensor Mounting

1. **Top Deck LiDAR Turret:** Mount the **RPLidar A1M8** on `45 mm` aluminum standoffs so the laser plane clears the folded propellers and GPS/LoRa antennas across a full `360°` sweep.
2. **Forward Perception Bay:** Bolt the **Intel RealSense D435i** tilted $10^\circ$ downward (optimizes pit drop-off detection at `> 1.45 m`), and mount the **TI IWR1443 60 GHz mmWave radar** behind a thin plastic/fiberglass RF window (no carbon fiber in front of the radar patch antennas).
3. **Nose Gimbal:** Assemble the 2-DOF pan/tilt bracket (`PCA1 Ch 12/13`), install the **RGB + IR Thermal** camera pair, and connect the `BCM 18` LED headlight ring.
4. **Perimeter & Gas Duct:** Mount the 4× `HC-SR04` pods on Front/Rear/Left/Right bumpers and place the **Multi-Gas Array** in a ventilated side duct with a hydrophobic dust membrane.

---

## 7. Power System Assembly & Smoke Test

1. **Pre-Tune Buck Converters:** Power both bucks disconnected from loads; set Buck #1 to **`5.05 V`** and Buck #2 to **`6.00 V`** (or **`7.40 V`** for HV servos) using a multimeter.
2. **Short-Circuit Check:** Measure resistance across the `XT90-S` input (`> 1 kΩ` after capacitor charge).
3. **Smoke-Stopper Power-Up:** Connect a `3 A` current-limited supply through a smoke-stopper. Confirm status LEDs on the Pi, STM32, ESP32, and both PCA9685 boards light cleanly with zero warm components.
4. **Bus Discovery:** SSH into the Pi and run `i2cdetect -y 1` to verify `0x40`, `0x41`, `0x44`, and `0x48` ACK.

---

## 8. Software Installation & Verification

1. **Flash Co-Processor Firmware:**
   - Compile and flash [`src/firmware/stm32_flight/flight_controller.cpp`](../src/firmware/stm32_flight/flight_controller.cpp) to the **STM32F405**; verify 500 Hz IMU (`0x68`) and BMP280 (`0x76`) calibration completes while stationary.
   - Flash [`src/firmware/esp32_comm/telemetry.cpp`](../src/firmware/esp32_comm/telemetry.cpp) to the **ESP32**; join WiFi `AstraQuad-Rescue-AP` (`astraquad2026`) and verify `http://192.168.4.1/api/telemetry` responds.
2. **Install Raspberry Pi Companion Stack:**
   ```bash
   git clone https://github.com/lkarthik159/Tri-Mode-Morphing-Robot.git
   cd Tri-Mode-Morphing-Robot
   python3 -m venv .venv && source .venv/bin/activate
   pip install --upgrade pip && pip install -r src/raspberry_pi/requirements.txt
   ```
3. **Run Unit Tests & Dry-Run Simulation:**
   ```bash
   pytest tests/ -v
   python src/raspberry_pi/main.py --simulate --duration 10 --mode CRAWL
   ```
4. **Tethered Bench Validation (Props OFF):**
   - Run `python src/raspberry_pi/main.py --mode FLY --duration 5` with **propellers removed**.
   - Confirm coxa joints spread to `60°/90°/120°`, femurs lock against the $0^\circ$ hard-stops (`BCM 26` active), and motors spin in the configured CW/CCW directions (`FL:CW, ML:CCW, RL:CW, FR:CCW, MR:CW, RR:CCW`). Reverse any two motor phase wires or flip direction in BLHeliSuite32 if needed.
   - Disarm (`ESTOP_INPUT` test), power down, and mount the 6 folding propellers only prior to outdoor/tethered flight trials.
