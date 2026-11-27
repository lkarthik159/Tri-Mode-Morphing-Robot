# PCB Designs (`KiCad`)

> **Placeholder Directory:** This directory will contain the KiCad schematic (`.kicad_sch`), PCB layout (`.kicad_pcb`), project files (`.kicad_pro`), Gerber fabrication outputs, and Bill of Materials (BOM) for the Tri-Mode Morphing Robot's custom electronics.

## Planned Boards

### 1. Power Distribution Board (PDB)
- **Purpose:** Safely distributes battery power across high-current actuators (leg servos and drive motors) and regulated low-voltage rails (`5V`, `3.3V`) for compute and sensors.
- **Key Features (Planned):** Battery voltage/current sensing, reverse-polarity and overcurrent protection (fuses/MOSFETs), buck converters for logic rails, and XT60/XT30 power connectors.

### 2. Servo Driver Breakout
- **Purpose:** Provides clean signal routing, dedicated power buses, and PWM/serial bus distribution (e.g., PCA9685 or UART/RS-485 bus servo headers) for the 18+ leg and morphing joints.
- **Key Features (Planned):** Grouped 3-pin or serial-bus headers per leg, bulk decoupling capacitors to handle transient stall currents, and isolated logic-level signaling.

### 3. Sensor Interface Board
- **Purpose:** Aggregates connections from onboard perception and navigation sensors into a unified interface toward the main flight/robot controller.
- **Key Features (Planned):** Breakout headers and level shifting for IMU (`I2C`/`SPI`), LiDAR (`UART`/USB), ultrasonic/ToF rangefinders, wheel encoders, and status LEDs.
