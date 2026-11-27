/**
 * config.h — Astra Quad Tri-Mode Morphing Robot
 * Hardware pin definitions, servo limits, PCA9685 addresses, timing.
 */
#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

// ─── I2C ────────────────────────────────────────────────────────────────────
#define I2C_SDA_PIN          21
#define I2C_SCL_PIN          22
#define I2C_FREQ             400000UL   // 400 kHz Fast-mode

// ─── PCA9685 ────────────────────────────────────────────────────────────────
#define PCA_ADDR_RIGHT       0x40       // Board 0: FR, MR, RR legs + right wheels
#define PCA_ADDR_LEFT        0x41       // Board 1: FL, ML, RL legs + left wheels
#define PCA_FREQ_HZ          50         // Standard servo PWM frequency
#define PCA_OSC_FREQ         25000000UL // Internal oscillator

// ─── Servo PWM limits (microseconds) ───────────────────────────────────────
#define SERVO_PULSE_MIN_US   500
#define SERVO_PULSE_MAX_US   2500
#define SERVO_ANGLE_MIN      0.0f
#define SERVO_ANGLE_MAX      180.0f

// Per-joint clamping (degrees)
#define COXA_MIN_DEG         0.0f
#define COXA_MAX_DEG         180.0f
#define FEMUR_MIN_DEG        10.0f
#define FEMUR_MAX_DEG        170.0f
#define TIBIA_MIN_DEG        10.0f
#define TIBIA_MAX_DEG        170.0f

// Home angles (degrees) — standing neutral
#define COXA_HOME_DEG        90.0f
#define FEMUR_HOME_DEG       45.0f
#define TIBIA_HOME_DEG       90.0f

// ─── Leg geometry (mm) ─────────────────────────────────────────────────────
#define COXA_LENGTH_MM       52.0f
#define FEMUR_LENGTH_MM      115.0f
#define TIBIA_LENGTH_MM      148.0f
#define MOUNT_RADIUS_MM      92.0f

// ─── Leg count & DOF ───────────────────────────────────────────────────────
#define NUM_LEGS             6
#define DOF_PER_LEG          3
#define NUM_SERVOS           (NUM_LEGS * DOF_PER_LEG)  // 18
#define NUM_WHEELS           6

// Leg indices: FR=0, MR=1, RR=2, FL=3, ML=4, RL=5
enum LegIndex : uint8_t {
    LEG_FR = 0, LEG_MR = 1, LEG_RR = 2,
    LEG_FL = 3, LEG_ML = 4, LEG_RL = 5
};

// ─── HC-SR04 Ultrasonic GPIOs ──────────────────────────────────────────────
#define US_FRONT_TRIG        13
#define US_FRONT_ECHO        12
#define US_REAR_TRIG         14
#define US_REAR_ECHO         27
#define US_LEFT_TRIG         26
#define US_LEFT_ECHO         25
#define US_RIGHT_TRIG        33
#define US_RIGHT_ECHO        32

// ─── ADC pins ──────────────────────────────────────────────────────────────
#define BATT_ADC_PIN         34        // Voltage divider: 4:1 ratio
#define GAS_CH4_ADC_PIN      35
#define GAS_CO_ADC_PIN       36        // VP

// Battery voltage divider ratio (R1=30k, R2=10k → factor = 4.0)
#define BATT_DIVIDER_RATIO   4.0f
#define ADC_VREF_MV          3300.0f
#define ADC_RESOLUTION       4095.0f

// ─── LoRa (Ebyte E22, UART2) ──────────────────────────────────────────────
#define LORA_RX_PIN          16
#define LORA_TX_PIN          17
#define LORA_BAUD            9600

// ─── Serial (USB to RPi 5) ────────────────────────────────────────────────
#define RPI_SERIAL           Serial
#define RPI_BAUD             115200

// ─── Timing ────────────────────────────────────────────────────────────────
#define SENSOR_SEND_INTERVAL_MS   50   // 20 Hz telemetry
#define HEARTBEAT_TIMEOUT_MS      2000 // Emergency stop if no HB
#define US_POLL_INTERVAL_MS       25   // Stagger ultrasonic reads
#define ADC_POLL_INTERVAL_MS      100
#define WHEEL_RAMP_STEP           20   // Max Δ speed per update cycle (‰)
#define WHEEL_UPDATE_INTERVAL_MS  20

// ─── Operating modes ──────────────────────────────────────────────────────
enum OpMode : uint8_t {
    MODE_CRAWL = 0,
    MODE_ROLL  = 1,
    MODE_FLY   = 2
};

#endif // CONFIG_H
