/**
 * @file flight_controller.cpp
 * @brief STM32 F405 Hexacopter Flight Controller Firmware for Astra Quad
 *        (Arduino STM32duino Framework)
 *
 * Implements 500 Hz IMU sensor fusion (MPU6050/ICM20689), barometer altitude hold,
 * cascaded Roll/Pitch/Yaw PID control, 6-rotor hex-star motor mixing,
 * MSP v1 serial protocol for Raspberry Pi 4B companion comms, auto-land failsafe,
 * and LED flight-state indicators.
 */

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ============================================================================
// Hardware Pin Definitions (STM32F405RGT6)
// ============================================================================
constexpr uint8_t MOTOR_PINS[6] = { PA0, PA1, PA2, PA3, PB0, PB1 }; // TIM2/TIM3 PWM
constexpr uint8_t LED_STATUS_PIN = PC13;
constexpr uint8_t LED_ARM_PIN    = PC14;
constexpr uint8_t IMU_ADDR       = 0x68; // MPU6050 / ICM20689 I2C address
constexpr uint8_t BARO_ADDR      = 0x76; // BMP280 I2C address

// ============================================================================
// Flight Timing, ESC & Safety Constants
// ============================================================================
constexpr uint32_t LOOP_PERIOD_US   = 2000;   // 500 Hz control loop
constexpr uint32_t RC_TIMEOUT_MS    = 600;    // Failsafe trigger after 600 ms link loss
constexpr uint16_t ESC_MIN_US       = 1000;
constexpr uint16_t ESC_IDLE_US      = 1080;
constexpr uint16_t ESC_MAX_US       = 2000;
constexpr float    COMP_ALPHA       = 0.98f;  // Complementary filter gyro weight
constexpr float    RAD_TO_DEG_F     = 57.2957795f;

// ============================================================================
// Data Structures
// ============================================================================
struct PIDAxis {
    float kp, ki, kd;
    float integral;
    float prevError;
    float outLimit;

    float compute(float setpoint, float measured, float dt) {
        float error = setpoint - measured;
        integral = constrain(integral + error * dt, -outLimit * 0.4f, outLimit * 0.4f);
        float derivative = (dt > 0.0f) ? (error - prevError) / dt : 0.0f;
        prevError = error;
        return constrain(kp * error + ki * integral + kd * derivative, -outLimit, outLimit);
    }

    void reset() { integral = 0.0f; prevError = 0.0f; }
};

enum FlightMode : uint8_t { MODE_DISARMED = 0, MODE_STABILIZE, MODE_ALT_HOLD, MODE_FAILSAFE };

struct TelemetryState {
    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;       // degrees
    float gyroX = 0.0f, gyroY = 0.0f, gyroZ = 0.0f;    // deg/s
    float accX = 0.0f, accY = 0.0f, accZ = 1.0f;       // g
    float altitudeM = 0.0f, basePressureHpa = 1013.25f;
    float targetAltM = 0.0f;
    uint16_t rcChannels[8] = {1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000};
    uint16_t motorPwm[6]   = {1000, 1000, 1000, 1000, 1000, 1000};
};

// ============================================================================
// Global Controller State
// ============================================================================
static TelemetryState state;
static FlightMode currentMode = MODE_DISARMED;
static PIDAxis pidRoll  = { 3.2f, 0.08f, 0.14f, 0.0f, 0.0f, 350.0f };
static PIDAxis pidPitch = { 3.2f, 0.08f, 0.14f, 0.0f, 0.0f, 350.0f };
static PIDAxis pidYaw   = { 4.5f, 0.12f, 0.02f, 0.0f, 0.0f, 300.0f };
static PIDAxis pidAlt   = { 45.0f, 8.0f, 22.0f, 0.0f, 0.0f, 220.0f };

static float gyroBias[3] = { 0.0f, 0.0f, 0.0f };
static float failsafeThrottle = 1420.0f;
static uint32_t lastMspRxMs = 0;
static uint32_t lastLoopUs  = 0;

// I2C Sensor Helpers (MPU6050/ICM20689 + BMP280)
static void writeI2CReg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

static void readI2CBytes(uint8_t addr, uint8_t reg, uint8_t len, uint8_t* buf) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom(addr, len);
    for (uint8_t i = 0; i < len && Wire.available(); ++i) buf[i] = Wire.read();
}

static void initSensors() {
    Wire.begin();
    Wire.setClock(400000);
    // Wake IMU, +/-8g accel, +/-500 deg/s gyro; BMP280 normal mode x4 pressure
    writeI2CReg(IMU_ADDR, 0x6B, 0x01);
    writeI2CReg(IMU_ADDR, 0x1B, 0x08);
    writeI2CReg(IMU_ADDR, 0x1C, 0x10);
    writeI2CReg(BARO_ADDR, 0xF4, 0x57);

    // Calibrate stationary gyro bias (200 samples)
    float sum[3] = {0, 0, 0};
    uint8_t raw[14];
    for (int i = 0; i < 200; ++i) {
        readI2CBytes(IMU_ADDR, 0x3B, 14, raw);
        sum[0] += (int16_t)((raw[8]  << 8) | raw[9])  / 65.5f;
        sum[1] += (int16_t)((raw[10] << 8) | raw[11]) / 65.5f;
        sum[2] += (int16_t)((raw[12] << 8) | raw[13]) / 65.5f;
        delay(2);
    }
    for (int i = 0; i < 3; ++i) gyroBias[i] = sum[i] / 200.0f;
}

static void updateIMUAndBaro(float dt) {
    uint8_t raw[14];
    readI2CBytes(IMU_ADDR, 0x3B, 14, raw);
    state.accX  = (int16_t)((raw[0] << 8) | raw[1]) / 4096.0f;
    state.accY  = (int16_t)((raw[2] << 8) | raw[3]) / 4096.0f;
    state.accZ  = (int16_t)((raw[4] << 8) | raw[5]) / 4096.0f;
    state.gyroX = (int16_t)((raw[8]  << 8) | raw[9])  / 65.5f - gyroBias[0];
    state.gyroY = (int16_t)((raw[10] << 8) | raw[11]) / 65.5f - gyroBias[1];
    state.gyroZ = (int16_t)((raw[12] << 8) | raw[13]) / 65.5f - gyroBias[2];

    // Complementary filter: fuse gyro rate integration with accelerometer tilt
    float accRoll  = atan2f(state.accY, state.accZ) * RAD_TO_DEG_F;
    float accPitch = atan2f(-state.accX, sqrtf(state.accY * state.accY + state.accZ * state.accZ)) * RAD_TO_DEG_F;
    state.roll  = COMP_ALPHA * (state.roll  + state.gyroX * dt) + (1.0f - COMP_ALPHA) * accRoll;
    state.pitch = COMP_ALPHA * (state.pitch + state.gyroY * dt) + (1.0f - COMP_ALPHA) * accPitch;
    state.yaw  += state.gyroZ * dt;

    // 20-bit barometer pressure -> low-pass filtered relative altitude
    uint8_t baro[3];
    readI2CBytes(BARO_ADDR, 0xF7, 3, baro);
    uint32_t adcP = ((uint32_t)baro[0] << 12) | ((uint32_t)baro[1] << 4) | (baro[2] >> 4);
    float rawAlt = 44330.0f * (1.0f - powf(((float)adcP / 256.0f) / state.basePressureHpa, 0.1903f));
    state.altitudeM = 0.92f * state.altitudeM + 0.08f * rawAlt;
}

// ESC PWM Output & Hexacopter-X Motor Mixing (60-deg Symmetric Star)
static void writeEscPwm(uint8_t idx, uint16_t pulseUs) {
    uint16_t clamped = constrain(pulseUs, ESC_MIN_US, ESC_MAX_US);
    state.motorPwm[idx] = clamped;
    analogWrite(MOTOR_PINS[idx], (uint16_t)(((uint32_t)clamped * 4095UL) / 2500UL));
}

static void mixHexacopter(float throttle, float rollOut, float pitchOut, float yawOut) {
    // Motors M1..M6 at +/-30, +/-90, +/-150 deg; alternating CCW/CW yaw torque
    static constexpr float R_MIX[6] = { -0.5f, -1.0f, -0.5f, +0.5f, +1.0f, +0.5f };
    static constexpr float P_MIX[6] = { -0.866f, 0.0f, +0.866f, +0.866f, 0.0f, -0.866f };
    static constexpr float Y_MIX[6] = { -1.0f, +1.0f, -1.0f, +1.0f, -1.0f, +1.0f };
    for (uint8_t i = 0; i < 6; ++i) {
        float cmd = throttle + R_MIX[i] * rollOut + P_MIX[i] * pitchOut + Y_MIX[i] * yawOut;
        writeEscPwm(i, (uint16_t)constrain(cmd, (float)ESC_IDLE_US, (float)ESC_MAX_US));
    }
}

static void disarmAllMotors() {
    for (uint8_t i = 0; i < 6; ++i) writeEscPwm(i, ESC_MIN_US);
    pidRoll.reset(); pidPitch.reset(); pidYaw.reset(); pidAlt.reset();
    failsafeThrottle = 1420.0f;
}

// MSP v1 Protocol Handler (Raspberry Pi 4B UART Link)
static void sendMspFrame(uint8_t cmd, const uint8_t* payload, uint8_t len) {
    uint8_t checksum = len ^ cmd;
    Serial.write('$'); Serial.write('M'); Serial.write('>');
    Serial.write(len); Serial.write(cmd);
    for (uint8_t i = 0; i < len; ++i) { Serial.write(payload[i]); checksum ^= payload[i]; }
    Serial.write(checksum);
}

static void handleMspCommand(uint8_t cmd, const uint8_t* data, uint8_t len) {
    if (cmd == 100) { // MSP_IDENT: Hexacopter X (type 6)
        uint8_t p[7] = { 240, 6, 42, 0, 0, 0, 0 };
        sendMspFrame(100, p, 7);
    } else if (cmd == 108) { // MSP_ATTITUDE (0.1 deg)
        int16_t att[3] = { (int16_t)(state.roll * 10), (int16_t)(state.pitch * 10), (int16_t)state.yaw };
        sendMspFrame(108, reinterpret_cast<uint8_t*>(att), 6);
    } else if (cmd == 109) { // MSP_ALTITUDE (cm)
        int32_t altCm = (int32_t)(state.altitudeM * 100.0f);
        sendMspFrame(109, reinterpret_cast<uint8_t*>(&altCm), 4);
    } else if (cmd == 104) { // MSP_MOTOR (6 x uint16)
        sendMspFrame(104, reinterpret_cast<uint8_t*>(state.motorPwm), 12);
    } else if (cmd == 200 && len >= 16) { // MSP_SET_RAW_RC
        memcpy(state.rcChannels, data, 16);
        lastMspRxMs = millis();
    }
}

static void pollMspSerial() {
    enum ParseState { HEADER_1, HEADER_2, DIR, LEN, CMD, PAYLOAD, CRC };
    static ParseState pState = HEADER_1;
    static uint8_t pLen = 0, pCmd = 0, pIdx = 0, pCrc = 0, buf[64];

    while (Serial.available()) {
        uint8_t b = Serial.read();
        switch (pState) {
            case HEADER_1: pState = (b == '$') ? HEADER_2 : HEADER_1; break;
            case HEADER_2: pState = (b == 'M') ? DIR : HEADER_1; break;
            case DIR:      pState = (b == '<') ? LEN : HEADER_1; break;
            case LEN:      pLen = min(b, (uint8_t)64); pCrc = b; pIdx = 0; pState = CMD; break;
            case CMD:      pCmd = b; pCrc ^= b; pState = (pLen > 0) ? PAYLOAD : CRC; break;
            case PAYLOAD:  buf[pIdx++] = b; pCrc ^= b; if (pIdx >= pLen) pState = CRC; break;
            case CRC:      if (b == pCrc) handleMspCommand(pCmd, buf, pLen); pState = HEADER_1; break;
        }
    }
}

// Failsafe, Flight Mode Evaluation & LED Status Indicators
static void updateFlightMode() {
    bool linkLost  = (millis() - lastMspRxMs) > RC_TIMEOUT_MS;
    bool armSwitch = state.rcChannels[4] > 1500;
    bool altSwitch = state.rcChannels[5] > 1500;

    if (currentMode != MODE_DISARMED && linkLost) {
        if (currentMode != MODE_FAILSAFE) failsafeThrottle = constrain((float)state.rcChannels[2], 1250.0f, 1500.0f);
        currentMode = MODE_FAILSAFE;
    } else if (!armSwitch) {
        currentMode = MODE_DISARMED;
    } else if (altSwitch) {
        if (currentMode != MODE_ALT_HOLD) state.targetAltM = state.altitudeM;
        currentMode = MODE_ALT_HOLD;
    } else {
        currentMode = MODE_STABILIZE;
    }
}

static void updateStatusLeds() {
    uint32_t now = millis();
    digitalWrite(LED_ARM_PIN, (currentMode == MODE_STABILIZE || currentMode == MODE_ALT_HOLD) ? HIGH : LOW);
    uint32_t period = (currentMode == MODE_FAILSAFE) ? 80 : (currentMode == MODE_ALT_HOLD ? 250 : 1000);
    digitalWrite(LED_STATUS_PIN, (now / period) % 2);
}

void setup() {
    Serial.begin(115200);
    analogWriteFrequency(400);
    analogWriteResolution(12);
    pinMode(LED_STATUS_PIN, OUTPUT);
    pinMode(LED_ARM_PIN, OUTPUT);
    for (uint8_t i = 0; i < 6; ++i) pinMode(MOTOR_PINS[i], OUTPUT);

    disarmAllMotors();
    initSensors();
    lastMspRxMs = millis();
    lastLoopUs  = micros();
}

void loop() {
    pollMspSerial();
    uint32_t nowUs = micros();
    if ((nowUs - lastLoopUs) < LOOP_PERIOD_US) return;
    float dt = (nowUs - lastLoopUs) * 1e-6f;
    lastLoopUs = nowUs;

    updateIMUAndBaro(dt);
    updateFlightMode();
    updateStatusLeds();

    if (currentMode == MODE_DISARMED) { disarmAllMotors(); return; }

    float spRoll = 0.0f, spPitch = 0.0f, spYawRate = 0.0f;
    float throttle = (float)state.rcChannels[2];

    if (currentMode == MODE_FAILSAFE) {
        // Auto-land: hold level attitude and ramp throttle down until touchdown
        failsafeThrottle = max(1120.0f, failsafeThrottle - 35.0f * dt);
        throttle = failsafeThrottle;
        if (state.altitudeM < 0.15f && failsafeThrottle <= 1150.0f) {
            currentMode = MODE_DISARMED;
            disarmAllMotors();
            return;
        }
    } else {
        spRoll    = ((float)state.rcChannels[0] - 1500.0f) * 0.06f; // +/-30 deg
        spPitch   = ((float)state.rcChannels[1] - 1500.0f) * 0.06f;
        spYawRate = ((float)state.rcChannels[3] - 1500.0f) * 0.25f; // +/-125 deg/s
        if (currentMode == MODE_ALT_HOLD) throttle += pidAlt.compute(state.targetAltM, state.altitudeM, dt);
    }

    float rollOut  = pidRoll.compute(spRoll, state.roll, dt);
    float pitchOut = pidPitch.compute(spPitch, state.pitch, dt);
    float yawOut   = pidYaw.compute(spYawRate, state.gyroZ, dt);
    mixHexacopter(throttle, rollOut, pitchOut, yawOut);
}
