/**
 * ============================================================================
 *  Astra Quad Tri-Mode Morphing Robot — ESP32 Low-Level Controller
 * ============================================================================
 *
 *  Hardware: ESP32 DevKit V1 (Arduino framework)
 *  Purpose:  Real-time servo, wheel, and sensor I/O commanded by RPi 5
 *            over USB serial using a binary packet protocol.
 *
 *  Subsystems:
 *    - 2× PCA9685 (I2C) → 18 leg servos + 6 omni-wheel ESCs
 *    - 4× HC-SR04 ultrasonic distance sensors (GPIO)
 *    - Battery voltage ADC (voltage-divider)
 *    - Multi-gas sensor ADCs (CH4, CO)
 *    - LoRa transceiver (UART2, Ebyte E22) — initialised, pass-through ready
 *    - Watchdog: emergency-stop if no heartbeat for 2 s
 *    - 20 Hz sensor telemetry uplink to RPi 5
 *
 *  Serial protocol:
 *    [0xAA][0x55][CMD:1][LEN:1][PAYLOAD:N][CRC8:1]
 *
 *  Author : Astra Quad Team
 *  License: MIT
 * ============================================================================
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#include "config.h"
#include "protocol.h"
#include "servo_manager.h"
#include "sensor_reader.h"
#include "wheel_controller.h"

// ═══════════════════════════════════════════════════════════════════════════
//  Global objects
// ═══════════════════════════════════════════════════════════════════════════
ServoManager    servoMgr;
SensorReader    sensorRdr;
WheelController wheelCtrl;

RxPacket        rxPacket;
OpMode          currentMode = MODE_CRAWL;

uint32_t lastHeartbeatMs   = 0;
uint32_t lastSensorSendMs  = 0;
bool     heartbeatLost     = false;

// Transmit buffer (header + cmd + len + max payload + crc)
uint8_t txBuf[5 + MAX_PAYLOAD];

// ═══════════════════════════════════════════════════════════════════════════
//  Forward declarations
// ═══════════════════════════════════════════════════════════════════════════
void processCommand(uint8_t cmd_id, const uint8_t *payload, uint8_t len);
void sendAck(uint8_t cmd_id, uint8_t status);
void sendSensorData();
void handleHeartbeatWatchdog();

// ═══════════════════════════════════════════════════════════════════════════
//  SETUP
// ═══════════════════════════════════════════════════════════════════════════
void setup() {
    // ── USB Serial to RPi 5 ───────────────────────────────────────────
    RPI_SERIAL.begin(RPI_BAUD);
    while (!RPI_SERIAL) { delay(10); }

    // ── LoRa UART2 ───────────────────────────────────────────────────
    Serial2.begin(LORA_BAUD, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);

    // ── I2C for PCA9685 ──────────────────────────────────────────────
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(I2C_FREQ);

    // ── Subsystem init ───────────────────────────────────────────────
    servoMgr.begin();                 // Homes all servos
    sensorRdr.begin();                // Configures GPIO & ADC
    wheelCtrl.begin(servoMgr.getPCA(0), servoMgr.getPCA(1));

    // ── Protocol receiver ────────────────────────────────────────────
    rxPacket.reset();

    // ── Timers ───────────────────────────────────────────────────────
    lastHeartbeatMs  = millis();
    lastSensorSendMs = millis();

    RPI_SERIAL.println(F("[ESP32] Astra Quad ready"));
}

// ═══════════════════════════════════════════════════════════════════════════
//  LOOP
// ═══════════════════════════════════════════════════════════════════════════
void loop() {
    // ── 1. Read incoming serial bytes (non-blocking state machine) ────
    while (RPI_SERIAL.available()) {
        uint8_t b = (uint8_t)RPI_SERIAL.read();

        switch (rxPacket.state) {
            case RX_WAIT_H0:
                if (b == HEADER_BYTE_0) rxPacket.state = RX_WAIT_H1;
                break;

            case RX_WAIT_H1:
                if (b == HEADER_BYTE_1)
                    rxPacket.state = RX_WAIT_CMD;
                else
                    rxPacket.state = (b == HEADER_BYTE_0) ? RX_WAIT_H1 : RX_WAIT_H0;
                break;

            case RX_WAIT_CMD:
                rxPacket.cmd_id = b;
                rxPacket.state  = RX_WAIT_LEN;
                break;

            case RX_WAIT_LEN:
                rxPacket.length      = b;
                rxPacket.payload_idx = 0;
                if (b == 0) {
                    rxPacket.state = RX_WAIT_CRC;
                } else if (b > MAX_PAYLOAD) {
                    rxPacket.reset();              // Invalid length
                } else {
                    rxPacket.state = RX_WAIT_PAYLOAD;
                }
                break;

            case RX_WAIT_PAYLOAD:
                rxPacket.payload[rxPacket.payload_idx++] = b;
                if (rxPacket.payload_idx >= rxPacket.length) {
                    rxPacket.state = RX_WAIT_CRC;
                }
                break;

            case RX_WAIT_CRC: {
                // Build temporary buffer for CRC: cmd_id + length + payload
                uint8_t crcBuf[2 + MAX_PAYLOAD];
                crcBuf[0] = rxPacket.cmd_id;
                crcBuf[1] = rxPacket.length;
                memcpy(&crcBuf[2], rxPacket.payload, rxPacket.length);
                uint8_t computed = crc8_calc(crcBuf, 2 + rxPacket.length);

                if (computed == b) {
                    processCommand(rxPacket.cmd_id, rxPacket.payload,
                                   rxPacket.length);
                } else {
                    sendAck(rxPacket.cmd_id, 1);   // BAD_CRC
                }
                rxPacket.reset();
                break;
            }
        }
    }

    // ── 2. Sensor polling (non-blocking, staggered) ──────────────────
    sensorRdr.update();

    // ── 3. Wheel ramp update ─────────────────────────────────────────
    wheelCtrl.update();

    // ── 4. Send sensor telemetry at 20 Hz ────────────────────────────
    uint32_t now = millis();
    if (now - lastSensorSendMs >= SENSOR_SEND_INTERVAL_MS) {
        lastSensorSendMs = now;
        sendSensorData();
    }

    // ── 5. Heartbeat watchdog ────────────────────────────────────────
    handleHeartbeatWatchdog();
}

// ═══════════════════════════════════════════════════════════════════════════
//  COMMAND DISPATCHER
// ═══════════════════════════════════════════════════════════════════════════
void processCommand(uint8_t cmd_id, const uint8_t *payload, uint8_t len) {

    switch ((CmdId)cmd_id) {

    // ─── 0x01 SET_SINGLE_LEG ─────────────────────────────────────────
    case CMD_SET_SINGLE_LEG: {
        if (len != 7) { sendAck(cmd_id, 3); return; }  // BAD_LEN
        uint8_t leg_id = payload[0];
        int16_t coxa_x10, femur_x10, tibia_x10;
        memcpy(&coxa_x10,  &payload[1], 2);
        memcpy(&femur_x10, &payload[3], 2);
        memcpy(&tibia_x10, &payload[5], 2);
        servoMgr.setLeg(leg_id,
                        (float)coxa_x10  / 10.0f,
                        (float)femur_x10 / 10.0f,
                        (float)tibia_x10 / 10.0f);
        sendAck(cmd_id, 0);
        break;
    }

    // ─── 0x02 SET_ALL_LEGS ───────────────────────────────────────────
    case CMD_SET_ALL_LEGS: {
        if (len != 36) { sendAck(cmd_id, 3); return; }
        float angles[NUM_SERVOS];
        for (uint8_t i = 0; i < NUM_SERVOS; i++) {
            int16_t val;
            memcpy(&val, &payload[i * 2], 2);
            angles[i] = (float)val / 10.0f;
        }
        servoMgr.setAllLegs(angles);
        sendAck(cmd_id, 0);
        break;
    }

    // ─── 0x03 SET_WHEELS ─────────────────────────────────────────────
    case CMD_SET_WHEELS: {
        if (len != 12) { sendAck(cmd_id, 3); return; }
        int16_t speeds[NUM_WHEELS];
        for (uint8_t i = 0; i < NUM_WHEELS; i++) {
            memcpy(&speeds[i], &payload[i * 2], 2);
        }
        wheelCtrl.setAllWheels(speeds);
        sendAck(cmd_id, 0);
        break;
    }

    // ─── 0x04 SET_MODE ───────────────────────────────────────────────
    case CMD_SET_MODE: {
        if (len != 1) { sendAck(cmd_id, 3); return; }
        uint8_t mode = payload[0];
        if (mode > MODE_FLY) { sendAck(cmd_id, 2); return; }  // BAD_CMD
        currentMode = (OpMode)mode;

        // Mode-change side effects
        switch (currentMode) {
            case MODE_CRAWL:
                // Ensure wheels stop, servos active
                wheelCtrl.stopAll();
                break;
            case MODE_ROLL:
                // Legs fold, wheels active — RPi sends specific leg poses
                break;
            case MODE_FLY:
                // Legs fold tight, wheels stop, flight controller takes over
                wheelCtrl.stopAll();
                break;
        }
        sendAck(cmd_id, 0);
        break;
    }

    // ─── 0x05 HOME_ALL ──────────────────────────────────────────────
    case CMD_HOME_ALL:
        wheelCtrl.stopAll();
        servoMgr.homeAll();
        sendAck(cmd_id, 0);
        break;

    // ─── 0x06 EMERGENCY_STOP ────────────────────────────────────────
    case CMD_EMERGENCY_STOP:
        wheelCtrl.stopAll();
        servoMgr.emergencyStop();
        sendAck(cmd_id, 0);
        break;

    // ─── 0x07 SET_GIMBAL ────────────────────────────────────────────
    case CMD_SET_GIMBAL: {
        if (len != 4) { sendAck(cmd_id, 3); return; }
        int16_t yaw_x10, pitch_x10;
        memcpy(&yaw_x10,   &payload[0], 2);
        memcpy(&pitch_x10, &payload[2], 2);
        // Gimbal servos on board 0, channels 12 (yaw) and 13 (pitch)
        float yaw_deg   = (float)yaw_x10   / 10.0f;
        float pitch_deg = (float)pitch_x10 / 10.0f;
        // Clamp to safe range
        yaw_deg   = constrain(yaw_deg,   0.0f, 180.0f);
        pitch_deg = constrain(pitch_deg, 0.0f, 180.0f);
        // Convert to PCA ticks (reuse same math as servos)
        uint16_t yawTick   = (uint16_t)((500.0f + yaw_deg / 180.0f * 2000.0f)
                             / 20000.0f * 4096.0f);
        uint16_t pitchTick = (uint16_t)((500.0f + pitch_deg / 180.0f * 2000.0f)
                             / 20000.0f * 4096.0f);
        servoMgr.getPCA(0).setPWM(12, 0, yawTick);
        servoMgr.getPCA(0).setPWM(13, 0, pitchTick);
        sendAck(cmd_id, 0);
        break;
    }

    // ─── 0x09 HEARTBEAT ─────────────────────────────────────────────
    case CMD_HEARTBEAT:
        lastHeartbeatMs = millis();
        if (heartbeatLost) {
            heartbeatLost = false;
            // Recover: re-home
            servoMgr.homeAll();
        }
        sendAck(cmd_id, 0);
        break;

    // ─── Unknown ────────────────────────────────────────────────────
    default:
        sendAck(cmd_id, 2);  // BAD_CMD
        break;
    }
}

// ═══════════════════════════════════════════════════════════════════════════
//  SEND ACK
// ═══════════════════════════════════════════════════════════════════════════
void sendAck(uint8_t cmd_id, uint8_t status) {
    AckPayload ack;
    ack.cmd_id = cmd_id;
    ack.status = status;
    uint16_t pktLen = build_packet(RSP_ACK, (const uint8_t *)&ack,
                                   sizeof(ack), txBuf);
    RPI_SERIAL.write(txBuf, pktLen);
}

// ═══════════════════════════════════════════════════════════════════════════
//  SEND SENSOR TELEMETRY
// ═══════════════════════════════════════════════════════════════════════════
void sendSensorData() {
    SensorDataPayload sd;
    sd.us_front_cm = sensorRdr.getUsFrontCm();
    sd.us_rear_cm  = sensorRdr.getUsRearCm();
    sd.us_left_cm  = sensorRdr.getUsLeftCm();
    sd.us_right_cm = sensorRdr.getUsRightCm();
    sd.batt_mv     = sensorRdr.getBattMv();
    sd.gas_ch4     = sensorRdr.getGasCh4();
    sd.gas_co      = sensorRdr.getGasCo();
    sd.mode        = (uint8_t)currentMode;

    uint16_t pktLen = build_packet(RSP_SENSOR_DATA, (const uint8_t *)&sd,
                                   sizeof(sd), txBuf);
    RPI_SERIAL.write(txBuf, pktLen);
}

// ═══════════════════════════════════════════════════════════════════════════
//  HEARTBEAT WATCHDOG
// ═══════════════════════════════════════════════════════════════════════════
void handleHeartbeatWatchdog() {
    if (heartbeatLost) return;  // Already stopped

    uint32_t elapsed = millis() - lastHeartbeatMs;
    if (elapsed >= HEARTBEAT_TIMEOUT_MS) {
        heartbeatLost = true;
        wheelCtrl.stopAll();
        servoMgr.emergencyStop();
        RPI_SERIAL.println(F("[ESP32] WATCHDOG: heartbeat lost — ESTOP"));
    }
}

// ═══════════════════════════════════════════════════════════════════════════
//  END
// ═══════════════════════════════════════════════════════════════════════════
