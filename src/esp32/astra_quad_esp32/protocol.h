/**
 * protocol.h — Binary command protocol between RPi 5 ↔ ESP32
 *
 * Packet: [0xAA][0x55][CMD_ID:1][LENGTH:1][PAYLOAD:N][CRC8:1]
 * CRC8 is computed over CMD_ID + LENGTH + PAYLOAD bytes.
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include <string.h>

// ─── Framing ───────────────────────────────────────────────────────────────
static const uint8_t HEADER_BYTE_0 = 0xAA;
static const uint8_t HEADER_BYTE_1 = 0x55;
static const uint8_t MAX_PAYLOAD   = 64;

// ─── Command IDs (RPi → ESP32) ────────────────────────────────────────────
enum CmdId : uint8_t {
    CMD_SET_SINGLE_LEG = 0x01,  // 7 bytes: leg_id + 3x int16
    CMD_SET_ALL_LEGS   = 0x02,  // 36 bytes: 18x int16
    CMD_SET_WHEELS     = 0x03,  // 12 bytes: 6x int16
    CMD_SET_MODE       = 0x04,  // 1 byte
    CMD_HOME_ALL       = 0x05,  // 0 bytes
    CMD_EMERGENCY_STOP = 0x06,  // 0 bytes
    CMD_SET_GIMBAL     = 0x07,  // 4 bytes: 2x int16
    CMD_HEARTBEAT      = 0x09   // 0 bytes
};

// ─── Response IDs (ESP32 → RPi) ───────────────────────────────────────────
enum RspId : uint8_t {
    RSP_SENSOR_DATA    = 0x81,  // 15 bytes
    RSP_ACK            = 0x82   // 2 bytes
};

// ─── Packed structs ────────────────────────────────────────────────────────
#pragma pack(push, 1)

struct SensorDataPayload {
    uint16_t us_front_cm;
    uint16_t us_rear_cm;
    uint16_t us_left_cm;
    uint16_t us_right_cm;
    uint16_t batt_mv;
    uint16_t gas_ch4;
    uint16_t gas_co;
    uint8_t  mode;
};

struct AckPayload {
    uint8_t cmd_id;
    uint8_t status;   // 0 = OK, 1 = BAD_CRC, 2 = BAD_CMD, 3 = BAD_LEN
};

#pragma pack(pop)

// ─── CRC-8 (polynomial 0x07, init 0x00, no reflect) ──────────────────────
static uint8_t crc8_calc(const uint8_t *data, uint16_t len) {
    uint8_t crc = 0x00;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
            crc = (crc & 0x80) ? ((crc << 1) ^ 0x07) : (crc << 1);
        }
    }
    return crc;
}

// ─── Packet builder (ESP32 → RPi) ─────────────────────────────────────────
static uint16_t build_packet(uint8_t rsp_id, const uint8_t *payload,
                             uint8_t payload_len, uint8_t *out_buf) {
    out_buf[0] = HEADER_BYTE_0;
    out_buf[1] = HEADER_BYTE_1;
    out_buf[2] = rsp_id;
    out_buf[3] = payload_len;
    if (payload_len > 0 && payload != nullptr) {
        memcpy(&out_buf[4], payload, payload_len);
    }
    // CRC over cmd_id + length + payload
    out_buf[4 + payload_len] = crc8_calc(&out_buf[2], 2 + payload_len);
    return 5 + payload_len;  // total packet size
}

// ─── Receiver state machine ───────────────────────────────────────────────
enum RxState : uint8_t {
    RX_WAIT_H0 = 0,
    RX_WAIT_H1,
    RX_WAIT_CMD,
    RX_WAIT_LEN,
    RX_WAIT_PAYLOAD,
    RX_WAIT_CRC
};

struct RxPacket {
    RxState  state;
    uint8_t  cmd_id;
    uint8_t  length;
    uint8_t  payload[MAX_PAYLOAD];
    uint8_t  payload_idx;
    uint8_t  expected_crc;

    void reset() {
        state       = RX_WAIT_H0;
        cmd_id      = 0;
        length      = 0;
        payload_idx = 0;
    }
};

#endif // PROTOCOL_H
