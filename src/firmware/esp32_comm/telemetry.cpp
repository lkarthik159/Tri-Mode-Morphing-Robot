/**
 * @file telemetry.cpp
 * @brief ESP32 Long-Range LoRa & WiFi AP Telemetry Bridge for Astra Quad
 *        (Arduino ESP32 Framework)
 *
 * Bridges bidirectional telemetry and operator commands between the Raspberry Pi 4B
 * (UART1), an Ebyte E22 LoRa transceiver (UART2) for subterranean surface link,
 * and a local WiFi SoftAP HTTP dashboard with ArduinoOTA wireless firmware updates.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>

// Hardware Pin & Radio Configuration
constexpr uint8_t RPI_RX_PIN   = 16;  // UART1 from Raspberry Pi 4B
constexpr uint8_t RPI_TX_PIN   = 17;
constexpr uint8_t E22_RX_PIN   = 26;  // UART2 to Ebyte E22 LoRa
constexpr uint8_t E22_TX_PIN   = 27;
constexpr uint8_t E22_M0_PIN   = 32;  // Mode control (LOW/LOW = Normal)
constexpr uint8_t E22_M1_PIN   = 33;
constexpr uint8_t E22_AUX_PIN  = 34;  // HIGH when E22 radio buffer is idle

constexpr char AP_SSID[]       = "AstraQuad-Rescue-AP";
constexpr char AP_PASS[]       = "astraquad2026";
constexpr uint16_t SYNC_WORD   = 0xAA55;

// Binary Telemetry Packet Definition (Fixed 26-Byte LoRa Frame)
#pragma pack(push, 1)
struct TelemetryPacket {
    uint16_t sync, seq;
    uint8_t  mode, flags;   // mode: 0=CRAWL,1=ROLL,2=FLY,3=FAILSAFE; flags: survivor/gas/armed
    int16_t  rollDeg10, pitchDeg10, altCm;
    uint16_t battMv, ch4Ppm, coPpm, h2sPpm;
    uint8_t  o2Pct10, hrBpm;
    uint16_t crc16;
};
#pragma pack(pop)

static HardwareSerial RpiSerial(1);
static HardwareSerial LoraSerial(2);
static WebServer      httpServer(80);
static TelemetryPacket latestTelem = {};
static uint32_t lastLoraTxMs = 0, rxPackets = 0, txPackets = 0;

// Packet Encoding / Decoding & CRC-16/CCITT-FALSE Verification
static uint16_t computeCrc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; ++b) crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
    }
    return crc;
}

static void encodePacket(TelemetryPacket& pkt) {
    pkt.sync  = SYNC_WORD;
    pkt.crc16 = computeCrc16(reinterpret_cast<const uint8_t*>(&pkt), sizeof(TelemetryPacket) - 2);
}

static bool decodePacket(const uint8_t* buf, size_t len, TelemetryPacket& out) {
    if (len != sizeof(TelemetryPacket)) return false;
    memcpy(&out, buf, sizeof(TelemetryPacket));
    return (out.sync == SYNC_WORD) && (out.crc16 == computeCrc16(buf, sizeof(TelemetryPacket) - 2));
}

// Ebyte E22 LoRa Driver & RPi <-> Ground Station Bridging
static void initEbyteE22() {
    pinMode(E22_M0_PIN, OUTPUT); pinMode(E22_M1_PIN, OUTPUT); pinMode(E22_AUX_PIN, INPUT);
    digitalWrite(E22_M0_PIN, LOW); digitalWrite(E22_M1_PIN, LOW); // Transparent mode
    LoraSerial.begin(115200, SERIAL_8N1, E22_RX_PIN, E22_TX_PIN);
    delay(50);
}

static bool sendLoraPacket(TelemetryPacket& pkt) {
    if (digitalRead(E22_AUX_PIN) == LOW) return false; // Radio busy
    encodePacket(pkt);
    LoraSerial.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(TelemetryPacket));
    txPackets++;
    return true;
}

static void bridgeRpiAndLora() {
    static uint8_t rxBuf[sizeof(TelemetryPacket)];
    static size_t  idx = 0;
    while (RpiSerial.available()) {
        uint8_t b = RpiSerial.read();
        if (idx == 0 && b != (SYNC_WORD & 0xFF)) continue;
        if (idx == 1 && b != ((SYNC_WORD >> 8) & 0xFF)) { idx = 0; continue; }
        rxBuf[idx++] = b;
        if (idx == sizeof(TelemetryPacket)) {
            TelemetryPacket pkt;
            if (decodePacket(rxBuf, sizeof(TelemetryPacket), pkt)) {
                latestTelem = pkt;
                rxPackets++;
                if (millis() - lastLoraTxMs >= 100 && sendLoraPacket(latestTelem)) lastLoraTxMs = millis();
            }
            idx = 0;
        }
    }
    while (LoraSerial.available()) RpiSerial.write(LoraSerial.read()); // GCS -> RPi commands
}

// WiFi AP Local Dashboard & OTA Firmware Update Support
static void initWifiAndOta() {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    httpServer.on("/api/telemetry", HTTP_GET, []() {
        char json[256];
        snprintf(json, sizeof(json),
                 "{\"seq\":%u,\"mode\":%u,\"batt_mv\":%u,\"alt_cm\":%d,"
                 "\"ch4\":%u,\"co\":%u,\"o2_pct\":%.1f,\"hr\":%u,\"rx\":%lu,\"tx\":%lu}",
                 latestTelem.seq, latestTelem.mode, latestTelem.battMv, latestTelem.altCm,
                 latestTelem.ch4Ppm, latestTelem.coPpm, latestTelem.o2Pct10 / 10.0f,
                 latestTelem.hrBpm, (unsigned long)rxPackets, (unsigned long)txPackets);
        httpServer.send(200, "application/json", json);
    });
    httpServer.on("/", HTTP_GET, []() {
        httpServer.send(200, "text/html",
            "<!doctype html><html><body style='font-family:sans-serif;background:#0b0e14;color:#e2e8f0'>"
            "<h2>Astra Quad Telemetry Bridge</h2><pre id='d'>Loading...</pre>"
            "<script>setInterval(()=>fetch('/api/telemetry').then(r=>r.text()).then(t=>d.textContent=t),500)</script>"
            "</body></html>");
    });
    httpServer.begin();
    ArduinoOTA.setHostname("astraquad-esp32-bridge");
    ArduinoOTA.onStart([]() { RpiSerial.println("[OTA] Update started"); });
    ArduinoOTA.onError([](ota_error_t err) { RpiSerial.printf("[OTA] Error %u\n", err); });
    ArduinoOTA.begin();
}

void setup() {
    RpiSerial.begin(115200, SERIAL_8N1, RPI_RX_PIN, RPI_TX_PIN);
    initEbyteE22();
    initWifiAndOta();
}

void loop() {
    bridgeRpiAndLora();
    httpServer.handleClient();
    ArduinoOTA.handle();
}
