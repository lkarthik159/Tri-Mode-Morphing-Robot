/**
 * sensor_reader.h — Non-blocking HC-SR04, battery ADC, gas sensor ADC
 *
 * HC-SR04 reads are staggered to avoid crosstalk (one sensor per poll cycle).
 * ADC reads are polled at a slower rate.
 */
#ifndef SENSOR_READER_H
#define SENSOR_READER_H

#include <Arduino.h>
#include "config.h"

class SensorReader {
public:
    SensorReader()
        : _usIdx(0)
        , _lastUsPollMs(0)
        , _lastAdcPollMs(0)
        , _battMv(0)
        , _gasCh4(0)
        , _gasCo(0)
    {
        memset(_usCm, 0, sizeof(_usCm));
    }

    void begin() {
        // ─── Ultrasonic GPIOs ──────────────────────────────────────
        pinMode(US_FRONT_TRIG, OUTPUT);  pinMode(US_FRONT_ECHO, INPUT);
        pinMode(US_REAR_TRIG,  OUTPUT);  pinMode(US_REAR_ECHO,  INPUT);
        pinMode(US_LEFT_TRIG,  OUTPUT);  pinMode(US_LEFT_ECHO,  INPUT);
        pinMode(US_RIGHT_TRIG, OUTPUT);  pinMode(US_RIGHT_ECHO, INPUT);

        // ─── ADC setup ────────────────────────────────────────────
        analogReadResolution(12);       // 0-4095
        analogSetAttenuation(ADC_11db); // 0-3.3 V full range
    }

    /** Call from loop(). Performs non-blocking staggered reads. */
    void update() {
        uint32_t now = millis();

        // ── Staggered ultrasonic: one sensor per US_POLL_INTERVAL ──
        if (now - _lastUsPollMs >= US_POLL_INTERVAL_MS) {
            _lastUsPollMs = now;
            _usCm[_usIdx] = readHCSR04(_usIdx);
            _usIdx = (_usIdx + 1) % 4;
        }

        // ── ADC sensors at slower rate ────────────────────────────
        if (now - _lastAdcPollMs >= ADC_POLL_INTERVAL_MS) {
            _lastAdcPollMs = now;
            readBattery();
            readGas();
        }
    }

    // ─── Accessors ─────────────────────────────────────────────────────
    uint16_t getUsFrontCm() const { return _usCm[0]; }
    uint16_t getUsRearCm()  const { return _usCm[1]; }
    uint16_t getUsLeftCm()  const { return _usCm[2]; }
    uint16_t getUsRightCm() const { return _usCm[3]; }
    uint16_t getBattMv()    const { return _battMv;   }
    uint16_t getGasCh4()    const { return _gasCh4;   }
    uint16_t getGasCo()     const { return _gasCo;    }

private:
    uint16_t _usCm[4];     // front, rear, left, right
    uint8_t  _usIdx;        // round-robin index
    uint32_t _lastUsPollMs;
    uint32_t _lastAdcPollMs;
    uint16_t _battMv;
    uint16_t _gasCh4;
    uint16_t _gasCo;

    // Ultrasonic pin tables (indexed 0-3: front, rear, left, right)
    static const uint8_t _trigPins[4];
    static const uint8_t _echoPins[4];

    /** Blocking single HC-SR04 read.  Returns distance in cm, 0 if timeout. */
    uint16_t readHCSR04(uint8_t idx) {
        uint8_t trig = _trigPins[idx];
        uint8_t echo = _echoPins[idx];

        digitalWrite(trig, LOW);
        delayMicroseconds(2);
        digitalWrite(trig, HIGH);
        delayMicroseconds(10);
        digitalWrite(trig, LOW);

        // pulseIn timeout = 30 ms ≈ ~510 cm max
        unsigned long dur = pulseIn(echo, HIGH, 30000);
        if (dur == 0) return 0;

        // Speed of sound ≈ 343 m/s → cm = dur / 58.0
        uint16_t cm = (uint16_t)(dur / 58);
        return (cm > 500) ? 500 : cm;
    }

    void readBattery() {
        uint32_t raw = analogRead(BATT_ADC_PIN);
        // ADC mV, then scale by divider ratio
        float adc_mv = (float)raw / ADC_RESOLUTION * ADC_VREF_MV;
        _battMv = (uint16_t)(adc_mv * BATT_DIVIDER_RATIO);
    }

    void readGas() {
        _gasCh4 = (uint16_t)analogRead(GAS_CH4_ADC_PIN);
        _gasCo  = (uint16_t)analogRead(GAS_CO_ADC_PIN);
    }
};

// Static pin tables
const uint8_t SensorReader::_trigPins[4] = {
    US_FRONT_TRIG, US_REAR_TRIG, US_LEFT_TRIG, US_RIGHT_TRIG
};
const uint8_t SensorReader::_echoPins[4] = {
    US_FRONT_ECHO, US_REAR_ECHO, US_LEFT_ECHO, US_RIGHT_ECHO
};

#endif // SENSOR_READER_H
