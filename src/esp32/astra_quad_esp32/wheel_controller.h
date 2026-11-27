/**
 * wheel_controller.h — 6 omni-wheel ESC control via PCA9685 ch9-11
 *
 * Board 0 (0x40) channels 9,10,11 → FR, MR, RR wheels
 * Board 1 (0x41) channels 9,10,11 → FL, ML, RL wheels
 *
 * ESC signal: 1000 µs (full reverse) – 1500 µs (stop) – 2000 µs (full forward)
 * Speed input: -100.0% to +100.0%  (internally stored as int16 ‰: -1000..+1000)
 */
#ifndef WHEEL_CONTROLLER_H
#define WHEEL_CONTROLLER_H

#include <Adafruit_PWMServoDriver.h>
#include "config.h"

class WheelController {
public:
    WheelController() : _pca{nullptr, nullptr}, _lastUpdateMs(0) {
        memset(_targetSpeed, 0, sizeof(_targetSpeed));
        memset(_currentSpeed, 0, sizeof(_currentSpeed));
    }

    /** Call after ServoManager::begin() so PCA boards are initialised. */
    void begin(Adafruit_PWMServoDriver &pcaRight,
               Adafruit_PWMServoDriver &pcaLeft) {
        _pca[0] = &pcaRight;
        _pca[1] = &pcaLeft;
        stopAll();
    }

    /** Set target speed for one wheel. speed_permille: -1000 to +1000. */
    void setWheel(uint8_t wheel_id, int16_t speed_permille) {
        if (wheel_id >= NUM_WHEELS) return;
        _targetSpeed[wheel_id] = constrain(speed_permille, -1000, 1000);
    }

    /** Set all 6 wheels at once.  speeds[]: FR,MR,RR,FL,ML,RL in ‰. */
    void setAllWheels(const int16_t *speeds) {
        for (uint8_t i = 0; i < NUM_WHEELS; i++) {
            _targetSpeed[i] = constrain(speeds[i], -1000, 1000);
        }
    }

    /** Call from loop(). Ramps current → target smoothly. */
    void update() {
        uint32_t now = millis();
        if (now - _lastUpdateMs < WHEEL_UPDATE_INTERVAL_MS) return;
        _lastUpdateMs = now;

        for (uint8_t i = 0; i < NUM_WHEELS; i++) {
            int16_t diff = _targetSpeed[i] - _currentSpeed[i];
            if (diff > WHEEL_RAMP_STEP)       diff = WHEEL_RAMP_STEP;
            else if (diff < -WHEEL_RAMP_STEP) diff = -WHEEL_RAMP_STEP;
            _currentSpeed[i] += diff;
            writeWheel(i, _currentSpeed[i]);
        }
    }

    /** Immediately stop all wheels (no ramp). */
    void stopAll() {
        for (uint8_t i = 0; i < NUM_WHEELS; i++) {
            _targetSpeed[i]  = 0;
            _currentSpeed[i] = 0;
            writeWheel(i, 0);
        }
    }

private:
    Adafruit_PWMServoDriver *_pca[2];   // [0]=right, [1]=left
    int16_t  _targetSpeed[NUM_WHEELS];  // ‰
    int16_t  _currentSpeed[NUM_WHEELS]; // ‰
    uint32_t _lastUpdateMs;

    /** Write ESC pulse for a single wheel. */
    void writeWheel(uint8_t wheel_id, int16_t speed_permille) {
        // Determine board and channel
        uint8_t board, ch;
        if (wheel_id < 3) {
            // FR=0→ch9, MR=1→ch10, RR=2→ch11 on board 0
            board = 0;
            ch = 9 + wheel_id;
        } else {
            // FL=3→ch9, ML=4→ch10, RL=5→ch11 on board 1
            board = 1;
            ch = 9 + (wheel_id - 3);
        }

        // Map ‰ to pulse: -1000 → 1000 µs, 0 → 1500 µs, +1000 → 2000 µs
        float pulse_us = 1500.0f + (float)speed_permille * 0.5f;

        // Clamp just in case
        if (pulse_us < 1000.0f) pulse_us = 1000.0f;
        if (pulse_us > 2000.0f) pulse_us = 2000.0f;

        // Convert to PCA9685 tick (at 50 Hz, 20 ms period, 4096 ticks)
        uint16_t tick = (uint16_t)(pulse_us / 20000.0f * 4096.0f);

        if (_pca[board]) {
            _pca[board]->setPWM(ch, 0, tick);
        }
    }
};

#endif // WHEEL_CONTROLLER_H
