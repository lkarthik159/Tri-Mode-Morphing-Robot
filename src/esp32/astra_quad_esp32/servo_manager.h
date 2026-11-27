/**
 * servo_manager.h — PCA9685 dual-board servo controller
 *
 * Board 0 (0x40): Right-side legs FR(ch0-2), MR(ch3-5), RR(ch6-8)
 * Board 1 (0x41): Left-side legs  FL(ch0-2), ML(ch3-5), RL(ch6-8)
 *
 * Each leg: ch+0 = coxa, ch+1 = femur, ch+2 = tibia
 * Angles are in degrees; pulse in microseconds (500-2500).
 */
#ifndef SERVO_MANAGER_H
#define SERVO_MANAGER_H

#include <Adafruit_PWMServoDriver.h>
#include "config.h"

class ServoManager {
public:
    ServoManager()
        : _pcaRight(PCA_ADDR_RIGHT)
        , _pcaLeft(PCA_ADDR_LEFT)
        , _stopped(false)
    {
        // Fill current angles with home
        for (uint8_t i = 0; i < NUM_LEGS; i++) {
            _angles[i][0] = COXA_HOME_DEG;
            _angles[i][1] = FEMUR_HOME_DEG;
            _angles[i][2] = TIBIA_HOME_DEG;
        }
    }

    /** Call once in setup(). Wire.begin() must have been called first. */
    void begin() {
        _pcaRight.begin();
        _pcaRight.setOscillatorFrequency(PCA_OSC_FREQ);
        _pcaRight.setPWMFreq(PCA_FREQ_HZ);

        _pcaLeft.begin();
        _pcaLeft.setOscillatorFrequency(PCA_OSC_FREQ);
        _pcaLeft.setPWMFreq(PCA_FREQ_HZ);

        delay(10);
        homeAll();
    }

    // ─── Set single leg angles ─────────────────────────────────────────
    /** leg_id 0-5, angles in degrees (float). Returns false if clamped. */
    bool setLeg(uint8_t leg_id, float coxa_deg, float femur_deg, float tibia_deg) {
        if (leg_id >= NUM_LEGS || _stopped) return false;

        bool clamped = false;
        clamped |= clampJoint(coxa_deg,  COXA_MIN_DEG,  COXA_MAX_DEG);
        clamped |= clampJoint(femur_deg, FEMUR_MIN_DEG, FEMUR_MAX_DEG);
        clamped |= clampJoint(tibia_deg, TIBIA_MIN_DEG, TIBIA_MAX_DEG);

        _angles[leg_id][0] = coxa_deg;
        _angles[leg_id][1] = femur_deg;
        _angles[leg_id][2] = tibia_deg;

        writeLeg(leg_id);
        return !clamped;
    }

    // ─── Set all 18 servos at once ─────────────────────────────────────
    /** angles array: [c0,f0,t0, c1,f1,t1, … c5,f5,t5] in degrees. */
    void setAllLegs(const float *angles_deg) {
        if (_stopped) return;
        for (uint8_t leg = 0; leg < NUM_LEGS; leg++) {
            uint8_t base = leg * DOF_PER_LEG;
            float c = angles_deg[base + 0];
            float f = angles_deg[base + 1];
            float t = angles_deg[base + 2];
            clampJoint(c, COXA_MIN_DEG,  COXA_MAX_DEG);
            clampJoint(f, FEMUR_MIN_DEG, FEMUR_MAX_DEG);
            clampJoint(t, TIBIA_MIN_DEG, TIBIA_MAX_DEG);
            _angles[leg][0] = c;
            _angles[leg][1] = f;
            _angles[leg][2] = t;
        }
        // Batch-write all legs
        for (uint8_t leg = 0; leg < NUM_LEGS; leg++) {
            writeLeg(leg);
        }
    }

    // ─── Home all servos ───────────────────────────────────────────────
    void homeAll() {
        _stopped = false;
        for (uint8_t leg = 0; leg < NUM_LEGS; leg++) {
            _angles[leg][0] = COXA_HOME_DEG;
            _angles[leg][1] = FEMUR_HOME_DEG;
            _angles[leg][2] = TIBIA_HOME_DEG;
            writeLeg(leg);
        }
    }

    // ─── Emergency stop: disable all PWM outputs ──────────────────────
    void emergencyStop() {
        _stopped = true;
        // Write 0 pulse to all 16 channels on both boards (servos go limp)
        for (uint8_t ch = 0; ch < 16; ch++) {
            _pcaRight.setPWM(ch, 0, 0);
            _pcaLeft.setPWM(ch, 0, 0);
        }
    }

    bool isStopped() const { return _stopped; }

    /** Get reference to a PCA board for wheel control.
     *  board 0 = right (0x40), board 1 = left (0x41) */
    Adafruit_PWMServoDriver& getPCA(uint8_t board) {
        return (board == 0) ? _pcaRight : _pcaLeft;
    }

    float getAngle(uint8_t leg, uint8_t joint) const {
        if (leg < NUM_LEGS && joint < DOF_PER_LEG) return _angles[leg][joint];
        return 0.0f;
    }

private:
    Adafruit_PWMServoDriver _pcaRight;   // Board 0: right-side legs
    Adafruit_PWMServoDriver _pcaLeft;    // Board 1: left-side legs
    float _angles[NUM_LEGS][DOF_PER_LEG];
    bool  _stopped;

    // ─── Clamp a value in-place, return true if it was out of range ───
    static bool clampJoint(float &val, float lo, float hi) {
        if (val < lo) { val = lo; return true; }
        if (val > hi) { val = hi; return true; }
        return false;
    }

    // ─── Convert angle (deg) → PCA9685 tick count ─────────────────────
    static uint16_t angleToPWMTick(float angle_deg) {
        // Map angle 0-180° to pulse 500-2500 µs
        float pulse_us = SERVO_PULSE_MIN_US +
            (angle_deg - SERVO_ANGLE_MIN) *
            (float)(SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US) /
            (SERVO_ANGLE_MAX - SERVO_ANGLE_MIN);

        // PCA9685 at 50 Hz: one cycle = 20 ms = 20000 µs, 4096 ticks
        // tick = pulse_us / 20000 * 4096
        uint16_t tick = (uint16_t)(pulse_us / 20000.0f * 4096.0f);
        return tick;
    }

    // ─── Write one leg's three servos to its PCA board ────────────────
    void writeLeg(uint8_t leg_id) {
        Adafruit_PWMServoDriver *pca;
        uint8_t base_ch;

        if (leg_id <= LEG_RR) {
            // Right side: FR=0→ch0, MR=1→ch3, RR=2→ch6
            pca = &_pcaRight;
            base_ch = leg_id * DOF_PER_LEG;
        } else {
            // Left side: FL=3→ch0, ML=4→ch3, RL=5→ch6
            pca = &_pcaLeft;
            base_ch = (leg_id - 3) * DOF_PER_LEG;
        }

        for (uint8_t j = 0; j < DOF_PER_LEG; j++) {
            uint16_t tick = angleToPWMTick(_angles[leg_id][j]);
            pca->setPWM(base_ch + j, 0, tick);
        }
    }
};

#endif // SERVO_MANAGER_H
