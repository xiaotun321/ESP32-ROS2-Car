#pragma once
#include <cmath>
#include <stdint.h>
#include "mpu6050.h"

// Sensor-only stationarity checks cannot detect every slow, constant rotation.
class GyroCalibration {
public:
    enum class State { Idle, Collecting, Done, Failed };
    State state = State::Idle;
    const char *reason = "idle";
    uint32_t count = 0;
    double mean[6] = {}, m2[6] = {};
    void start(uint32_t now) {
        *this = GyroCalibration{};
        started = lastSample = now;
        state = State::Collecting;
        reason = "keep still";
    }
    void fail(const char *why) { state = State::Failed; reason = why; }
    void tick(uint32_t now) {
        if (state == State::Collecting && now - started > 15000) fail("sample timeout");
    }
    void add(const ImuSample &s, uint32_t now) {
        tick(now);
        if (state != State::Collecting || now - started < 2000) return;
        if (count && now - lastSample > 500) { fail("sample gap"); return; }
        lastSample = now;
        double norm2 = 0;
        for (int i = 0; i < 3; ++i) {
            if (!std::isfinite(s.angularVelocity[i]) || !std::isfinite(s.acceleration[i]) ||
                std::fabs(s.angularVelocity[i]) > 0.2) { fail("motion/invalid sample"); return; }
            norm2 += s.acceleration[i] * s.acceleration[i];
        }
        if (norm2 < 8.0 * 8.0 || norm2 > 12.0 * 12.0) { fail("acceleration out of range"); return; }
        ++count;
        for (int i = 0; i < 6; ++i) {
            const double value = i < 3 ? s.angularVelocity[i] : s.acceleration[i - 3];
            const double delta = value - mean[i];
            mean[i] += delta / count;
            m2[i] += delta * (value - mean[i]);
        }
        if (now - started < 12000) return;
        if (count < 450) { fail("too few samples"); return; }
        for (int i = 0; i < 6; ++i) {
            const double limit = i < 3 ? 0.01 : 0.15;
            if (m2[i] / (count - 1) > limit * limit) { fail("not stationary"); return; }
        }
        state = State::Done;
        reason = "done";
    }
private:
    uint32_t started = 0, lastSample = 0;
};
