#pragma once
#include <math.h>

// RPM feedback, PWM output. Initial gains require bench tuning on the real car.
class WheelSpeed {
public:
    float filtered = 0, ramped = 0, integral = 0;
    unsigned noFeedbackMs = 0, wrongDirectionMs = 0;
    void reset(float rpm = 0) {
        filtered = rpm; ramped = integral = 0;
        noFeedbackMs = wrongDirectionMs = 0;
    }
    void observe(float rpm, float dt) {
        filtered += dt / (0.06f + dt) * (rpm - filtered);
    }
    int update(float target, float dt, int ticks, unsigned elapsed) {
        if (target == 0) { reset(filtered); return 0; }
        if (ramped * target < 0) { reset(filtered); return 0; }
        const float step = 100.0f * dt;
        ramped += fmaxf(-step, fminf(step, target - ramped));
        const float error = ramped - filtered;
        const float candidate = integral + 0.8f * error * dt;
        const float raw = 0.7f * ramped + 0.6f * error + candidate;
        if ((raw <= 100 && raw >= -100) || (raw > 100 && error < 0) || (raw < -100 && error > 0))
            integral = fmaxf(-100, fminf(100, candidate));
        float pwm = fmaxf(-100, fminf(100, 0.7f * ramped + 0.6f * error + integral));
        // No active reverse braking. Reversal is handled by the GPIO control loop.
        pwm = target > 0 ? fmaxf(0, pwm) : fminf(0, pwm);
        if (fabsf(pwm) >= 25 && ticks == 0) noFeedbackMs += elapsed;
        else noFeedbackMs = 0;
        if (ticks * target < 0 && fabsf(ramped) >= 10) wrongDirectionMs += elapsed;
        else wrongDirectionMs = 0;
        return lroundf(pwm);
    }
    bool failed() const { return noFeedbackMs >= 800 || wrongDirectionMs >= 200; }
};
