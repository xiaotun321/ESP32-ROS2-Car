#define main calibration_lock_main
#include "test_motor_lock.cpp"
#undef main
void step(int leftTicks, int rightTicks) {
    encoders[0].ticks += leftTicks; encoders[1].ticks += rightTicks;
    testNow += 20; control(testNow);
}
int main() {
    setup();
    // Observed positive-drive electrical phase order differs between wheels.
    const int phases[2][4] = {{2, 3, 1, 0}, {1, 3, 2, 0}};
    for (int wheel = 0; wheel < 2; ++wheel) {
        auto &encoder = encoders[wheel];
        encoder.ticks = 0; encoder.state = 0;
        for (int phase : phases[wheel]) {
            pinValues[encoder.a] = (phase >> 1) & 1;
            pinValues[encoder.b] = phase & 1;
            encoderInterrupt(&encoder);
        }
        assert(encoder.ticks == 4);
        encoder.ticks = 0;
    }
    send("speed 30 0");
    assert(mode == Mode::Speed);
    pendingRos = true; readRos(); assert(mode == Mode::Speed && target[1] == 0);
    for (int i = 0; i < 15; ++i) { send("speed 30 0"); step(5, 0); }
    assert(output[0] >= 0 && output[0] <= 100 && output[1] == 0);
    send("speed -30 0"); step(0, 0); assert(output[0] == 0);
    step(-5, 0); assert(output[0] <= 0);
    send("imu calibrate"); assertStopped();
    send("speed 30 30"); assertStopped();
    send("imu cancel"); send("clear");
    send("speed 121 0"); assertStopped();
    send("speed 30 0");
    for (int i = 0; i < 26; ++i) step(0, 0);
    assertStopped(); // Command watchdog.
    for (int i = 0; i < 100 && !fault; ++i) { send("speed 60 0"); step(0, 0); }
    assert(fault && !strcmp(fault, "encoder_no_feedback")); assertStopped();
    send("clear");
    for (int i = 0; i < 50 && !fault; ++i) { send("speed 30 0"); step(-8, 0); }
    assert(fault && !strcmp(fault, "encoder_direction")); assertStopped();
    send("clear");
    encoders[0].ticks = previousCounts[0] = UINT32_MAX - 2;
    step(5, 0); assert(measured[0] == 250); // Encoder counter rollover.
    WheelSpeed loop;
    float plant = 0;
    for (int i = 0; i < 600; ++i) {
        loop.observe(plant, 0.02f);
        const int pwm = loop.update(60, 0.02f, 10, 20);
        assert(pwm >= 0 && pwm <= 100);
        plant += 0.08f * (1.2f * pwm - plant);
    }
    assert(fabsf(plant - 60) < 3);
    const int before = loop.update(60, 0.02f, 10, 20);
    loop.observe(20, 0.06f);
    assert(loop.update(60, 0.02f, 5, 20) > before);
    for (int i = 0; i < 2000; ++i) loop.update(120, 0.02f, 10, 20);
    assert(fabsf(loop.integral) <= 100);
    assert(loop.update(0, 0.02f, 0, 20) == 0 && loop.integral == 0);
    std::cout << "Wheel speed tests passed: feedback, convergence, limits, reversal, watchdog, encoder faults, IMU lock\n";
}
