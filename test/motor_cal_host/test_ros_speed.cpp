#define main calibration_lock_main
#include "test_motor_lock.cpp"
#undef main
#include <limits>
void ros(double v, double w) {
    testLinear = v; testAngular = w; pendingRos = true; readRos();
}
void near(float a, float b) { assert(fabsf(a - b) < 0.01f); }
int main() {
    setup();
    ros(0.075, 0);
    assert(mode == Mode::Speed && rosOwnsMotion);
    near(target[0], 29.84155f); near(target[1], 29.84155f);
    ros(0.15, 0); near(target[0], 59.6831f); // Subsequent ROS commands must not be discarded.
    ros(0, 0.8); near(target[0], -20.05352f); near(target[1], 20.05352f);
    ros(0, -0.8); assert(target[0] > 0 && target[1] < 0);
    ros(-0.075, 0); near(target[0], -29.84155f);
    ros(1, 1); near(target[1], 120); near(target[0]/target[1], (1-.063f)/(1+.063f));
    ros(0, 0); assertStopped();
    ros(std::numeric_limits<double>::quiet_NaN(), 0); assertStopped();
    ros(0, std::numeric_limits<double>::infinity()); assertStopped();
    ros(11, 0); assertStopped();
    ros(0.075, 0); testAge = 500; ros(0.15, 0); assertStopped(); testAge = 0;
    ros(0.075, 0); testConnected = false; readRos(); assertStopped();
    testConnected = true; readRos(); assertStopped(); // Reconnect does not restore old target.
    ros(0.075, 0); testNow += 500; control(testNow); assertStopped();
    send("speed 30 0"); ros(0.15, 0); near(target[0], 30); near(target[1], 0);
    assert(!rosOwnsMotion);
    send("stop"); ros(0.075, 0); assert(rosOwnsMotion);
    send("imu calibrate"); ros(0.075, 0); assertStopped();
    send("imu cancel"); send("clear");
    trip("test"); ros(0.075, 0); assertStopped();
    float l, r;
    assert(!motion::twistToRpm(1, 1, 0, .126f, 120, l, r));
    std::cout << "ROS speed tests passed: kinematics, repeated commands, limits, invalid input, ownership, timeout, disconnect, locks\n";
}
