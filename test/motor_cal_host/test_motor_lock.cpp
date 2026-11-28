#include "Arduino.h"
#include "ros_agent.h"
#include "imu_calibration.h"
#include <cassert>
#include <cstring>
#include <iostream>
Console Serial0;
uint32_t testNow = 100;
int pinValues[50]{};
bool busy = false;
bool pendingRos = false;
bool testConnected = true;
double testLinear = 0.15, testAngular = 0;
uint32_t testAge = 0;
bool rosAgentBegin() { return true; }
bool rosAgentConnected() { return testConnected; }
bool rosAgentTakeCommand(RosCommand &c) {
    c = RosCommand{testLinear, testAngular, testNow - testAge};
    const bool wasPending = pendingRos; pendingRos = false; return wasPending;
}
bool imuCalibrationBusy() { return busy; }
bool imuCalibrationRequest(ImuAction a) {
    if (a == ImuAction::Calibrate) { if (busy) return false; busy = true; }
    if (a == ImuAction::Cancel) busy = false;
    return true;
}
#include "../../src/main.cpp"
void send(const char *s) { char line[96]; std::strcpy(line, s); command(line); }
void assertStopped() {
    assert(mode == Mode::Stopped && pinValues[config::STBY] == LOW);
    assert(target[0] == 0 && target[1] == 0 && output[0] == 0 && output[1] == 0);
}
int main() {
    setup();
    send("w"); testNow += 20; control(testNow);
    assert(mode == Mode::Pwm && pinValues[config::STBY] == HIGH);
    send("imu calibrate"); assertStopped(); assert(imuMotionLocked && busy);
    send("w"); assertStopped();
    send("pwm 80 80"); assertStopped();
    pendingRos = true; readRos(); assertStopped();
    send("clear"); assert(imuMotionLocked); assertStopped();
    busy = false; // Successful completion or failed calibration does not unlock motion.
    send("w"); assertStopped();
    send("clear"); assert(!imuMotionLocked); assertStopped();
    send("w"); assert(mode == Mode::Pwm);
    send("imu calibrate"); assertStopped();
    send("imu cancel"); assert(!busy && imuMotionLocked); assertStopped();
    send("clear"); assert(!imuMotionLocked); assertStopped();
    std::cout << "Motor calibration lock tests passed: UART/ROS blocked, no automatic restart, explicit release\n";
    return 0;
}
