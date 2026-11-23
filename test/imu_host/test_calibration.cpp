#include "Arduino.h"
#include "Preferences.h"
#include "gyro_calibration.h"
#include "imu_calibration.h"
#include <cassert>
#include <iostream>
#include <limits>
Console Serial0;
uint32_t testMillis = 0;
namespace storage { std::vector<unsigned char> bytes; bool failWrite = false; }
ImuSample stationary() { return ImuSample{{0.13, -0.06, 10.15}, {0.0446, -0.0508, -0.0440}}; }
void collect(GyroCalibration &c, uint32_t base, bool vibration = false) {
    c.start(base);
    for (uint32_t dt = 0; dt <= 12000; dt += 20) {
        auto s = stationary();
        if (vibration) s.angularVelocity[0] += (dt / 20 % 2) ? 0.03 : -0.03;
        c.add(s, base + dt);
    }
}
void run() {
    const uint32_t start = testMillis;
    for (uint32_t dt = 0; dt <= 12000; dt += 20) {
        testMillis = start + dt;
        imuCalibrationTick(true);
        imuCalibrationSample(stationary());
    }
}
void corrected() {
    auto s = stationary();
    imuApplyBias(s);
    for (double value : s.angularVelocity) assert(std::fabs(value) < 1e-7);
    assert(s.acceleration[2] == 10.15); // Gravity untouched.
}
int main() {
    using State = GyroCalibration::State;
    GyroCalibration c;
    collect(c, 0);
    assert(c.state == State::Done && c.count == 501);
    assert(std::fabs(c.mean[0] - 0.0446) < 1e-10);
    collect(c, UINT32_MAX - 6000); // millis rollover.
    assert(c.state == State::Done);
    collect(c, 0, true);
    assert(c.state == State::Failed);
    c.start(0); c.tick(15001); assert(c.state == State::Failed);
    c.start(0); c.add(stationary(), 2000); c.add(stationary(), 2600);
    assert(c.state == State::Failed);
    c.start(0); auto bad = stationary(); bad.angularVelocity[0] = 0.3;
    c.add(bad, 2000); assert(c.state == State::Failed);
    c.start(0); bad = stationary(); bad.acceleration[0] = std::numeric_limits<double>::quiet_NaN();
    c.add(bad, 2000); assert(c.state == State::Failed);
    c.start(0);
    for (uint32_t dt = 2000; dt <= 12000; dt += 100) c.add(stationary(), dt);
    assert(c.state == State::Failed); // Insufficient sample rate.

    imuCalibrationBegin();
    assert(imuCalibrationRequest(ImuAction::Calibrate));
    assert(imuCalibrationBusy()); // Busy even before ROS task consumes request.
    assert(!imuCalibrationRequest(ImuAction::Calibrate));
    assert(!imuCalibrationRequest(ImuAction::Clear));
    imuCalibrationAbort("read error before queued start");
    assert(imuCalibrationBusy());
    run();
    assert(!imuCalibrationBusy() && storage::bytes.size() == 16);
    corrected();
    imuCalibrationBegin(); // Load the actual persisted blob again.
    corrected();
    const auto old = storage::bytes;
    assert(imuCalibrationRequest(ImuAction::Calibrate));
    imuCalibrationTick(true);
    assert(imuCalibrationRequest(ImuAction::Cancel));
    imuCalibrationTick(true);
    assert(!imuCalibrationBusy() && storage::bytes == old);
    assert(imuCalibrationRequest(ImuAction::Calibrate));
    imuCalibrationTick(false);
    assert(!imuCalibrationBusy() && storage::bytes == old);
    corrected();
    storage::failWrite = true;
    assert(imuCalibrationRequest(ImuAction::Calibrate)); run();
    assert(!imuCalibrationBusy() && storage::bytes == old);
    corrected();
    storage::failWrite = false;
    assert(imuCalibrationRequest(ImuAction::Clear)); imuCalibrationTick(true);
    auto s = stationary(); imuApplyBias(s);
    assert(s.angularVelocity[0] == stationary().angularVelocity[0]);
    std::cout << "Calibration tests passed: stationary, motion, timeout, rollover, cancel, persistence, write failure, gravity\n";
}
