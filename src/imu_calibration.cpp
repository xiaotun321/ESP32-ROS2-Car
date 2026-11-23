#include <Arduino.h>
#include <Preferences.h>
#include <atomic>
#include "imu_calibration.h"
#include "gyro_calibration.h"

namespace {
std::atomic<ImuAction> request{ImuAction::None};
std::atomic<bool> busy{false};
GyroCalibration calibration;
struct Record { uint32_t version; float bias[3]; };
static_assert(sizeof(Record) == 16, "NVS record layout changed");
Record current{1, {0, 0, 0}};
bool saved = false, active = false;

bool valid(const Record &r) {
    if (r.version != 1) return false;
    for (float b : r.bias) if (!std::isfinite(b) || std::fabs(b) > 0.2f) return false;
    return true;
}
bool save(const Record &r) {
    Preferences prefs;
    if (!prefs.begin("car-imu", false)) return false;
    const bool ok = prefs.putBytes("gyro-v1", &r, sizeof(r)) == sizeof(r);
    prefs.end();
    return ok;
}
void report() {
    Serial0.printf("IMU bias: saved=%d busy=%d samples=%lu rad/s=%.7f,%.7f,%.7f\n",
                   int(saved), int(busy.load()), (unsigned long)calibration.count,
                   current.bias[0], current.bias[1], current.bias[2]);
}
}

bool imuCalibrationRequest(ImuAction action) {
    if (action == ImuAction::None) return false;
    if (busy.load() && (action == ImuAction::Calibrate || action == ImuAction::Clear)) return false;
    // Reserve the busy flag before delivering the request to the other core.
    if (action == ImuAction::Calibrate) busy.store(true);
    ImuAction expected = ImuAction::None;
    if (request.compare_exchange_strong(expected, action)) return true;
    if (action == ImuAction::Calibrate) busy.store(false);
    return false;
}
bool imuCalibrationBusy() { return busy.load(); }

void imuCalibrationBegin() {
    Preferences prefs;
    if (prefs.begin("car-imu", true)) {
        Record record{};
        if (prefs.getBytesLength("gyro-v1") == sizeof(record) &&
            prefs.getBytes("gyro-v1", &record, sizeof(record)) == sizeof(record) && valid(record)) {
            current = record;
            saved = true;
        }
        prefs.end();
    }
    report();
}
void imuCalibrationAbort(const char *reason) {
    if (!active) return;
    active = false;
    calibration.fail(reason);
    Serial0.printf("IMU calibration failed: %s; old bias kept; motors locked until clear\n", reason);
    busy.store(false);
}
void imuCalibrationTick(bool connected) {
    const auto action = request.exchange(ImuAction::None);
    if (action == ImuAction::Calibrate) {
        active = true;
        calibration.start(millis());
        Serial0.println("IMU calibration: keep still, settle 2 s + collect 10 s; motors locked");
    } else if (action == ImuAction::Status) {
        report();
    } else if (action == ImuAction::Cancel) {
        imuCalibrationAbort("cancelled");
    } else if (action == ImuAction::Clear) {
        const Record zero{1, {0, 0, 0}};
        if (save(zero)) {
            current = zero;
            saved = true;
            Serial0.println("IMU bias cleared and saved");
        } else Serial0.println("IMU bias clear failed: NVS write; old bias kept");
    }
    // Start requests are only consumed by this task; do not abort a pending one.
    if (active) {
        if (!connected) { imuCalibrationAbort("Agent disconnected"); return; }
        calibration.tick(millis());
        if (calibration.state == GyroCalibration::State::Failed) imuCalibrationAbort(calibration.reason);
    }
}
void imuCalibrationSample(const ImuSample &sample) {
    if (!active) return;
    calibration.add(sample, millis());
    if (calibration.state == GyroCalibration::State::Failed) {
        imuCalibrationAbort(calibration.reason);
    } else if (calibration.state == GyroCalibration::State::Done) {
        Record next{1, {0, 0, 0}};
        for (int i = 0; i < 3; ++i) next.bias[i] = calibration.mean[i];
        if (!valid(next) || !save(next)) { imuCalibrationAbort("NVS write/invalid bias"); return; }
        current = next;
        saved = true;
        active = false;
        busy.store(false);
        Serial0.println("IMU calibration OK: saved; motors locked until clear");
        report();
    }
}
void imuApplyBias(ImuSample &sample) {
    for (int i = 0; i < 3; ++i) sample.angularVelocity[i] -= current.bias[i];
}
