#include <Arduino.h>
#include <Wire.h>
#include <initializer_list>
#include "mpu6050.h"
#include "robot_config.h"

namespace {
TwoWire bus(0);
uint8_t address = 0;
bool busReady = false;

bool writeRegister(uint8_t reg, uint8_t value) {
    bus.beginTransmission(address);
    bus.write(reg);
    bus.write(value);
    return bus.endTransmission(true) == 0;
}
bool readRegisters(uint8_t reg, uint8_t *data, size_t size) {
    bus.beginTransmission(address);
    bus.write(reg);
    if (bus.endTransmission(false) != 0) return false;
    if (bus.requestFrom(address, size, true) != size) return false;
    for (size_t i = 0; i < size; ++i) data[i] = bus.read();
    return true;
}
int signedWord(const uint8_t *data) {
    const int value = (int(data[0]) << 8) | data[1];
    return value >= 32768 ? value - 65536 : value;
}
}

bool mpu6050::begin() {
    if (!busReady) {
        busReady = bus.begin(config::IMU_SDA, config::IMU_SCL, 400000);
        if (!busReady) return false;
        bus.setTimeOut(10);
    }
    uint8_t identity = 0;
    bool found = false;
    for (uint8_t candidate : {uint8_t(0x68), uint8_t(0x69)}) {
        address = candidate;
        if (readRegisters(0x75, &identity, 1) && identity == 0x68) {
            found = true;
            break;
        }
    }
    if (!found || !writeRegister(0x6B, 0x80)) return false;
    delay(100); // Device reset; this task does not own motor GPIO.
    if (!writeRegister(0x6B, 0x01) || // Wake, PLL with X gyro reference.
        !writeRegister(0x6C, 0x00) || // Enable all axes.
        !writeRegister(0x1A, 0x03) || // DLPF: accel 44 Hz, gyro 42 Hz.
        !writeRegister(0x19, 19) ||   // 1 kHz / (19 + 1) = 50 Hz.
        !writeRegister(0x1B, 0x00) || // Gyro +/-250 degrees/s.
        !writeRegister(0x1C, 0x00) || // Accel +/-2 g.
        !writeRegister(0x38, 0x01)) return false; // Data-ready enabled; poll status, no GPIO ISR.
    delay(30);
    Serial0.printf("MPU6050 ready: address=0x%02x SDA=%d SCL=%d, 50 Hz\n",
                   address, config::IMU_SDA, config::IMU_SCL);
    return true;
}

mpu6050::ReadResult mpu6050::read(ImuSample &sample) {
    uint8_t status = 0;
    if (!readRegisters(0x3A, &status, 1)) return ReadResult::Error;
    if (!(status & 0x01)) return ReadResult::NotReady;
    uint8_t raw[14];
    if (!readRegisters(0x3B, raw, sizeof(raw))) return ReadResult::Error;
    constexpr double accelScale = 9.80665 / 16384.0;
    constexpr double gyroScale = 3.14159265358979323846 / (180.0 * 131.0);
    for (int axis = 0; axis < 3; ++axis) {
        sample.acceleration[axis] = signedWord(raw + axis * 2) * accelScale;
        sample.angularVelocity[axis] = signedWord(raw + 8 + axis * 2) * gyroScale;
    }
    return ReadResult::Sample;
}
