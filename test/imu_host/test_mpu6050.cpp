#include "Arduino.h"
#include "Wire.h"
#include "mpu6050.h"
#include <cmath>
#include <iostream>
Console Serial0;
namespace fake {
std::array<uint8_t, 256> registers{};
uint8_t device = 0x68;
bool online = true, shortRead = false, beginOk = true;
int failRegister = -1;
}
void word(int reg, int value) {
    const uint16_t bits = static_cast<uint16_t>(value);
    fake::registers[reg] = bits >> 8;
    fake::registers[reg + 1] = bits & 255;
}
void near(double actual, double expected) { assert(std::abs(actual - expected) < 1e-9); }
int main() {
    using mpu6050::ReadResult;
    fake::beginOk = false;
    assert(!mpu6050::begin());
    fake::beginOk = true;
    assert(!mpu6050::begin()); // Wrong identity.
    fake::registers[0x75] = 0x68;
    assert(mpu6050::begin());
    assert(fake::registers[0x6B] == 1 && fake::registers[0x6C] == 0);
    assert(fake::registers[0x19] == 19 && fake::registers[0x1A] == 3);
    assert(fake::registers[0x1B] == 0 && fake::registers[0x1C] == 0);
    assert(fake::registers[0x38] == 1);
    fake::device = 0x69;
    assert(mpu6050::begin()); // AD0 high still reports WHO_AM_I=0x68.
    fake::failRegister = 0x1B;
    assert(!mpu6050::begin());
    fake::failRegister = -1;
    assert(mpu6050::begin());
    ImuSample sample{};
    sample.acceleration[0] = 123;
    assert(mpu6050::read(sample) == ReadResult::NotReady);
    near(sample.acceleration[0], 123);
    fake::registers[0x3A] = 1;
    word(0x3B, 16384); word(0x3D, -16384); word(0x3F, -32768);
    word(0x41, 22222); // Temperature must not appear in gyro axes.
    word(0x43, 131); word(0x45, -131); word(0x47, 32767);
    assert(mpu6050::read(sample) == ReadResult::Sample);
    near(sample.acceleration[0], 9.80665);
    near(sample.acceleration[1], -9.80665);
    near(sample.acceleration[2], -19.6133);
    const double radians = std::acos(-1.0) / 180.0;
    near(sample.angularVelocity[0], radians);
    near(sample.angularVelocity[1], -radians);
    near(sample.angularVelocity[2], 32767.0 / 131.0 * radians);
    fake::failRegister = 0x3B;
    assert(mpu6050::read(sample) == ReadResult::Error);
    near(sample.acceleration[0], 9.80665); // Never expose a partial sample.
    fake::failRegister = -1;
    fake::shortRead = true;
    assert(mpu6050::read(sample) == ReadResult::Error);
    fake::shortRead = false;
    fake::online = false;
    assert(mpu6050::read(sample) == ReadResult::Error);
    assert(!mpu6050::begin());
    fake::online = true;
    assert(mpu6050::begin());
    assert(mpu6050::read(sample) == ReadResult::Sample);
    std::cout << "MPU6050 tests passed: initialization, addresses, SI units, errors, recovery\n";
}
