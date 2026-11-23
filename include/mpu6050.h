#pragma once
#include <stdint.h>

struct ImuSample {
    double acceleration[3];
    double angularVelocity[3];
};

// All calls belong to the micro-ROS task; no I2C in the motor loop or ISR.
namespace mpu6050 {
bool begin();
enum class ReadResult { Sample, NotReady, Error };
ReadResult read(ImuSample &sample);
}
