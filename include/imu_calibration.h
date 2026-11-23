#pragma once
#include "mpu6050.h"
enum class ImuAction { None, Calibrate, Status, Clear, Cancel };
// Command ingress from Arduino loop; all sampling/storage belongs to ROS task.
bool imuCalibrationRequest(ImuAction action);
bool imuCalibrationBusy();
void imuCalibrationBegin();
void imuCalibrationTick(bool connected);
void imuCalibrationSample(const ImuSample &sample);
void imuCalibrationAbort(const char *reason);
void imuApplyBias(ImuSample &sample);
