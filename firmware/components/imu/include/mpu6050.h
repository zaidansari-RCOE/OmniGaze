#ifndef OMNIGAZE_MPU6050_H
#define OMNIGAZE_MPU6050_H

#include "esp_err.h"

namespace omnigaze {
namespace imu {

struct Vector3 {
    float x;
    float y;
    float z;
};

struct Reading {
    Vector3 accelerometer_g;
    Vector3 gyroscope_dps;
};

// The shared I2C bus must be initialized before calling initialize().
esp_err_t initialize();
esp_err_t read(Reading *out_reading);

} // namespace imu
} // namespace omnigaze

#endif // OMNIGAZE_MPU6050_H
