"""Standalone MicroPython test loop for the OmniGaze MPU6050."""

import sys
from time import sleep_ms

# Support either the repository-style /esp32 tree or files copied to the
# MicroPython filesystem root (/config.py and /sensors/mpu6050.py).
for module_path in ("/esp32", "/esp32/sensors", "/sensors"):
    if module_path not in sys.path:
        sys.path.append(module_path)

try:
    from mpu6050 import MPU6050, MPU6050Error, create_i2c_bus
except ImportError as exc:
    print("MPU6050 driver import failed: {}".format(exc))
    print("Copy esp32/config.py and esp32/sensors/mpu6050.py to the device.")
    raise


def main():
    try:
        i2c = create_i2c_bus()
        sensor = MPU6050(i2c)
        sensor.initialize()
    except (MPU6050Error, OSError, ValueError) as exc:
        print("MPU6050 initialization failed: {}".format(exc))
        return
    except Exception as exc:
        print("I2C bus setup failed: {}".format(exc))
        return

    print("MPU6050 initialized. Press Ctrl-C to stop.")

    try:
        while True:
            try:
                accel_x, accel_y, accel_z = sensor.read_accelerometer()
                gyro_x, gyro_y, gyro_z = sensor.read_gyroscope()

                print(
                    "Accelerometer (g): X={:.3f}, Y={:.3f}, Z={:.3f}".format(
                        accel_x, accel_y, accel_z
                    )
                )
                print(
                    "Gyroscope (deg/s): X={:.3f}, Y={:.3f}, Z={:.3f}".format(
                        gyro_x, gyro_y, gyro_z
                    )
                )
            except (MPU6050Error, OSError) as exc:
                print("MPU6050 communication error: {}".format(exc))

            sleep_ms(500)
    except KeyboardInterrupt:
        print("MPU6050 test stopped.")


if __name__ == "__main__":
    main()
