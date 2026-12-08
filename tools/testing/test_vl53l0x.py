"""Standalone VL53L0X test loop for OmniGaze on ESP32 MicroPython."""

import sys
from time import sleep_ms

# Support the repository-style /esp32 tree and files copied to the device root.
for module_path in ("/esp32", "/esp32/sensors", "/sensors"):
    if module_path not in sys.path:
        sys.path.append(module_path)

try:
    from mpu6050 import create_i2c_bus
    from vl53l0x import (
        DEFAULT_SENSOR_1_ADDRESS,
        DEFAULT_SENSOR_2_ADDRESS,
        VL53L0XError,
        initialize_two_sensors,
    )
except ImportError as exc:
    print("VL53L0X test import failed: {}".format(exc))
    print(
        "Copy esp32/config.py, esp32/sensors/mpu6050.py, and "
        "esp32/sensors/vl53l0x.py to the device."
    )
    raise


def main():
    try:
        # Create one shared I2C object for both distance sensors.
        i2c = create_i2c_bus()
        sensor_1, sensor_2 = initialize_two_sensors(
            i2c,
            address_1=DEFAULT_SENSOR_1_ADDRESS,
            address_2=DEFAULT_SENSOR_2_ADDRESS,
        )
    except KeyboardInterrupt:
        print("VL53L0X initialization interrupted.")
        return
    except (VL53L0XError, OSError, ValueError) as exc:
        print("VL53L0X initialization failed: {}".format(exc))
        return
    except Exception as exc:
        print("I2C bus setup failed: {}".format(exc))
        return

    print(
        "VL53L0X sensors initialized at 0x{:02X} and 0x{:02X}. "
        "Press Ctrl-C to stop.".format(sensor_1.address, sensor_2.address)
    )

    try:
        while True:
            try:
                distance_1 = sensor_1.read_distance_mm()
                print("VL53L0X #1 (0x{:02X}): {} mm".format(
                    sensor_1.address, distance_1
                ))
            except (VL53L0XError, OSError) as exc:
                print("VL53L0X #1 communication error: {}".format(exc))

            try:
                distance_2 = sensor_2.read_distance_mm()
                print("VL53L0X #2 (0x{:02X}): {} mm".format(
                    sensor_2.address, distance_2
                ))
            except (VL53L0XError, OSError) as exc:
                print("VL53L0X #2 communication error: {}".format(exc))

            sleep_ms(500)
    except KeyboardInterrupt:
        print("VL53L0X test stopped.")


if __name__ == "__main__":
    main()
