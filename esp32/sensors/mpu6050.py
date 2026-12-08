"""MicroPython driver for the OmniGaze MPU6050 accelerometer and gyroscope."""

from machine import I2C, Pin
from time import sleep_ms

from config import I2C_SDA_PIN, I2C_SCL_PIN, MPU6050_I2C_ADDRESS


# MPU6050 register addresses.
_REG_SMPLRT_DIV = 0x19
_REG_CONFIG = 0x1A
_REG_GYRO_CONFIG = 0x1B
_REG_ACCEL_CONFIG = 0x1C
_REG_ACCEL_XOUT_H = 0x3B
_REG_GYRO_XOUT_H = 0x43
_REG_PWR_MGMT_1 = 0x6B
_REG_WHO_AM_I = 0x75

_EXPECTED_WHO_AM_I = 0x68
_ACCEL_COUNTS_PER_G = 16384.0  # +/-2 g range
_GYRO_COUNTS_PER_DPS = 131.0  # +/-250 degrees/second range
_I2C_FREQUENCY_HZ = 100000


class MPU6050Error(Exception):
    """Raised when the MPU6050 is unavailable or returns an invalid identity."""


def create_i2c_bus(bus_id=0, frequency=_I2C_FREQUENCY_HZ):
    """Create the shared I2C bus using the board pins from config.py.

    Call this explicitly once, then share the returned I2C object with drivers
    for other devices on the same bus.
    """
    return I2C(
        bus_id,
        scl=Pin(I2C_SCL_PIN),
        sda=Pin(I2C_SDA_PIN),
        freq=frequency,
    )


class MPU6050:
    """MPU6050 device using an existing MicroPython I2C bus."""

    def __init__(self, i2c, address=MPU6050_I2C_ADDRESS):
        if i2c is None:
            raise ValueError("An initialized machine.I2C bus is required")
        self.i2c = i2c
        self.address = address
        self._initialized = False

    def _read_registers(self, register, length):
        try:
            return self.i2c.readfrom_mem(self.address, register, length)
        except OSError as exc:
            raise MPU6050Error("I2C read failed: {}".format(exc))

    def _write_register(self, register, value):
        try:
            self.i2c.writeto_mem(self.address, register, bytes((value,)))
        except OSError as exc:
            raise MPU6050Error("I2C write failed: {}".format(exc))

    @staticmethod
    def _signed_word(data, offset):
        value = (data[offset] << 8) | data[offset + 1]
        if value & 0x8000:
            value -= 0x10000
        return value

    def initialize(self):
        """Verify WHO_AM_I, wake the sensor, and configure its measurement ranges.

        Raises MPU6050Error if I2C communication fails or the identity does not
        match an MPU6050. The caller must initialize the shared I2C bus first.
        """
        self._initialized = False
        identity = self._read_registers(_REG_WHO_AM_I, 1)[0]
        if identity != _EXPECTED_WHO_AM_I:
            raise MPU6050Error(
                "WHO_AM_I mismatch: expected 0x{:02X}, got 0x{:02X}".format(
                    _EXPECTED_WHO_AM_I, identity
                )
            )

        # Wake the device and select the X-gyro PLL clock.
        self._write_register(_REG_PWR_MGMT_1, 0x01)
        sleep_ms(100)

        # DLPF_CFG=3: approximately 42 Hz gyro and 44 Hz accelerometer bandwidth.
        self._write_register(_REG_CONFIG, 0x03)
        # DLPF-enabled gyro output is 1 kHz; divider 7 gives a 125 Hz sample rate.
        self._write_register(_REG_SMPLRT_DIV, 0x07)
        # FS_SEL=0 selects +/-250 degrees/second; AFS_SEL=0 selects +/-2 g.
        self._write_register(_REG_GYRO_CONFIG, 0x00)
        self._write_register(_REG_ACCEL_CONFIG, 0x00)

        self._initialized = True
        return True

    def read_accelerometer(self):
        """Return (X, Y, Z) acceleration in g."""
        if not self._initialized:
            raise MPU6050Error("Call initialize() before reading the sensor")

        data = self._read_registers(_REG_ACCEL_XOUT_H, 6)
        return (
            self._signed_word(data, 0) / _ACCEL_COUNTS_PER_G,
            self._signed_word(data, 2) / _ACCEL_COUNTS_PER_G,
            self._signed_word(data, 4) / _ACCEL_COUNTS_PER_G,
        )

    def read_gyroscope(self):
        """Return (X, Y, Z) angular velocity in degrees per second."""
        if not self._initialized:
            raise MPU6050Error("Call initialize() before reading the sensor")

        data = self._read_registers(_REG_GYRO_XOUT_H, 6)
        return (
            self._signed_word(data, 0) / _GYRO_COUNTS_PER_DPS,
            self._signed_word(data, 2) / _GYRO_COUNTS_PER_DPS,
            self._signed_word(data, 4) / _GYRO_COUNTS_PER_DPS,
        )

