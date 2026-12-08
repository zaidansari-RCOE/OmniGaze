"""MicroPython driver for two VL53L0X sensors on OmniGaze's shared I2C bus.

The startup sequence follows the ST VL53L0X API flow as adapted by the
Pololu VL53L0X driver and the MicroPython_VL53L0X implementation. In
particular, it performs reference-SPAD setup and both required reference
calibrations; changing the I2C address alone is not sufficient.

Create the shared machine.I2C object elsewhere and pass it to each instance.
No sensor or GPIO is initialized merely by importing this module.
"""

from machine import Pin
from time import sleep_ms, ticks_ms, ticks_diff

from config import VL53L0X_1_XSHUT_PIN, VL53L0X_2_XSHUT_PIN


DEFAULT_I2C_ADDRESS = 0x29
DEFAULT_SENSOR_1_ADDRESS = 0x30
DEFAULT_SENSOR_2_ADDRESS = 0x31

_REG_SYSRANGE_START = 0x00
_REG_SYSTEM_SEQUENCE_CONFIG = 0x01
_REG_SYSTEM_INTERRUPT_CONFIG_GPIO = 0x0A
_REG_SYSTEM_INTERRUPT_CLEAR = 0x0B
_REG_RESULT_INTERRUPT_STATUS = 0x13
_REG_RESULT_RANGE_STATUS = 0x14
_REG_RESULT_RANGE_MM = 0x1E
_REG_MSRC_CONFIG_CONTROL = 0x60
_REG_PRE_RANGE_CONFIG_VCSEL_PERIOD = 0x50
_REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD = 0x70
_REG_MSRC_CONFIG_TIMEOUT_MACROP = 0x46
_REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI = 0x51
_REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI = 0x71
_REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT = 0x44
_REG_GPIO_HV_MUX_ACTIVE_HIGH = 0x84
_REG_IDENTIFICATION_MODEL_ID = 0xC0
_REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0 = 0xB0
_REG_GLOBAL_CONFIG_REF_EN_START_SELECT = 0xB6
_REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD = 0x4E
_REG_DYNAMIC_SPAD_REF_EN_START_OFFSET = 0x4F

_EXPECTED_MODEL_ID = 0xEE
_EXPECTED_MODULE_TYPE = 0xAA
_EXPECTED_REVISION_ID = 0x10
_DEFAULT_IO_TIMEOUT_MS = 2000
_DEFAULT_RANGE_TIMEOUT_MS = 1000


def _decode_timeout(value):
    """Decode the sensor's (LSByte * 2**MSByte) + 1 timeout format."""
    ls_byte = value & 0xFF
    ms_byte = (value >> 8) & 0xFF
    return (ls_byte << ms_byte) + 1


def _encode_timeout(timeout_mclks):
    """Encode a macro-clock timeout into the sensor's compact format."""
    timeout_mclks = int(timeout_mclks)
    if timeout_mclks <= 0:
        return 0
    ls_byte = timeout_mclks - 1
    ms_byte = 0
    while ls_byte > 0xFF:
        ls_byte >>= 1
        ms_byte += 1
    return ((ms_byte << 8) | (ls_byte & 0xFF)) & 0xFFFF


def _timeout_mclks_to_us(timeout_mclks, vcsel_period_pclks):
    macro_period_ns = ((2304 * vcsel_period_pclks * 1655) + 500) // 1000
    return ((timeout_mclks * macro_period_ns) + macro_period_ns // 2) // 1000


def _timeout_us_to_mclks(timeout_us, vcsel_period_pclks):
    macro_period_ns = ((2304 * vcsel_period_pclks * 1655) + 500) // 1000
    return ((timeout_us * 1000) + macro_period_ns // 2) // macro_period_ns


class VL53L0XError(Exception):
    """Raised when a VL53L0X operation fails or returns invalid range data."""


class VL53L0X:
    """One VL53L0X connected to an already initialized shared I2C bus.

    Keep every other VL53L0X on the same bus in XSHUT-low state while
    initializing this instance. ``new_address`` is a 7-bit I2C address. The
    address change is volatile, so repeat initialization and reassignment on
    every power-up.
    """

    def __init__(self, i2c, xshut_pin, io_timeout_ms=_DEFAULT_IO_TIMEOUT_MS):
        if i2c is None:
            raise ValueError("An initialized shared machine.I2C bus is required")
        if xshut_pin not in (VL53L0X_1_XSHUT_PIN, VL53L0X_2_XSHUT_PIN):
            raise ValueError("xshut_pin must be one of the configured VL53L0X pins")
        if type(io_timeout_ms) is not int or io_timeout_ms <= 0:
            raise ValueError("io_timeout_ms must be a finite positive integer")

        self.i2c = i2c
        self.xshut_pin_number = xshut_pin
        self.io_timeout_ms = io_timeout_ms
        self.address = DEFAULT_I2C_ADDRESS
        self._xshut = None
        self._stop_variable = 0
        self._initialized = False

    @staticmethod
    def _validate_address(address):
        if not isinstance(address, int) or address < 0x08 or address > 0x77:
            raise ValueError("I2C address must be a valid 7-bit address (0x08-0x77)")

    def _write_u8(self, register, value):
        data = bytes((register & 0xFF, value & 0xFF))
        try:
            acknowledged = self.i2c.writeto(self.address, data)
            if acknowledged != len(data):
                raise VL53L0XError(
                    "I2C write to 0x{:02X} acknowledged {}/{} bytes".format(
                        self.address, acknowledged, len(data)
                    )
                )
        except OSError as exc:
            raise VL53L0XError("I2C write to 0x{:02X} failed: {}".format(
                self.address, exc
            ))

    def _read_u8(self, register):
        buffer = bytearray(1)
        try:
            self.i2c.writeto(self.address, bytes((register & 0xFF,)))
            self.i2c.readfrom_into(self.address, buffer)
        except OSError as exc:
            raise VL53L0XError("I2C read from 0x{:02X} failed: {}".format(
                self.address, exc
            ))
        return buffer[0]

    def _read_u16(self, register):
        buffer = bytearray(2)
        try:
            self.i2c.writeto(self.address, bytes((register & 0xFF,)))
            self.i2c.readfrom_into(self.address, buffer)
        except OSError as exc:
            raise VL53L0XError("I2C read from 0x{:02X} failed: {}".format(
                self.address, exc
            ))
        return (buffer[0] << 8) | buffer[1]

    def _read_bytes(self, register, length):
        buffer = bytearray(length)
        try:
            self.i2c.writeto(self.address, bytes((register & 0xFF,)))
            self.i2c.readfrom_into(self.address, buffer)
        except OSError as exc:
            raise VL53L0XError("I2C read from 0x{:02X} failed: {}".format(
                self.address, exc
            ))
        return buffer

    def _write_bytes(self, register, values):
        data = bytearray(1 + len(values))
        data[0] = register & 0xFF
        data[1:] = values
        try:
            acknowledged = self.i2c.writeto(self.address, data)
            if acknowledged != len(data):
                raise VL53L0XError(
                    "I2C write to 0x{:02X} acknowledged {}/{} bytes".format(
                        self.address, acknowledged, len(data)
                    )
                )
        except OSError as exc:
            raise VL53L0XError("I2C write to 0x{:02X} failed: {}".format(
                self.address, exc
            ))

    def _wait_for_register(self, register, mask, expected, timeout_ms, message):
        start = ticks_ms()
        while True:
            value = self._read_u8(register) & mask
            ready = value != 0 if expected is None else value == expected
            if ready:
                return
            if timeout_ms and ticks_diff(ticks_ms(), start) >= timeout_ms:
                raise VL53L0XError(message)
            sleep_ms(1)

    def _write_u16(self, register, value):
        self._write_bytes(register, bytes(((value >> 8) & 0xFF, value & 0xFF)))

    def _get_sequence_step_enables(self):
        sequence = self._read_u8(_REG_SYSTEM_SEQUENCE_CONFIG)
        return (
            bool(sequence & 0x10),  # TCC
            bool(sequence & 0x08),  # DSS
            bool(sequence & 0x04),  # MSRC
            bool(sequence & 0x40),  # pre-range
            bool(sequence & 0x80),  # final-range
        )

    def _get_sequence_step_timeouts(self, pre_range_enabled):
        pre_period = ((self._read_u8(_REG_PRE_RANGE_CONFIG_VCSEL_PERIOD) + 1) & 0xFF) << 1
        msrc_mclks = (self._read_u8(_REG_MSRC_CONFIG_TIMEOUT_MACROP) + 1) & 0xFF
        msrc_us = _timeout_mclks_to_us(msrc_mclks, pre_period)
        pre_mclks = _decode_timeout(
            self._read_u16(_REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI)
        )
        pre_us = _timeout_mclks_to_us(pre_mclks, pre_period)
        final_period = ((self._read_u8(_REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD) + 1) & 0xFF) << 1
        final_mclks = _decode_timeout(
            self._read_u16(_REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI)
        )
        if pre_range_enabled:
            final_mclks -= pre_mclks
        final_us = _timeout_mclks_to_us(final_mclks, final_period)
        return msrc_us, pre_us, final_us, final_period, pre_mclks

    def _get_measurement_timing_budget(self):
        # ST/Pololu sequence-step overhead accounting (microseconds).
        budget = 1910 + 960
        tcc, dss, msrc, pre_range, final_range = self._get_sequence_step_enables()
        msrc_us, pre_us, final_us, _, _ = self._get_sequence_step_timeouts(pre_range)
        if tcc:
            budget += msrc_us + 590
        if dss:
            budget += 2 * (msrc_us + 690)
        elif msrc:
            budget += msrc_us + 660
        if pre_range:
            budget += pre_us + 660
        if final_range:
            budget += final_us + 550
        return budget

    def _set_measurement_timing_budget(self, budget_us):
        used = 1320 + 960
        tcc, dss, msrc, pre_range, final_range = self._get_sequence_step_enables()
        msrc_us, pre_us, _, final_period, pre_mclks = self._get_sequence_step_timeouts(pre_range)
        if tcc:
            used += msrc_us + 590
        if dss:
            used += 2 * (msrc_us + 690)
        elif msrc:
            used += msrc_us + 660
        if pre_range:
            used += pre_us + 660
        if final_range:
            used += 550
        if used > budget_us:
            raise VL53L0XError("VL53L0X timing budget is too small")
        final_mclks = _timeout_us_to_mclks(budget_us - used, final_period)
        if pre_range:
            final_mclks += pre_mclks
        self._write_u16(
            _REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI,
            _encode_timeout(final_mclks),
        )

    def _get_spad_info(self):
        """Run ST's hidden-register sequence to read the reference SPAD data."""
        for register, value in ((0x80, 0x01), (0xFF, 0x01),
                                (0x00, 0x00), (0xFF, 0x06)):
            self._write_u8(register, value)
        self._write_u8(0x83, self._read_u8(0x83) | 0x04)

        for register, value in ((0xFF, 0x07), (0x81, 0x01), (0x80, 0x01),
                                (0x94, 0x6B), (0x83, 0x00)):
            self._write_u8(register, value)

        self._wait_for_register(
            0x83, 0xFF, None, self.io_timeout_ms,
            "Timed out waiting for reference SPAD information",
        )
        count_and_aperture = self._read_u8(0x92)
        count = count_and_aperture & 0x7F
        is_aperture = bool(count_and_aperture & 0x80)

        for register, value in ((0x81, 0x00), (0xFF, 0x06)):
            self._write_u8(register, value)
        self._write_u8(0x83, self._read_u8(0x83) & ~0x04)
        for register, value in ((0xFF, 0x01), (0x00, 0x01),
                                (0xFF, 0x00), (0x80, 0x00)):
            self._write_u8(register, value)
        return count, is_aperture

    def _configure_reference_spads(self, spad_count, spad_is_aperture):
        # Read the factory reference-SPAD enable map from registers 0xB0-0xB5.
        spad_map = self._read_bytes(_REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, 6)
        for register, value in (
            (0xFF, 0x01),
            (_REG_DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00),
            (_REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C),
            (0xFF, 0x00),
            (_REG_GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4),
        ):
            self._write_u8(register, value)

        # Aperture SPADs occupy the first 12 entries and must remain disabled.
        first_spad = 12 if spad_is_aperture else 0
        enabled = 0
        for index in range(48):
            byte_index = index >> 3
            bit_mask = 1 << (index & 7)
            if index < first_spad or enabled >= spad_count:
                spad_map[byte_index] &= ~bit_mask
            elif spad_map[byte_index] & bit_mask:
                enabled += 1
        self._write_bytes(_REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, spad_map)

    def _perform_reference_calibration(self, vhv_init_byte):
        self._write_u8(_REG_SYSRANGE_START, 0x01 | (vhv_init_byte & 0xFF))
        self._wait_for_register(
            _REG_RESULT_INTERRUPT_STATUS, 0x07, None,
            self.io_timeout_ms,
            "Timed out during VL53L0X reference calibration",
        )
        self._write_u8(_REG_SYSTEM_INTERRUPT_CLEAR, 0x01)
        self._write_u8(_REG_SYSRANGE_START, 0x00)

    def _verify_identity(self):
        identity = (
            self._read_u8(0xC0),
            self._read_u8(0xC1),
            self._read_u8(0xC2),
        )
        expected = (_EXPECTED_MODEL_ID, _EXPECTED_MODULE_TYPE, _EXPECTED_REVISION_ID)
        if identity != expected:
            raise VL53L0XError(
                "Unexpected VL53L0X identity: expected {}, got {}".format(
                    tuple("0x{:02X}".format(value) for value in expected),
                    tuple("0x{:02X}".format(value) for value in identity),
                )
            )

    def initialize(self, new_address=None):
        """Release this sensor from XSHUT, configure it, and optionally re-address it.

        The device is expected to respond at its default address, 0x29, when
        released. Hold any other sensor on this bus in XSHUT while this runs.
        Raises VL53L0XError for bus, identity, calibration, or timeout failures.
        """
        if new_address is not None:
            self._validate_address(new_address)
        self._initialized = False
        self.address = DEFAULT_I2C_ADDRESS

        try:
            if self._xshut is None:
                self._xshut = Pin(self.xshut_pin_number, Pin.OUT)
            self._xshut.value(0)
            sleep_ms(10)
            self._xshut.value(1)
            sleep_ms(10)

            self._verify_identity()

            # Data initialization: enter the private register page, save the
            # stop variable, then restore normal register access.
            for register, value in ((0x88, 0x00), (0x80, 0x01),
                                    (0xFF, 0x01), (0x00, 0x00)):
                self._write_u8(register, value)
            self._stop_variable = self._read_u8(0x91)
            for register, value in ((0x00, 0x01), (0xFF, 0x00), (0x80, 0x00)):
                self._write_u8(register, value)

            # Enable the standard signal-rate checks and use the vendor
            # recommended 0.25 MCPS final-range signal-rate limit.
            self._write_u8(
                _REG_MSRC_CONFIG_CONTROL,
                self._read_u8(_REG_MSRC_CONFIG_CONTROL) | 0x12,
            )
            self._write_u16(_REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT, 0x0020)

            # Perform reference-SPAD discovery and apply the factory map.
            self._write_u8(_REG_SYSTEM_SEQUENCE_CONFIG, 0xFF)
            spad_count, spad_is_aperture = self._get_spad_info()
            if spad_count <= 0 or spad_count > 48:
                raise VL53L0XError("Invalid reference SPAD count: {}".format(spad_count))
            self._configure_reference_spads(spad_count, spad_is_aperture)

            # ST/Pololu tuning settings for standard VL53L0X ranging mode.
            tuning_settings = (
                (0xFF, 0x01), (0x00, 0x00), (0xFF, 0x00), (0x09, 0x00),
                (0x10, 0x00), (0x11, 0x00), (0x24, 0x01), (0x25, 0xFF),
                (0x75, 0x00), (0xFF, 0x01), (0x4E, 0x2C), (0x48, 0x00),
                (0x30, 0x20), (0xFF, 0x00), (0x30, 0x09), (0x54, 0x00),
                (0x31, 0x04), (0x32, 0x03), (0x40, 0x83), (0x46, 0x25),
                (0x60, 0x00), (0x27, 0x00), (0x50, 0x06), (0x51, 0x00),
                (0x52, 0x96), (0x56, 0x08), (0x57, 0x30), (0x61, 0x00),
                (0x62, 0x00), (0x64, 0x00), (0x65, 0x00), (0x66, 0xA0),
                (0xFF, 0x01), (0x22, 0x32), (0x47, 0x14), (0x49, 0xFF),
                (0x4A, 0x00), (0xFF, 0x00), (0x7A, 0x0A), (0x7B, 0x00),
                (0x78, 0x21), (0xFF, 0x01), (0x23, 0x34), (0x42, 0x00),
                (0x44, 0xFF), (0x45, 0x26), (0x46, 0x05), (0x40, 0x40),
                (0x0E, 0x06), (0x20, 0x1A), (0x43, 0x40), (0xFF, 0x00),
                (0x34, 0x03), (0x35, 0x44), (0xFF, 0x01), (0x31, 0x04),
                (0x4B, 0x09), (0x4C, 0x05), (0x4D, 0x04), (0xFF, 0x00),
                (0x44, 0x00), (0x45, 0x20), (0x47, 0x08), (0x48, 0x28),
                (0x67, 0x00), (0x70, 0x04), (0x71, 0x01), (0x72, 0xFE),
                (0x76, 0x00), (0x77, 0x00), (0xFF, 0x01), (0x0D, 0x01),
                (0xFF, 0x00), (0x80, 0x01), (0x01, 0xF8), (0xFF, 0x01),
                (0x8E, 0x01), (0x00, 0x01), (0xFF, 0x00), (0x80, 0x00),
            )
            for register, value in tuning_settings:
                self._write_u8(register, value)

            # Configure active-low data-ready interrupt and clear any stale flag.
            self._write_u8(_REG_SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04)
            self._write_u8(
                _REG_GPIO_HV_MUX_ACTIVE_HIGH,
                self._read_u8(_REG_GPIO_HV_MUX_ACTIVE_HIGH) & ~0x10,
            )
            self._write_u8(_REG_SYSTEM_INTERRUPT_CLEAR, 0x01)

            # Preserve the tuned default timing budget while switching from
            # the tuning sequence (0xF8) to the standard ranging sequence.
            timing_budget_us = self._get_measurement_timing_budget()
            self._write_u8(_REG_SYSTEM_SEQUENCE_CONFIG, 0xE8)
            self._set_measurement_timing_budget(timing_budget_us)

            # Standard sequence enables TCC, DSS, MSRC, pre-range and final-range.
            # Run VHV and phase reference calibrations, then restore that sequence.
            self._write_u8(_REG_SYSTEM_SEQUENCE_CONFIG, 0x01)
            self._perform_reference_calibration(0x40)
            self._write_u8(_REG_SYSTEM_SEQUENCE_CONFIG, 0x02)
            self._perform_reference_calibration(0x00)
            self._write_u8(_REG_SYSTEM_SEQUENCE_CONFIG, 0xE8)

            if new_address is not None and new_address != DEFAULT_I2C_ADDRESS:
                # Register 0x8A takes the unshifted 7-bit address.
                self._write_u8(0x8A, new_address & 0x7F)
                self.address = new_address
                self._verify_identity()

            self._initialized = True
            return True
        except (OSError, VL53L0XError) as exc:
            self._initialized = False
            try:
                if self._xshut is not None:
                    self._xshut.value(0)
            except OSError:
                pass
            if isinstance(exc, VL53L0XError):
                raise
            raise VL53L0XError("VL53L0X initialization failed: {}".format(exc))

    def shutdown(self):
        """Assert this sensor's XSHUT pin; its next startup address is 0x29."""
        if self._xshut is None:
            self._xshut = Pin(self.xshut_pin_number, Pin.OUT)
        self._xshut.value(0)
        self.address = DEFAULT_I2C_ADDRESS
        self._initialized = False

    def read_distance_mm(self):
        """Run one blocking single-shot measurement and return millimetres.

        Raises VL53L0XError if not initialized, if I2C fails, if ranging times
        out, or if the sensor reports a non-zero range status.
        """
        if not self._initialized:
            raise VL53L0XError("Call initialize() before reading distance")

        try:
            # Re-enter single-shot ranging with the saved vendor stop variable.
            for register, value in ((0x80, 0x01), (0xFF, 0x01), (0x00, 0x00)):
                self._write_u8(register, value)
            self._write_u8(0x91, self._stop_variable)
            for register, value in ((0x00, 0x01), (0xFF, 0x00), (0x80, 0x00)):
                self._write_u8(register, value)
            self._write_u8(_REG_SYSTEM_INTERRUPT_CLEAR, 0x01)
            self._write_u8(_REG_SYSRANGE_START, 0x01)

            self._wait_for_register(
                _REG_SYSRANGE_START, 0x01, 0x00,
                _DEFAULT_RANGE_TIMEOUT_MS,
                "Timed out waiting for VL53L0X ranging to start",
            )
            self._wait_for_register(
                _REG_RESULT_INTERRUPT_STATUS, 0x07, None,
                _DEFAULT_RANGE_TIMEOUT_MS,
                "Timed out waiting for VL53L0X distance result",
            )

            # Range status is bits 6:3 of RESULT_RANGE_STATUS. Distance is the
            # big-endian word at RESULT_RANGE_STATUS + 10 (registers 0x1E-0x1F).
            range_status = (self._read_u8(_REG_RESULT_RANGE_STATUS) >> 3) & 0x0F
            distance_mm = self._read_u16(_REG_RESULT_RANGE_MM)
            self._write_u8(_REG_SYSTEM_INTERRUPT_CLEAR, 0x01)
            if range_status != 0:
                raise VL53L0XError(
                    "VL53L0X returned invalid range status {}".format(range_status)
                )
            return distance_mm
        except OSError as exc:
            raise VL53L0XError("Distance measurement I2C failure: {}".format(exc))


def initialize_two_sensors(i2c, address_1=DEFAULT_SENSOR_1_ADDRESS,
                           address_2=DEFAULT_SENSOR_2_ADDRESS):
    """Initialize both configured sensors sequentially and return (sensor1, sensor2).

    Both XSHUT lines are asserted first. Sensor 1 is then released, fully
    initialized and assigned its address before sensor 2 is released from
    shutdown. This prevents the two default-address (0x29) devices from
    acknowledging simultaneously.
    """
    VL53L0X._validate_address(address_1)
    VL53L0X._validate_address(address_2)
    if address_1 == address_2:
        raise ValueError("The two VL53L0X sensors must use different addresses")
    if address_1 == DEFAULT_I2C_ADDRESS or address_2 == DEFAULT_I2C_ADDRESS:
        raise ValueError("Use non-default addresses for both sensors in pair initialization")

    sensor_1 = VL53L0X(i2c, VL53L0X_1_XSHUT_PIN)
    sensor_2 = VL53L0X(i2c, VL53L0X_2_XSHUT_PIN)
    try:
        # Hold both devices in reset before either one is allowed on the bus.
        sensor_1._xshut = Pin(VL53L0X_1_XSHUT_PIN, Pin.OUT)
        sensor_2._xshut = Pin(VL53L0X_2_XSHUT_PIN, Pin.OUT)
        sensor_1._xshut.value(0)
        sensor_2._xshut.value(0)
        sleep_ms(10)

        sensor_1.initialize(address_1)
        sensor_2.initialize(address_2)
        return sensor_1, sensor_2
    except Exception:
        # Leave both devices safely held in reset after a partial setup failure.
        for sensor in (sensor_1, sensor_2):
            try:
                sensor.shutdown()
            except OSError:
                pass
        raise
