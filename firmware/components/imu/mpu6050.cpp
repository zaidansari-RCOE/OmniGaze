#include "mpu6050.h"

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.h"

#include <cstddef>
#include <cstdint>

namespace omnigaze {
namespace imu {
namespace {

constexpr char kTag[] = "mpu6050";
constexpr uint16_t kI2cAddress = 0x68;
constexpr uint8_t kWhoAmIRegister = 0x75;
constexpr uint8_t kExpectedWhoAmI = 0x68;
constexpr uint8_t kPowerManagement1Register = 0x6B;
constexpr uint8_t kSampleRateDividerRegister = 0x19;
constexpr uint8_t kConfigurationRegister = 0x1A;
constexpr uint8_t kGyroscopeConfigurationRegister = 0x1B;
constexpr uint8_t kAccelerometerConfigurationRegister = 0x1C;
constexpr uint8_t kAccelerometerDataRegister = 0x3B;
constexpr size_t kCombinedDataLength = 14;
constexpr int kTransferTimeoutMs = 100;
constexpr TickType_t kResetDelayTicks = pdMS_TO_TICKS(100);
constexpr float kAccelerometerCountsPerG = 16384.0F;
constexpr float kGyroscopeCountsPerDps = 131.0F;

i2c_master_dev_handle_t s_device_handle = nullptr;
bool s_initialized = false;

esp_err_t read_register(uint8_t register_address, uint8_t *data, size_t length)
{
    if (s_device_handle == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (data == nullptr || length == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    return i2c_master_transmit_receive(
        s_device_handle,
        &register_address,
        sizeof(register_address),
        data,
        length,
        kTransferTimeoutMs);
}

esp_err_t write_register(uint8_t register_address, uint8_t value)
{
    if (s_device_handle == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    const uint8_t data[] = {register_address, value};
    return i2c_master_transmit(s_device_handle, data, sizeof(data), kTransferTimeoutMs);
}

esp_err_t release_device_after_failure(esp_err_t cause)
{
    s_initialized = false;
    if (s_device_handle != nullptr) {
        const esp_err_t cleanup_error = i2c_master_bus_rm_device(s_device_handle);
        if (cleanup_error == ESP_OK) {
            s_device_handle = nullptr;
        } else {
            ESP_LOGE(kTag, "Failed to release I2C device handle: %s", esp_err_to_name(cleanup_error));
        }
    }
    return cause;
}

int16_t decode_signed_word(uint8_t high_byte, uint8_t low_byte)
{
    int32_t value = (static_cast<int32_t>(high_byte) << 8) | low_byte;
    if ((value & 0x8000) != 0) {
        value -= 0x10000;
    }
    return static_cast<int16_t>(value);
}

} // namespace

esp_err_t initialize()
{
    if (s_initialized) {
        return ESP_OK;
    }
    if (s_device_handle != nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    i2c_master_bus_handle_t bus_handle = nullptr;
    esp_err_t err = i2c_bus_get_handle(&bus_handle);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Shared I2C bus is unavailable: %s", esp_err_to_name(err));
        return err;
    }
    if (bus_handle == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    i2c_device_config_t device_config = {};
    device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    device_config.device_address = kI2cAddress;
    device_config.scl_speed_hz = I2C_BUS_DEFAULT_SCL_SPEED_HZ;

    err = i2c_master_bus_add_device(bus_handle, &device_config, &s_device_handle);
    if (err != ESP_OK) {
        s_device_handle = nullptr;
        ESP_LOGE(kTag, "Failed to add MPU6050 at I2C address 0x68: %s", esp_err_to_name(err));
        return err;
    }

    uint8_t identity = 0;
    err = read_register(kWhoAmIRegister, &identity, sizeof(identity));
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Failed to read WHO_AM_I: %s", esp_err_to_name(err));
        return release_device_after_failure(err);
    }
    if (identity != kExpectedWhoAmI) {
        ESP_LOGE(kTag, "Unexpected WHO_AM_I value 0x%02X (expected 0x%02X)", identity, kExpectedWhoAmI);
        return release_device_after_failure(ESP_ERR_INVALID_RESPONSE);
    }

    err = write_register(kPowerManagement1Register, 0x80); // Reset device.
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Failed to reset MPU6050: %s", esp_err_to_name(err));
        return release_device_after_failure(err);
    }
    vTaskDelay(kResetDelayTicks);

    err = write_register(kPowerManagement1Register, 0x01); // Wake and use the X-gyro PLL clock.
    if (err == ESP_OK) {
        err = write_register(kConfigurationRegister, 0x03); // DLPF: approximately 42 Hz gyro bandwidth and 44 Hz accelerometer bandwidth.
    }
    if (err == ESP_OK) {
        err = write_register(kSampleRateDividerRegister, 0x07); // 125 Hz from the 1 kHz filtered rate.
    }
    if (err == ESP_OK) {
        err = write_register(kGyroscopeConfigurationRegister, 0x00); // +/-250 degrees/second.
    }
    if (err == ESP_OK) {
        err = write_register(kAccelerometerConfigurationRegister, 0x00); // +/-2 g.
    }
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Failed to configure MPU6050: %s", esp_err_to_name(err));
        return release_device_after_failure(err);
    }

    vTaskDelay(kResetDelayTicks);
    s_initialized = true;
    return ESP_OK;
}

esp_err_t read(Reading *out_reading)
{
    if (out_reading == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    *out_reading = {};

    if (!s_initialized || s_device_handle == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t data[kCombinedDataLength] = {};
    const esp_err_t err = read_register(kAccelerometerDataRegister, data, sizeof(data));
    if (err != ESP_OK) {
        return err;
    }

    const int16_t accel_x = decode_signed_word(data[0], data[1]);
    const int16_t accel_y = decode_signed_word(data[2], data[3]);
    const int16_t accel_z = decode_signed_word(data[4], data[5]);
    const int16_t gyro_x = decode_signed_word(data[8], data[9]);
    const int16_t gyro_y = decode_signed_word(data[10], data[11]);
    const int16_t gyro_z = decode_signed_word(data[12], data[13]);

    out_reading->accelerometer_g = {
        accel_x / kAccelerometerCountsPerG,
        accel_y / kAccelerometerCountsPerG,
        accel_z / kAccelerometerCountsPerG};
    out_reading->gyroscope_dps = {
        gyro_x / kGyroscopeCountsPerDps,
        gyro_y / kGyroscopeCountsPerDps,
        gyro_z / kGyroscopeCountsPerDps};

    return ESP_OK;
}

} // namespace imu
} // namespace omnigaze

