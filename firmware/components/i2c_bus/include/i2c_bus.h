#ifndef OMNIGAZE_I2C_BUS_H
#define OMNIGAZE_I2C_BUS_H

#include "driver/i2c_master.h"
#include "esp_err.h"

// ESP-IDF configures I2C clock speed per device; use this for new devices.
#define I2C_BUS_DEFAULT_SCL_SPEED_HZ 100000U

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t i2c_bus_init(void);
esp_err_t i2c_bus_get_handle(i2c_master_bus_handle_t *out_handle);

#ifdef __cplusplus
}
#endif

#endif // OMNIGAZE_I2C_BUS_H
