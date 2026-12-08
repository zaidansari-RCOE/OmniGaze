#include "i2c_bus.h"

#include "board_config.h"
#include "esp_log.h"

namespace {
constexpr char TAG[] = "i2c_bus";
i2c_master_bus_handle_t s_bus_handle = nullptr;
}

extern "C" esp_err_t i2c_bus_init(void)
{
    if (s_bus_handle != nullptr) {
        return ESP_OK;
    }

    i2c_master_bus_config_t config = {};
    config.i2c_port = I2C_NUM_0;
    config.sda_io_num = static_cast<gpio_num_t>(I2C_SDA_GPIO);
    config.scl_io_num = static_cast<gpio_num_t>(I2C_SCL_GPIO);
    config.clk_source = I2C_CLK_SRC_DEFAULT;
    config.glitch_ignore_cnt = 7;

    const esp_err_t err = i2c_new_master_bus(&config, &s_bus_handle);
    if (err != ESP_OK) {
        s_bus_handle = nullptr;
        ESP_LOGE(TAG, "Failed to initialize I2C master bus: %s", esp_err_to_name(err));
    }

    return err;
}

extern "C" esp_err_t i2c_bus_get_handle(i2c_master_bus_handle_t *out_handle)
{
    if (out_handle == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    *out_handle = nullptr;
    if (s_bus_handle == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    *out_handle = s_bus_handle;
    return ESP_OK;
}
