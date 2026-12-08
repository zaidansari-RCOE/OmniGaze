idf_component_register(
    SRCS "mpu6050.cpp"
    INCLUDE_DIRS "include"
    REQUIRES esp_common
    PRIV_REQUIRES i2c_bus esp_driver_i2c freertos log
)


