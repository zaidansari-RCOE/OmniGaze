idf_component_register(
    SRCS "i2c_bus.cpp"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "../../include"
    REQUIRES esp_driver_i2c
    PRIV_REQUIRES log
)
