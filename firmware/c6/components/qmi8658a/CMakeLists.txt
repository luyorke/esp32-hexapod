idf_component_register(
    SRCS "qmi8658a.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_i2c esp_timer esp_driver_gpio driver
)
