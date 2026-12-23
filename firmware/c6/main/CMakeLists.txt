idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        nvs_flash
        esp_driver_uart
        esp_driver_spi
        esp_driver_ledc
        esp_driver_gpio
        esp_driver_i2c
        esp_event
        cerebellum_protocol
        qmi8658a
        imu_ahrs
        lcd_display
        command_handler
        lvgl
)
