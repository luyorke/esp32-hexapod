idf_component_register(
    SRCS "lcd_display.c" "eye_widget.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_spi esp_driver_ledc esp_driver_gpio esp_driver_i2c driver esp_lcd lvgl qmi8658a
)
