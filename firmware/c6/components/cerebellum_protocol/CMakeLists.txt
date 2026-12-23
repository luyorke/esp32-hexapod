idf_component_register(
    SRCS "cerebellum_protocol.c" "cerebellum_commander.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_uart esp_driver_gpio esp_timer
)
