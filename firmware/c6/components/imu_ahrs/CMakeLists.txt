idf_component_register(
    SRCS "imu_ahrs.c"
    INCLUDE_DIRS "."
    REQUIRES qmi8658a cerebellum_protocol esp_timer
)
