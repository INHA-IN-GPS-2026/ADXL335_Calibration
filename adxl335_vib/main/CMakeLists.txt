idf_component_register(
    SRCS "hello_world_main.c" "adxl335.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES driver esp_adc
    PRIV_REQUIRES vfs
)
