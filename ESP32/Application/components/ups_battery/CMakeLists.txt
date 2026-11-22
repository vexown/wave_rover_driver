idf_component_register(
    SRCS "Source/ups_battery.c"
    INCLUDE_DIRS "Include"
    REQUIRES driver esp_common freertos i2c_manager
)