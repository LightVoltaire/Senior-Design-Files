idf_component_register(
    SRCS "joystick_adc.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_adc
    PRIV_REQUIRES esp_driver_gpio scroll_curve
)
