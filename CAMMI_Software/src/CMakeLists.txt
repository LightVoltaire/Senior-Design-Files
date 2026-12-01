# App component for the PlatformIO `src` folder.
#
# CAMMI_APP picks which app_main() gets built. Each PlatformIO env sets it with
#   board_build.cmake_extra_args = -DCAMMI_APP=<name>
# Default (not set) = the full firmware in main.cpp.
#
#   main          -> main.cpp                  (env: esp32-s3-devkitc-1)
#   joystick_lab  -> labs/joystick_lab.cpp     (env: joystick_lab)   live Teleplot stream
#   joystick_test -> labs/joystick_adc_test.cpp (env: joystick_test) on-device Unity tests
#
# To add a new lab: create labs/<name>.cpp with its own app_main(), add an elseif below,
# and add an [env:<name>] in platformio.ini (copy env:joystick_lab).

if(NOT DEFINED CAMMI_APP)
    set(CAMMI_APP "main")
endif()

if(CAMMI_APP STREQUAL "joystick_lab")
    set(app_srcs "labs/joystick_lab.cpp")
elseif(CAMMI_APP STREQUAL "joystick_test")
    set(app_srcs "labs/joystick_adc_test.cpp")
else()
    set(app_srcs "main.cpp")
endif()

idf_component_register(
    SRCS ${app_srcs}
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gpio esp_driver_spi esp_driver_i2c esp_lcd esp_adc esp_timer soc bt nvs_flash
             joystick_adc scroll_curve unity
)
