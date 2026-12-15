idf_component_register(SRCS "battery.c" "encoders.c" "imu.c" "link.c" "motors.c"
                       INCLUDE_DIRS "include"
                       REQUIRES control fusion
                       PRIV_REQUIRES esp_adc esp_driver_gpio esp_driver_ledc esp_driver_pcnt esp_driver_spi esp_driver_uart esp_system esp_timer)

# Crash handling goes through motors.c first, to turn the motors off.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler")
