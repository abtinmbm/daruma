idf_component_register(SRCS "control_task.c" "laptop.c" "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES control drivers fusion esp_driver_gpio esp_timer)
