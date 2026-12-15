idf_component_register(SRCS "bench.c" "bench_task.c" "main.c" "screen.c"
                       INCLUDE_DIRS "."
                       REQUIRES control drivers fusion esp_driver_gpio esp_timer)
