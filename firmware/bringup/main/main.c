/*
 * Bench program for the first power-up: shows the sensors and runs the motors in short bursts that stop by
 * themselves. Build it in this folder. The robot's own firmware is the folder above.
 */
#include "battery.h"
#include "bench_task.h"
#include "encoders.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "link.h"
#include "motors.h"
#include "screen.h"

static const char *TAG = "bench";

#define SETUP_MS 500 /* the IMU takes about 0.2 s */
#define SCREEN_MS 10

static void report(const char *what, bool ok) {
    if (ok) {
        ESP_LOGI(TAG, "%s ready", what);
    } else {
        ESP_LOGE(TAG, "%s setup FAILED", what);
    }
}

void app_main(void) {
    /* First thing in the application, so the driver inputs are held low while the rest starts. */
    const bool motors_ok = motors_init();
    ESP_LOGI(TAG, "Daruma bench program, built %s %s", __DATE__, __TIME__);
    report("Motor driver", motors_ok);
    report("Serial link", link_init());
    report("Encoders", encoders_init());
    report("Battery reading", battery_init());
    bench_start();
    vTaskDelay(pdMS_TO_TICKS(SETUP_MS));
    report("IMU (identity 0x6C, settings read back)", bench_status().imu_ready);
    screen_help();
    while (true) {
        screen_period();
        vTaskDelay(pdMS_TO_TICKS(SCREEN_MS));
    }
}
