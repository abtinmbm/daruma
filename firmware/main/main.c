/*
 * Daruma firmware entry point.
 *
 * Holds the motors off, sets up the drivers and starts the control task. Then this task (low priority, core
 * 0) looks after the serial link to the laptop.
 */
#include "battery.h"
#include "control_task.h"
#include "encoders.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "laptop.h"
#include "link.h"
#include "motors.h"

static const char *TAG = "daruma";

#define LAPTOP_MS 10
#define IMU_SETUP_PERIODS 100 /* 1 s; it takes about 0.2 */

static void report(const char *what, bool ok) {
    if (ok) {
        ESP_LOGI(TAG, "%s ready", what);
    } else {
        ESP_LOGE(TAG, "%s setup failed, the motors stay off", what);
    }
}

void app_main(void) {
    /* First thing in the application, so the driver inputs are held low while the rest starts. */
    bool motors_ok = motors_init();
    ESP_LOGI(TAG, "Daruma firmware, built %s %s", __DATE__, __TIME__);
    report("Motor driver", motors_ok);
    if (!link_init()) {
        ESP_LOGE(TAG, "Nothing can be typed: the serial driver setup failed");
    }
    report("Encoders", encoders_init());
    report("Battery reading", battery_init());
    control_start();
    for (int periods = 0;; periods += periods < IMU_SETUP_PERIODS ? 1 : 0) {
        laptop_period();
        if (periods == IMU_SETUP_PERIODS - 1) {
            report("IMU and control task", control_status().running);
        }
        vTaskDelay(pdMS_TO_TICKS(LAPTOP_MS));
    }
}
