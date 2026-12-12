/*
 * Daruma firmware entry point.
 *
 * Holds the motors off, sets up the drivers, starts the control task and prints what it does. Serial
 * telemetry and changing gains while running come next.
 */
#include <inttypes.h>

#include "battery.h"
#include "control_task.h"
#include "encoders.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motors.h"

static const char *TAG = "daruma";

#define IMU_SETUP_MS 1000 /* takes about 0.2 s */
#define LOOK_MS 100

static const char *reason_text(robot_reason_t reason) {
    switch (reason) {
        case ROBOT_NOT_ARMED_YET:
            return "not armed yet";
        case ROBOT_BUTTON:
            return "button pressed";
        case ROBOT_IMU:
            return "no usable IMU sample";
        case ROBOT_MISSED:
            return "missed an IMU sample";
        case ROBOT_ENCODERS:
            return "encoders can't be read";
        case ROBOT_BATTERY:
            return "battery low or can't be read";
        case ROBOT_WHEELS_APART:
            return "wheels moved apart";
        case ROBOT_BALANCE:
            return "fell over, or impossible speed or number";
        case ROBOT_STALL:
            return "wheel not turning";
        case ROBOT_MOTORS:
            return "motor driver refused";
        case ROBOT_NO_OFFSET:
            return "can't arm: leave the robot at rest for a second first";
        case ROBOT_NOT_UPRIGHT:
            return "can't arm: not upright";
    }
    return "?";
}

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
    report("Encoders", encoders_init());
    report("Battery reading", battery_init());
    control_start();
    vTaskDelay(pdMS_TO_TICKS(IMU_SETUP_MS));
    report("IMU and control task", control_status().running);

    uint32_t seen = 0;
    bool offset_seen = false;
    while (true) {
        const control_status_t s = control_status();
        if (s.gyro_offset_known && !offset_seen) {
            ESP_LOGI(TAG, "Gyro offset %.4f rad/s", (double)s.gyro_offset);
            offset_seen = true;
        }
        if (s.events != seen) {
            seen = s.events;
            ESP_LOGI(TAG, "Motors %s (%s), battery %" PRIu32 " mV, wheels at most %" PRIu32 " counts apart",
                     s.on ? "ON" : "off", s.on ? "armed" : reason_text(s.reason), s.battery_mv,
                     s.wheels_apart);
        }
        vTaskDelay(pdMS_TO_TICKS(LOOK_MS));
    }
}
