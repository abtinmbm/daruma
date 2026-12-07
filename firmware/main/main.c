/*
 * Daruma firmware entry point.
 *
 * Holds the motors off, starts the encoders, reports the build and checks the control library. The other
 * drivers (IMU, battery), the control task and serial telemetry come next.
 */
#include "comp_filter.h"
#include "encoders.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motors.h"
#include "pid.h"

static const char *TAG = "daruma";

void app_main(void) {
    /* First thing in the application, so the driver inputs are held low while the rest starts. Nothing arms
     * the motors yet. */
    bool motors_ok = motors_init();
    ESP_LOGI(TAG, "Daruma firmware skeleton, built %s %s", __DATE__, __TIME__);
    if (motors_ok) {
        ESP_LOGI(TAG, "Motor driver ready, motors off");
    } else {
        ESP_LOGE(TAG, "Motor driver setup failed, motors stay off");
    }

    if (encoders_init()) {
        ESP_LOGI(TAG, "Encoders ready");
    } else {
        ESP_LOGE(TAG, "Encoder setup failed");
    }

    /* Exercise the control library once so the component is linked and checked by the build. */
    pid_ctrl_t angle = {
        .kp = 100.0f, .ki = 380.0f, .kd = 5.3f, .i_limit = 9.6f, .out_min = -9.6f, .out_max = 9.6f};
    pid_ctrl_reset(&angle);
    float volts = pid_ctrl_update(&angle, 0.01f, 0.0f, 1.0f / 416.0f);
    ESP_LOGI(TAG, "PID self-check: 0.01 rad error -> %.4f V", (double)volts);

    /* Same for the tilt filter: level accelerometer, still gyro, so the estimate stays at zero. */
    comp_filter_t tilt;
    comp_filter_init(&tilt, 0.55f, 1.0f / 416.0f, 0.0f);
    float tilt_rad = comp_filter_update(&tilt, 0.0f, comp_filter_accel_angle(0.0f, 1.0f));
    ESP_LOGI(TAG, "Tilt filter self-check: level -> %.4f rad", (double)tilt_rad);

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
