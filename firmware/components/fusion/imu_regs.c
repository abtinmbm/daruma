#include "imu_regs.h"

/* LSM6DSOX datasheet, rev 4, table 2. */
#define G_PER_COUNT 0.000122f
#define RAD_S_PER_COUNT 0.0012217305f /* 0.070 deg/s */

/* Status register. The other bits are always 0. */
#define STATUS_ACCEL_NEW 0x01
#define STATUS_GYRO_NEW 0x02
#define STATUS_TEMP_NEW 0x04

#define GYRO 4 /* offsets of the x values */
#define ACCEL IMU_REGS_ACCEL

static int32_t count(const uint8_t *regs, int axis) {
    int32_t v = regs[2 * axis] | regs[2 * axis + 1] << 8;
    return v >= 32768 ? v - 65536 : v;
}

bool imu_regs_new_gyro(const uint8_t regs[IMU_REGS_LEN]) {
    return regs[0] & STATUS_GYRO_NEW;
}

bool imu_regs_decode(const uint8_t regs[IMU_REGS_LEN], imu_reading_t *out) {
    const uint8_t status = regs[0];
    if (!imu_regs_new_gyro(regs) || (status & ~(STATUS_ACCEL_NEW | STATUS_GYRO_NEW | STATUS_TEMP_NEW))) {
        return false;
    }
    for (int axis = 0; axis < 3; axis++) {
        int32_t v = count(regs + GYRO, axis);
        if (v >= IMU_GYRO_MAX_COUNTS || v <= -IMU_GYRO_MAX_COUNTS) {
            return false;
        }
    }
    /* How the board is mounted: sensor -y forward, +z up, so tipping forward turns it about +x. Both
     * signs checked by tipping the sensor by hand on the bench. The mounting itself isn't: tip the built
     * robot by hand at bring-up, before any motor runs. */
    out->accel_fwd_g = (float)-count(regs + ACCEL, 1) * G_PER_COUNT;
    out->accel_up_g = (float)count(regs + ACCEL, 2) * G_PER_COUNT;
    out->gyro_rad_s = (float)count(regs + GYRO, 0) * RAD_S_PER_COUNT;
    out->accel_new = status & STATUS_ACCEL_NEW;
    return true;
}
