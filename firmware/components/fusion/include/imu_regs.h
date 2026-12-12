/*
 * Turns the LSM6DSOX's output registers into the balance controller's inputs, or refuses them.
 *
 * Plain C99 with no ESP-IDF dependency; mirrored by decode_registers in sim/src/daruma/imu.py and checked bit
 * for bit on the host.
 */
#ifndef DARUMA_IMU_REGS_H
#define DARUMA_IMU_REGS_H

#include <stdbool.h>
#include <stdint.h>

/* Registers 0x1E to 0x2D in one read: status, reserved, temperature, gyro x y z, accelerometer x y z. */
#define IMU_REGS_START 0x1E
#define IMU_REGS_LEN 16
#define IMU_REGS_ACCEL 10 /* where the accelerometer's 6 bytes start */

/* Full scale is 2000 deg/s, 28571 counts. A little under it, because the datasheet doesn't say whether the
 * output stops there or goes on to 32767. */
#define IMU_GYRO_MAX_COUNTS 28500

typedef struct {
    float accel_fwd_g; /* body axes, g: at rest and upright, forward 0 and up +1 */
    float accel_up_g;
    float gyro_rad_s; /* about the axle, positive = tipping forward */
    bool accel_new;   /* the status byte says the accelerometer values are new since the last reading */
} imu_reading_t;

/*
 * Set for +-4 g and +-2000 deg/s. Returns false, leaving *out untouched, if the status byte isn't one the
 * sensor can give with a new gyro value in it (a loose wire reads all 0 or all 1), or if the gyro is at its
 * limit on any axis: the robot then turns faster than the reading says, and the tilt estimate can't be
 * trusted.
 *
 * An accelerometer at its limit is accepted. One such reading moves the tilt estimate by 0.4 % of its error,
 * and a hard push can cause it.
 */
bool imu_regs_decode(const uint8_t regs[IMU_REGS_LEN], imu_reading_t *out);

/* Whether the status byte says there is a gyro value that hasn't been read yet. */
bool imu_regs_new_gyro(const uint8_t regs[IMU_REGS_LEN]);

#endif /* DARUMA_IMU_REGS_H */
