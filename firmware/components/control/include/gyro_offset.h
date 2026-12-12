/*
 * Measures what the gyro reads while the robot is at rest, to be subtracted from every reading.
 *
 * It looks for a second in which the reading hardly changes, so the robot has to lie or lean still; a hand
 * holding it upright normally moves too much. A perfectly even slow turn would be taken for an offset.
 *
 * Plain C99 with no ESP-IDF dependency; mirrored by GyroOffset in sim/src/daruma/controllers.py.
 */
#ifndef DARUMA_GYRO_OFFSET_H
#define DARUMA_GYRO_OFFSET_H

#include <stdbool.h>
#include <stdint.h>

#define GYRO_OFFSET_PERIODS 416u /* 1 s at 416 Hz */
/* Largest minus smallest reading. 1 deg/s; the sensor's own noise is about 0.4 from its datasheet. Check at
 * bring-up. */
#define GYRO_OFFSET_SPREAD_RAD_S 0.0174533f
/* 5 deg/s: more than this isn't an offset (the datasheet's typical one is 1). */
#define GYRO_OFFSET_MAX_RAD_S 0.0872665f

/* All zero to begin with. */
typedef struct {
    float sum, lowest, highest;
    uint32_t periods;
    float offset; /* rad/s, from the last second at rest */
    bool known;
} gyro_offset_t;

/* One reading, rad/s. Only while the motors are off. */
void gyro_offset_add(gyro_offset_t *g, float rate);

#endif /* DARUMA_GYRO_OFFSET_H */
