/*
 * What the control task tells the laptop: one record per control period through a ring buffer that never
 * makes the control task wait, and the text lines made from them, one for every 8 records (52 a second).
 *
 * Plain C99 with no ESP-IDF dependency. The columns are read by sim/src/daruma/telemetry.py.
 */
#ifndef DARUMA_TELEMETRY_H
#define DARUMA_TELEMETRY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* If no usable sample came, the measured values are the ones of the record before. */
typedef struct {
    int64_t time_us; /* of the IMU sample, or of the failed wait for one */
    bool on;
    uint8_t reason;    /* robot_reason_t */
    float tilt;        /* rad: the filter's estimate during a run, the accelerometer's alone otherwise */
    float lean_ref;    /* rad; this, speed and volts are 0 outside a run */
    float accel_angle; /* rad */
    float gyro;        /* rad/s, offset taken off */
    float speed;       /* m/s over the ground */
    float volts;
    int32_t left, right; /* encoder counts */
    uint32_t battery_mv;
    bool accel_old;   /* the accelerometer had no new value */
    uint32_t missed;  /* samples lost before this one, or 1 if this one didn't come */
    uint32_t work_us; /* from the sample to the end of the period's work */
} telemetry_t;

#define TELEMETRY_RECORDS 128u /* 0.3 s */

/* One task puts, one other task gets; they may be on different cores. All zero to begin with. */
typedef struct {
    telemetry_t records[TELEMETRY_RECORDS];
    uint32_t put, got, lost;
} telemetry_ring_t;

/* Never waits. With the ring full the record is dropped and counted as lost. */
void telemetry_put(telemetry_ring_t *ring, const telemetry_t *record);

/* False if there is nothing new. */
bool telemetry_get(telemetry_ring_t *ring, telemetry_t *record);

uint32_t telemetry_lost(const telemetry_ring_t *ring);

#define TELEMETRY_PERIODS 8u

#define TELEMETRY_COLUMNS                                                                                    \
    "time_us,periods,on,reason,tilt_rad,lean_ref_rad,accel_angle_rad,gyro_rad_s,speed_m_s,volts,left,right," \
    "battery_mv,old_accel,missed,work_us,lost"

/* The records that go into the next line. All zero to begin with. */
typedef struct {
    telemetry_t last;
    uint32_t periods;
    uint32_t old_accel, missed; /* totals over those periods */
    uint32_t work_us;           /* the longest */
} telemetry_group_t;

/* Returns true when a line is due: after 8 records, or at once when the motors went on or off, so that the
 * period that stopped a run is always in the log. Then call telemetry_line. */
bool telemetry_add(telemetry_group_t *group, const telemetry_t *record);

/* Writes "T," and the columns above, without a newline, and starts the next group. */
void telemetry_line(telemetry_group_t *group, uint32_t lost, char *out, size_t size);

#define TELEMETRY_LINE_SIZE 256 /* enough for any values */

#endif /* DARUMA_TELEMETRY_H */
