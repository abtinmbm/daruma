/*
 * What the bench program does in each period: nothing, or one of three short motor programs that stop by
 * themselves. WHEELS OFF THE GROUND for all of them. Every one also stops on a key, on the button, and when
 * the battery gets low or can't be read. Outputs and one-sided bursts also stop when a wheel moves that
 * shouldn't, but only if its encoder is connected: with it unplugged, nothing here knows that a motor turns.
 *
 * Plain C99 with no ESP-IDF dependency, so the host tests can run it.
 */
#ifndef DARUMA_BENCH_H
#define DARUMA_BENCH_H

#include <stdbool.h>
#include <stdint.h>

#include "battery_check.h"
#include "imu_regs.h"
#include "wheel_check.h"

#define BENCH_MAX_VOLTS 6.0f
#define BENCH_MIN_MS 50
#define BENCH_MAX_MS 1000
#define BENCH_STILL_COUNTS 20 /* 5 degrees: a wheel that should stay still may move this far */

/* Both wheels driven alike: this far apart within the wheel check's window (about 20 rad/s) means that one runs
 * at full voltage, as with a loose input wire. At 6 V a free wheel turns about 16 rad/s. */
#define BENCH_APART_COUNTS 80u

typedef enum {
    BENCH_OUTPUTS, /* motors UNPLUGGED: one driver at full voltage each way, long enough to read a meter */
    BENCH_BURST,
    BENCH_SERIES /* both motors, forward and back, from 2 to 6 V */
} bench_kind_t;

typedef struct {
    bench_kind_t kind;
    bool left, right; /* which motors, for outputs and burst */
    float volts;      /* burst, positive = forward */
    uint32_t ms;      /* burst */
} bench_program_t;

/* Why the motors are off. */
typedef enum {
    BENCH_NOTHING_YET,
    BENCH_DONE,
    BENCH_KEY,
    BENCH_BUTTON,
    BENCH_BATTERY,
    BENCH_ENCODERS,
    BENCH_TURNED,      /* a wheel moved during outputs: a motor is still plugged in */
    BENCH_OTHER_WHEEL, /* the wheel that wasn't meant to move did */
    BENCH_MOTORS,      /* refused by motors.c */
    BENCH_STUCK,       /* didn't start: the button is down, so it couldn't stop the motors */
    BENCH_APART        /* both wheels driven alike, but one much faster than the other */
} bench_end_t;

typedef struct {
    int64_t now_us;
    bool counts_ok;
    int32_t left, right;
    uint32_t battery_mv;
    bool button;                  /* pressed */
    bool stop;                    /* a key was typed */
    bool laptop;                  /* a command was typed, now or earlier: the button then only stops */
    const bench_program_t *start; /* asked for from the laptop, or NULL */
} bench_input_t;

typedef enum { BENCH_OFF, BENCH_ARM, BENCH_DRIVE } bench_action_t;

typedef struct {
    bench_program_t program; /* this one or the last one */
    uint32_t step;
    int64_t step_ends_us;
    bool on;
    bool ran; /* false: the last start was refused, and the numbers below are older */
    bench_end_t end;
    uint32_t events; /* goes up with every start, stop and refusal */
    int32_t left_start, right_start;
    int32_t left_moved, right_moved; /* counts since the start */
    uint32_t lowest_mv;
    wheel_check_t wheels; /* for how far apart they get. Its own, lower limit isn't used here */
    battery_check_t battery;
    uint32_t pressed_for, released_for; /* periods */
    bool ignore_press;
} bench_t;

void bench_init(bench_t *b);

/* One period. *left and *right are the motor voltages for BENCH_DRIVE, otherwise 0. Holding the button for a
 * second and letting go starts BENCH_SERIES, for the test without a laptop: only until a command is typed, so
 * that trying the button while looking at the sensors can't start the motors. */
bench_action_t bench_step(bench_t *b, const bench_input_t *in, float *left, float *right);

/* The caller couldn't do what bench_step said, and turned the motors off. */
void bench_stop(bench_t *b, bench_end_t end);

/* What the program does in this step, for the screen: motor voltages and how long. False past the last one.
 */
bool bench_step_at(const bench_program_t *p, uint32_t step, float *left, float *right, uint32_t *ms);

#define BENCH_FULL_VOLTS 13.0f /* all the battery has: motors.c limits it */

/* --- what is typed --- */

typedef enum {
    BENCH_TYPED_NONSENSE,
    BENCH_TYPED_PROGRAM,
    BENCH_TYPED_SENSORS, /* start or stop showing them */
    BENCH_TYPED_HELP
} bench_typed_t;

/* program is set for BENCH_TYPED_PROGRAM only. Outputs needs the word unplugged at the end, because the
 * program can't tell whether the motors are. */
bench_typed_t bench_parse(const char *line, bench_program_t *program);

/* --- sensors --- */

/* Half a second of IMU samples. */
typedef struct {
    int64_t start_us;
    uint32_t samples, missed, old_accel;
    float fwd_g, up_g, gyro; /* sums, then means */
    float gyro_low, gyro_high;
    float hz;
} bench_imu_t;

#define BENCH_IMU_US 500000

/* Adds a sample. True when *out has been filled in with the half second that just ended. */
bool bench_imu_add(bench_imu_t *now, const imu_reading_t *reading, uint32_t missed, int64_t time_us,
                   bench_imu_t *out);

#endif /* DARUMA_BENCH_H */
