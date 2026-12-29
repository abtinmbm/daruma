#include "bench.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* The same as the robot's own firmware (robot.h). */
#define HOLD_PERIODS 416u
#define BOUNCE_PERIODS 12u

#define OUTPUTS_MS 8000u /* time to read the meter */
#define BRAKE_MS 300u
#define SERIES_MS 300u
#define SERIES_VOLTS 2.0f /* the first step, 1 V more every time */
#define SERIES_STEPS 5u

void bench_init(bench_t *b) {
    memset(b, 0, sizeof *b);
    b->ignore_press = true; /* a button stuck down from the start never starts anything */
}

bool bench_step_at(const bench_program_t *p, uint32_t step, float *left, float *right, uint32_t *ms) {
    float volts = 0.0f;
    bool use_left = p->left;
    bool use_right = p->right;
    switch (p->kind) {
        case BENCH_OUTPUTS: { /* forward, 0, back, 0 */
            static const float SIGNS[] = {1.0f, 0.0f, -1.0f, 0.0f};
            if (step >= 4u) {
                return false;
            }
            volts = SIGNS[step] * BENCH_FULL_VOLTS;
            *ms = OUTPUTS_MS;
            break;
        }
        case BENCH_BURST:
            if (step >= 2u) {
                return false;
            }
            volts = step == 0u ? p->volts : 0.0f;
            *ms = step == 0u ? p->ms : BRAKE_MS;
            break;
        case BENCH_SERIES: /* forward and straight into back, then a brake, at each voltage */
            if (step >= 3u * SERIES_STEPS) {
                return false;
            }
            use_left = use_right = true;
            if (step % 3u < 2u) {
                volts = (SERIES_VOLTS + (float)(step / 3u)) * (step % 3u == 0u ? 1.0f : -1.0f);
            }
            *ms = SERIES_MS;
            break;
    }
    *left = use_left ? volts : 0.0f;
    *right = use_right ? volts : 0.0f;
    return true;
}

void bench_stop(bench_t *b, bench_end_t end) {
    b->on = false;
    b->end = end;
    b->events++;
    b->pressed_for = 0u;
    b->ignore_press = true;
}

/* True once, when the button has been let go after a second. */
static bool released_after_hold(bench_t *b, bool pressed) {
    if (pressed) {
        b->released_for = 0u;
        b->pressed_for += b->ignore_press ? 0u : 1u;
        return false;
    }
    if (++b->released_for < BOUNCE_PERIODS) {
        return false;
    }
    b->released_for = BOUNCE_PERIODS;
    const bool held = b->pressed_for >= HOLD_PERIODS;
    b->pressed_for = 0u;
    b->ignore_press = false;
    return held;
}

static bench_action_t start(bench_t *b, const bench_program_t *program, const bench_input_t *in) {
    const bench_end_t refusal = in->button                            ? BENCH_STUCK
                                : !in->counts_ok                      ? BENCH_ENCODERS
                                : !battery_check_may_arm(&b->battery) ? BENCH_BATTERY
                                                                      : BENCH_NOTHING_YET;
    b->ran = refusal == BENCH_NOTHING_YET;
    if (!b->ran) {
        bench_stop(b, refusal);
        return BENCH_OFF;
    }
    float left;
    float right;
    uint32_t ms = 0u;
    b->program = *program;
    b->step = 0u;
    bench_step_at(program, 0u, &left, &right, &ms);
    b->step_ends_us = in->now_us + 1000 * (int64_t)ms;
    b->left_start = in->left;
    b->right_start = in->right;
    b->left_moved = b->right_moved = 0;
    b->lowest_mv = in->battery_mv;
    wheel_check_init(&b->wheels, in->left, in->right);
    b->on = true;
    b->events++;
    return BENCH_ARM;
}

static bool moved(int32_t counts) {
    return counts > BENCH_STILL_COUNTS || counts < -BENCH_STILL_COUNTS;
}

/* BENCH_NOTHING_YET: nothing, go on. */
static bench_end_t what_stops_it(bench_t *b, const bench_input_t *in) {
    if (in->stop) {
        return BENCH_KEY;
    }
    if (b->pressed_for >= BOUNCE_PERIODS) {
        return BENCH_BUTTON;
    }
    if (!in->counts_ok) {
        return BENCH_ENCODERS;
    }
    if (!battery_check_may_run(&b->battery)) {
        return BENCH_BATTERY;
    }
    if (b->program.kind == BENCH_OUTPUTS && (moved(b->left_moved) || moved(b->right_moved))) {
        return BENCH_TURNED;
    }
    if (b->program.kind == BENCH_BURST &&
        ((!b->program.left && moved(b->left_moved)) || (!b->program.right && moved(b->right_moved)))) {
        return BENCH_OTHER_WHEEL;
    }
    if (b->program.left && b->program.right && b->wheels.largest > BENCH_APART_COUNTS) {
        return BENCH_APART;
    }
    return BENCH_NOTHING_YET;
}

bench_action_t bench_step(bench_t *b, const bench_input_t *in, float *left, float *right) {
    *left = *right = 0.0f;
    battery_check_add(&b->battery, in->battery_mv);
    const bool held = released_after_hold(b, in->button);
    if (!b->on) {
        if (held && !in->laptop) {
            const bench_program_t series = {.kind = BENCH_SERIES, .left = true, .right = true};
            return start(b, &series, in);
        }
        return in->start != NULL && !in->stop ? start(b, in->start, in) : BENCH_OFF;
    }
    if (in->counts_ok) {
        b->left_moved = (int32_t)((uint32_t)in->left - (uint32_t)b->left_start);
        b->right_moved = (int32_t)((uint32_t)in->right - (uint32_t)b->right_start);
        wheel_check_step(&b->wheels, in->left, in->right);
    }
    if (in->battery_mv < b->lowest_mv) {
        b->lowest_mv = in->battery_mv;
    }
    const bench_end_t stop = what_stops_it(b, in);
    if (stop != BENCH_NOTHING_YET) {
        bench_stop(b, stop);
        return BENCH_OFF;
    }
    uint32_t ms = 0u;
    if (in->now_us >= b->step_ends_us) {
        b->step++;
        if (bench_step_at(&b->program, b->step, left, right, &ms)) {
            b->step_ends_us = in->now_us + 1000 * (int64_t)ms;
        }
    }
    if (!bench_step_at(&b->program, b->step, left, right, &ms)) {
        *left = *right = 0.0f;
        bench_stop(b, BENCH_DONE);
        return BENCH_OFF;
    }
    return BENCH_DRIVE;
}

static bool parse_side(const char *word, bench_program_t *p) {
    const bool both = strcmp(word, "both") == 0;
    p->left = both || strcmp(word, "left") == 0;
    p->right = both || strcmp(word, "right") == 0;
    return p->left || p->right;
}

/* Digits with at most one decimal point, and a minus in front if allowed. */
static bool parse_number(const char *word, bool minus_allowed, float *value) {
    const char *p = word + (minus_allowed && word[0] == '-' ? 1 : 0);
    const size_t whole = strspn(p, "0123456789");
    size_t decimals = 0;
    p += whole;
    if (*p == '.') {
        decimals = strspn(++p, "0123456789");
        p += decimals;
    }
    if (*p != 0 || whole + decimals == 0) {
        return false;
    }
    *value = strtof(word, NULL);
    return true;
}

bench_typed_t bench_parse(const char *line, bench_program_t *program) {
    char text[48];
    const char *words[4] = {"", "", "", ""};
    size_t n = 0;
    if (strlen(line) >= sizeof text) {
        return BENCH_TYPED_NONSENSE;
    }
    strcpy(text, line);
    for (char *p = text; *p != 0;) {
        if (*p == ' ') {
            *p++ = 0;
            continue;
        }
        if (n == 4) {
            return BENCH_TYPED_NONSENSE;
        }
        words[n++] = p;
        p += strcspn(p, " ");
    }
    bench_program_t p = {0};
    float ms;
    if (n == 1 && strcmp(words[0], "sensors") == 0) {
        return BENCH_TYPED_SENSORS;
    }
    if (n == 1 && strcmp(words[0], "help") == 0) {
        return BENCH_TYPED_HELP;
    }
    if (n == 1 && strcmp(words[0], "series") == 0) {
        p = (bench_program_t){.kind = BENCH_SERIES, .left = true, .right = true};
    } else if (n == 3 && strcmp(words[0], "outputs") == 0 && parse_side(words[1], &p) && p.left != p.right &&
               strcmp(words[2], "unplugged") == 0) {
        p.kind = BENCH_OUTPUTS;
    } else if (n == 4 && strcmp(words[0], "burst") == 0 && parse_side(words[1], &p) &&
               parse_number(words[2], true, &p.volts) && fabsf(p.volts) <= BENCH_MAX_VOLTS &&
               p.volts != 0.0f && parse_number(words[3], false, &ms) && ms >= (float)BENCH_MIN_MS &&
               ms <= (float)BENCH_MAX_MS) {
        p.kind = BENCH_BURST;
        p.ms = (uint32_t)ms;
    } else {
        return BENCH_TYPED_NONSENSE;
    }
    *program = p;
    return BENCH_TYPED_PROGRAM;
}

bool bench_imu_add(bench_imu_t *now, const imu_reading_t *reading, uint32_t missed, int64_t time_us,
                   bench_imu_t *out) {
    bool ready = false;
    const int64_t took = time_us - now->start_us;
    if (now->samples > 0u && took >= BENCH_IMU_US) {
        const float n = (float)now->samples;
        *out = *now;
        out->fwd_g /= n;
        out->up_g /= n;
        out->gyro /= n;
        out->hz = (n + (float)now->missed) * 1e6f / (float)took;
        ready = true;
    }
    if (now->samples == 0u || ready) {
        *now = (bench_imu_t){
            .start_us = time_us, .gyro_low = reading->gyro_rad_s, .gyro_high = reading->gyro_rad_s};
    }
    now->samples++;
    now->missed += missed;
    now->old_accel += reading->accel_new ? 0u : 1u;
    now->fwd_g += reading->accel_fwd_g;
    now->up_g += reading->accel_up_g;
    now->gyro += reading->gyro_rad_s;
    now->gyro_low = fminf(now->gyro_low, reading->gyro_rad_s);
    now->gyro_high = fmaxf(now->gyro_high, reading->gyro_rad_s);
    return ready;
}
