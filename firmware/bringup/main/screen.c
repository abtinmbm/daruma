#include "screen.h"

#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>

#include "bench_task.h"
#include "command.h"
#include "comp_filter.h"
#include "link.h"

#define COUNTS_PER_TURN 1320.0f
#define DEG 57.29578f
#define ANSWER_PERIODS 10

static command_line_t typed;
static bool mid_line;    /* typed characters are on the screen, without a newline yet */
static bool after_enter; /* the last character ended a line with CR */
static bool show_sensors;
static uint32_t events_seen, imu_seen, step_seen;
static uint32_t quiet;   /* periods since the sensors were last shown, when the IMU doesn't set the pace */
static uint32_t waiting; /* periods left to wait for the answer to a start */

__attribute__((format(printf, 1, 2))) static void say(const char *format, ...) {
    char text[256];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof text, format, args);
    va_end(args);
    if (mid_line) {
        link_write("\n");
        mid_line = false;
    }
    link_write(text);
    link_write("\n");
}

void screen_help(void) {
    say("BENCH PROGRAM, not the robot's own firmware. WHEELS OFF THE GROUND.");
    say("sensors              show or stop showing the sensors");
    say("outputs SIDE unplugged");
    say("                     left or right: full voltage one way, 0, the other way, 0, 8 s each.");
    say("                     Pull BOTH white motor plugs first: the program can't tell if they are in");
    say("burst SIDE VOLTS MS  left, right or both; up to 6 V (minus: backwards), 50 to 1000 ms");
    say("series               both, forward and back, 2 to 6 V, 5 s");
    say("                     without a laptop: hold the button for a second and let go. Once a command");
    say("                     has been typed the button only stops, until the next restart");
    say("Any key or the button stops the motors.");
}

static const char *end_text(bench_end_t end) {
    switch (end) {
        case BENCH_NOTHING_YET:
            return "nothing yet";
        case BENCH_DONE:
            return "done";
        case BENCH_KEY:
            return "STOPPED by a key";
        case BENCH_BUTTON:
            return "STOPPED by the button";
        case BENCH_BATTERY:
            return "STOPPED: battery low or can't be read (a start needs 10.0 V for 2 s)";
        case BENCH_ENCODERS:
            return "STOPPED: encoders can't be read";
        case BENCH_TURNED:
            return "STOPPED: a wheel turned. Unplug BOTH motors for this test";
        case BENCH_OTHER_WHEEL:
            return "STOPPED: the OTHER wheel moved. Motor, encoder or input wires swapped or loose";
        case BENCH_MOTORS:
            return "STOPPED: the motor driver refused, or a command came too late (see failed waits in "
                   "sensors)";
        case BENCH_APART:
            return "STOPPED: one wheel much faster than the other. Loose input wire?";
        case BENCH_STUCK:
            return "not started: the button is down, so it couldn't stop the motors";
    }
    return "?";
}

static void say_step(const bench_status_t *s) {
    float left;
    float right;
    uint32_t ms;
    if (!bench_step_at(&s->program, s->step, &left, &right, &ms)) {
        return;
    }
    if (s->program.kind == BENCH_OUTPUTS) {
        const float volts = s->program.left ? left : right;
        /* The left motor is turned round in motors.c, so forward is - there. */
        const bool plus = s->program.left ? volts < 0.0f : volts > 0.0f;
        say("%s driver, red probe on OUT1, black on OUT2: should read %s for %" PRIu32 " s",
            s->program.left ? "Left" : "Right", volts == 0.0f ? "0 V" : (plus ? "+ pack" : "- pack"),
            ms / 1000u);
    } else if (left != 0.0f || right != 0.0f) {
        say("Left %+.1f V, right %+.1f V, %" PRIu32 " ms", (double)left, (double)right, ms);
    }
}

/* Only for a burst: after a series both ends are about where they began. This can't know which way the wheel
 * really turned, so it must not say that all is well, or which wires to swap. */
static void say_count(const char *side, int32_t moved, float volts) {
    const char *what =
        (moved > 0) == (volts > 0.0f) ? "same sign as the voltage" : "OPPOSITE sign to the voltage";
    if (moved <= BENCH_STILL_COUNTS && moved >= -BENCH_STILL_COUNTS) {
        what = "DIDN'T TURN, or its encoder isn't connected";
    }
    say("%s: %+" PRId32 " counts, %s", side, moved, what);
}

static void say_result(const bench_status_t *s) {
    say("Motors off: %s", end_text(s->end));
    if (!s->ran) {
        return;
    }
    if (s->end == BENCH_DONE && s->program.kind == BENCH_BURST) {
        if (s->program.left) {
            say_count("Left", s->left_moved, s->program.volts);
        }
        if (s->program.right) {
            say_count("Right", s->right_moved, s->program.volts);
        }
        say("Did the wheel really turn %s? If not, stop here: motor wires first, then look at the sign",
            s->program.volts > 0.0f ? "FORWARD" : "BACKWARD");
    } else {
        say("Left %+" PRId32 " counts, right %+" PRId32 " counts", s->left_moved, s->right_moved);
    }
    say("Battery %" PRIu32 " mV now, %" PRIu32 " mV at the lowest; wheels at most %" PRIu32 " counts apart",
        s->battery_mv, s->lowest_mv, s->wheels_apart);
}

static void say_sensors(const bench_status_t *s) {
    const bench_imu_t *i = &s->imu;
    if (!s->imu_ready) {
        say("IMU: setup FAILED (wiring, power, or wrong identity)");
    } else if (s->imu_count == imu_seen) {
        say("IMU: NO SAMPLES, %" PRIu32 " waits failed. Look at the INT1 wire", s->imu_failures);
    } else {
        say("IMU: %.1f Hz | forward %+.3f g, up %+.3f g, tilt %+.1f deg | gyro %+.2f deg/s, spread %.2f | "
            "missed %" PRIu32 ", old accel %" PRIu32 ", failed waits %" PRIu32,
            (double)i->hz, (double)i->fwd_g, (double)i->up_g,
            (double)(DEG * comp_filter_accel_angle(i->fwd_g, i->up_g)), (double)(DEG * i->gyro),
            (double)(DEG * (i->gyro_high - i->gyro_low)), i->missed, i->old_accel, s->imu_failures);
    }
    say("     left %+" PRId32 " (%+.2f turns), right %+" PRId32 " (%+.2f turns)%s | battery %" PRIu32
        " mV | button %s",
        s->left, (double)((float)s->left / COUNTS_PER_TURN), s->right,
        (double)((float)s->right / COUNTS_PER_TURN), s->counts_ok ? "" : " ENCODERS CAN'T BE READ",
        s->battery_mv, s->button ? "DOWN" : "up");
}

static void obey(const char *line) {
    bench_program_t program;
    const bench_typed_t what = bench_parse(line, &program);
    if (what != BENCH_TYPED_NONSENSE) { /* a disturbance on the wire doesn't count */
        bench_laptop_used();
    }
    switch (what) {
        case BENCH_TYPED_PROGRAM:
            bench_request(&program);
            waiting = ANSWER_PERIODS;
            break;
        case BENCH_TYPED_SENSORS:
            show_sensors = !show_sensors;
            quiet = 0;
            break;
        case BENCH_TYPED_HELP:
            screen_help();
            break;
        case BENCH_TYPED_NONSENSE:
            say("Not a command, or numbers outside the limits. Try help");
            break;
    }
}

static void read_typed(const bench_status_t *s) {
    char c;
    while (waiting == 0 && link_read(&c, 1) == 1) {
        if (s->on) {
            if (c != '\n' || !after_enter) { /* some terminals send both for one Enter */
                bench_request_stop();
            }
            after_enter = false;
            typed = (command_line_t){0};
        } else if (command_line_add(&typed, c)) {
            after_enter = c == '\r';
            obey(typed.text);
        } else if (!typed.done) {
            const char echo[] = {c, 0};
            link_write(echo);
            mid_line = true;
        }
    }
}

void screen_period(void) {
    const bench_status_t s = bench_status();
    if (s.events != events_seen) {
        events_seen = s.events;
        waiting = 0;
        if (s.on) {
            say_step(&s);
        } else {
            say_result(&s);
        }
        step_seen = s.step;
    } else if (s.on && s.step != step_seen) {
        step_seen = s.step;
        say_step(&s);
    } else if (waiting > 0 && --waiting == 0) {
        bench_request_stop(); /* so it can't start later */
        say("No answer: the bench task isn't running");
    }
    if (show_sensors && !s.on && (s.imu_count != imu_seen || ++quiet >= 60)) {
        say_sensors(&s);
        quiet = 0;
    }
    imu_seen = s.imu_count;
    read_typed(&s);
}
