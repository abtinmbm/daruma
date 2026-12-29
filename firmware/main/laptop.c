#include "laptop.h"

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "command.h"
#include "control_task.h"
#include "link.h"
#include "telemetry.h"

#define TAIL_LINES 26 /* telemetry goes on for half a second after a run, to show the fall */
#define ANSWER_PERIODS 10

static const char HELP[] =
    "stop             motors off\n"
    "show             gains and health\n"
    "set GAIN VALUE   only with the motors off, until the next restart, e.g. set angle_kp 90\n"
    "log all          telemetry all the time\n"
    "log runs         telemetry during runs only (as at the start)\n"
    "Arming: hold the button for a second and let go. It can't be done from here.";

static uint32_t events_seen;
static bool offset_seen;
static bool log_all;
static bool columns_sent;
static bool on;       /* in the last record */
static uint32_t tail; /* lines still to send after a run */
static telemetry_group_t group;
static command_line_t typed;
static bool mid_line; /* typed characters are on the screen, without a newline yet */
static uint32_t answers_seen;
static uint32_t waiting; /* periods left to wait for the answer to a set */
static robot_gain_t asked;

__attribute__((format(printf, 1, 2))) static void say(const char *format, ...) {
    char text[TELEMETRY_LINE_SIZE];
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
        case ROBOT_LAPTOP:
            return "stopped from the laptop";
        case ROBOT_RUNAWAY:
            return "wheels too fast for a second: off the ground?";
    }
    return "?";
}

/* Read by sim/src/daruma/telemetry.py: sent before the first line of a run, so each run in a log has its
 * gains. */
static void say_gains(const control_status_t *s) {
    char text[160] = "G";
    for (int i = 0; i < ROBOT_GAINS; i++) {
        size_t n = strlen(text);
        snprintf(text + n, sizeof text - n, ",%s=%.6g", ROBOT_GAIN_NAMES[i], (double)s->gains[i]);
    }
    say("%s", text);
}

static void say_events(const control_status_t *s) {
    if (s->gyro_offset_known && !offset_seen) {
        offset_seen = true;
        say("Gyro offset %.4f rad/s", (double)s->gyro_offset);
    }
    if (s->events != events_seen) {
        events_seen = s->events;
        say("Motors %s (%s), battery %" PRIu32 " mV, wheels at most %" PRIu32 " counts apart",
            s->on ? "ON" : "off", s->on ? "armed" : reason_text(s->reason), s->battery_mv, s->wheels_apart);
    }
}

static void send_telemetry(void) {
    telemetry_t record;
    while (control_next_record(&record)) {
        if (record.on && !on) {
            const control_status_t s = control_status(); /* the gains can't change during a run */
            say_gains(&s);
        }
        on = record.on;
        if (!telemetry_add(&group, &record)) {
            continue;
        }
        char line[TELEMETRY_LINE_SIZE];
        telemetry_line(&group, control_lost_records(), line, sizeof line);
        if (record.on) {
            tail = TAIL_LINES;
        }
        if (!log_all && tail == 0) {
            continue;
        }
        tail -= tail > 0 ? 1u : 0u;
        if (!columns_sent) {
            columns_sent = true;
            say("C," TELEMETRY_COLUMNS);
        }
        say("%s", line);
    }
}

static void show(const control_status_t *s) {
    if (s->running) { /* else it never said what they are */
        say_gains(s);
    }
    say("Motors %s, battery %" PRIu32 " mV, control task %s, %" PRIu32
        " bytes of its stack never used, %" PRIu32 " records lost",
        s->on ? "ON" : "off", s->battery_mv, s->running ? "running" : "NOT RUNNING", control_stack_left(),
        control_lost_records());
}

static void obey(const command_t *c, const control_status_t *s) {
    if (!s->running && (c->kind == COMMAND_STOP || c->kind == COMMAND_SET)) {
        say("The control task isn't running: the motors are off, and nothing was changed");
        return;
    }
    switch (c->kind) {
        case COMMAND_STOP:
            control_request_stop();
            say("Stop sent");
            break;
        case COMMAND_SHOW:
            show(s);
            break;
        case COMMAND_SET:
            asked = c->gain;
            answers_seen = s->gain_answers;
            waiting = ANSWER_PERIODS;
            control_request_gain(c->gain, c->value);
            break;
        case COMMAND_LOG_ALL:
            log_all = true;
            say("Telemetry all the time");
            break;
        case COMMAND_LOG_RUNS:
            log_all = false;
            say("Telemetry during runs only");
            break;
        case COMMAND_HELP:
            link_write("\n");
            link_write(HELP);
            say("%s", "");
            break;
        case COMMAND_UNKNOWN:
            say("Not a command, nothing changed. Try help");
            break;
    }
}

/* The answer comes from the control task, with the value it really uses now. */
static void say_answer(const control_status_t *s) {
    if (s->gain_answers == answers_seen) {
        if (--waiting == 0) {
            say("No answer from the control task. Look at show before arming");
        }
        return;
    }
    waiting = 0;
    const char *what = "is now";
    if (s->gain_answer == ROBOT_GAIN_MOTORS_ON) {
        what = "NOT changed, the motors are on. Still";
    } else if (s->gain_answer == ROBOT_GAIN_BAD) {
        what = "NOT changed, that value can't be used. Still";
    }
    say("%s %s %.6g", ROBOT_GAIN_NAMES[asked], what, (double)s->gains[asked]);
}

static void read_typed(const control_status_t *s) {
    char c;
    while (waiting == 0 && link_read(&c, 1) == 1) {
        if (command_line_add(&typed, c)) {
            const command_t command = command_parse(typed.text);
            obey(&command, s);
        } else if (!typed.done && !log_all && tail == 0) { /* the terminal doesn't show it by itself */
            const char echo[] = {c, 0};
            link_write(echo);
            mid_line = true;
        }
    }
}

void laptop_period(void) {
    const control_status_t s = control_status();
    say_events(&s);
    send_telemetry();
    if (waiting > 0) {
        say_answer(&s);
    }
    read_typed(&s);
}
