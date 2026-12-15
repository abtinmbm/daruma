/*
 * Commands typed on the laptop. There is none that arms the robot, on purpose: only the button does.
 *
 * Plain C99 with no ESP-IDF dependency.
 */
#ifndef DARUMA_COMMAND_H
#define DARUMA_COMMAND_H

#include <stdbool.h>
#include <stddef.h>

#include "robot.h"

typedef enum {
    COMMAND_UNKNOWN,
    COMMAND_STOP,
    COMMAND_SHOW,
    COMMAND_SET,      /* gain and value are set */
    COMMAND_LOG_ALL,  /* telemetry all the time */
    COMMAND_LOG_RUNS, /* only during a run */
    COMMAND_HELP
} command_kind_t;

typedef struct {
    command_kind_t kind;
    robot_gain_t gain;
    float value;
} command_t;

/* Any line with stop in it is a stop, in capitals too: there may be forgotten characters in front of it that
 * don't show during a run. Everything else has to be right to the end, or it is COMMAND_UNKNOWN. Numbers are
 * digits with at most one decimal point: no sign, comma or exponent. */
command_t command_parse(const char *line);

#define COMMAND_LINE_SIZE 48

/* The line being typed. All zero to begin with. */
typedef struct {
    char text[COMMAND_LINE_SIZE];
    size_t length;
    bool too_long;
    bool done; /* text was handed out: the next character starts a new line */
} command_line_t;

/* Takes one typed character. Returns true when that ends a line with something in it; line->text is then
 * ready, until the next call. Of a line that doesn't fit only a stop near its end is kept; otherwise text is
 * "?", which is no command. */
bool command_line_add(command_line_t *line, char c);

#endif /* DARUMA_COMMAND_H */
