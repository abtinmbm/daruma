#include "command.h"

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#define MAX_WORDS 3

static bool parse_number(const char *word, float *value) {
    size_t digits = strspn(word, "0123456789");
    const char *rest = word + digits;
    if (*rest == '.') {
        rest++;
        size_t decimals = strspn(rest, "0123456789");
        digits += decimals;
        rest += decimals;
    }
    if (digits == 0 || *rest != 0) {
        return false;
    }
    *value = strtof(word, NULL);
    return true;
}

static bool parse_gain(const char *word, robot_gain_t *gain) {
    for (int i = 0; i < ROBOT_GAINS; i++) {
        if (strcmp(word, ROBOT_GAIN_NAMES[i]) == 0) {
            *gain = (robot_gain_t)i;
            return true;
        }
    }
    return false;
}

static bool has_stop(const char *text) {
    static const char STOP[] = "stop";
    size_t found = 0;
    for (; *text != 0 && STOP[found] != 0; text++) {
        const char c = (char)tolower((unsigned char)*text);
        found = c == STOP[found] ? found + 1u : (c == STOP[0] ? 1u : 0u);
    }
    return STOP[found] == 0;
}

command_t command_parse(const char *line) {
    command_t c = {.kind = COMMAND_UNKNOWN};
    if (has_stop(line)) {
        c.kind = COMMAND_STOP;
        return c;
    }
    char text[COMMAND_LINE_SIZE];
    if (strlen(line) >= sizeof text) {
        return c;
    }
    strcpy(text, line);
    const char *words[MAX_WORDS] = {"", "", ""};
    int n = 0;
    for (char *p = text; *p != 0;) {
        if (*p == ' ') {
            *p++ = 0;
            continue;
        }
        if (n == MAX_WORDS) {
            return c;
        }
        words[n++] = p;
        p += strcspn(p, " ");
    }
    if (n == 1 && strcmp(words[0], "show") == 0) {
        c.kind = COMMAND_SHOW;
    } else if (n == 1 && strcmp(words[0], "help") == 0) {
        c.kind = COMMAND_HELP;
    } else if (n == 2 && strcmp(words[0], "log") == 0 && strcmp(words[1], "all") == 0) {
        c.kind = COMMAND_LOG_ALL;
    } else if (n == 2 && strcmp(words[0], "log") == 0 && strcmp(words[1], "runs") == 0) {
        c.kind = COMMAND_LOG_RUNS;
    } else if (n == 3 && strcmp(words[0], "set") == 0 && parse_gain(words[1], &c.gain) &&
               parse_number(words[2], &c.value)) {
        c.kind = COMMAND_SET;
    }
    return c;
}

bool command_line_add(command_line_t *line, char c) {
    if (line->done) {
        *line = (command_line_t){0};
    }
    if (c == '\r' || c == '\n') {
        bool complete = line->length > 0 || line->too_long;
        line->text[line->length] = 0;
        if (line->too_long) {
            strcpy(line->text, has_stop(line->text) ? "stop" : "?");
        }
        line->done = true;
        return complete;
    }
    if (c != '\b' && (unsigned char)c < ' ') {
        return false; /* a disturbance on the wire: a 0 would hide everything after it */
    }
    if (c == '\b' || c == 0x7F) {
        line->length -= line->length > 0 ? 1u : 0u;
    } else if (line->length + 1u < sizeof line->text) {
        line->text[line->length++] = c;
    } else {
        line->too_long = true; /* keep the end of it */
        memmove(line->text, line->text + 1, line->length - 1u);
        line->text[line->length - 1u] = c;
    }
    return false;
}
