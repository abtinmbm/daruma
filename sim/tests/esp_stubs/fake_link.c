/* The serial link: what the test typed goes in, what the firmware wrote comes out. */
#include <string.h>

#include "link.h"

static char typed[256], written[16384];
static size_t typed_at;

void fake_type(const char *text) {
    strncpy(typed, text, sizeof typed - 1);
    typed_at = 0;
}

/* Everything since the last call. */
const char *fake_written(void) {
    static char out[sizeof written];
    strcpy(out, written);
    written[0] = 0;
    return out;
}

bool link_init(void) {
    return true;
}

size_t link_read(char *out, size_t size) {
    size_t n = 0;
    while (n < size && typed[typed_at] != 0) {
        out[n++] = typed[typed_at++];
    }
    return n;
}

void link_write(const char *text) {
    strncat(written, text, sizeof written - strlen(written) - 1);
}
