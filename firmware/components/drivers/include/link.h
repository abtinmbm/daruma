/*
 * The serial link to the laptop, through the USB port labelled UART. Also carries the log.
 */
#ifndef DARUMA_LINK_H
#define DARUMA_LINK_H

#include <stdbool.h>
#include <stddef.h>

/* Call once at boot. Until then, or if it returns false, the log still works but nothing can be typed. */
bool link_init(void);

/* What has been typed since the last call, at most size characters. Doesn't wait. */
size_t link_read(char *out, size_t size);

/* May wait until there is room to send. Not for the control task. */
void link_write(const char *text);

#endif /* DARUMA_LINK_H */
