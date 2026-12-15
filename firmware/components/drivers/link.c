#include "link.h"

#include <stdio.h>

#include "driver/uart.h"
#include "driver/uart_vfs.h"

#define PORT UART_NUM_0
#define RECEIVE_BYTES 256
#define SEND_BYTES 2048 /* only some 60 characters fit: ESP-IDF queues them one by one */

static bool ready;

bool link_init(void) {
    if (!ready) {
        /* Typed characters then collect in a buffer, instead of in the port's own 128 bytes. */
        ready = uart_driver_install(PORT, RECEIVE_BYTES, SEND_BYTES, 0, NULL, 0) == ESP_OK;
        if (ready) {
            uart_vfs_dev_use_driver(PORT);
        }
    }
    return ready;
}

size_t link_read(char *out, size_t size) {
    int n = ready ? uart_read_bytes(PORT, out, size, 0) : 0;
    return n > 0 ? (size_t)n : 0;
}

void link_write(const char *text) {
    fputs(text, stdout);
    fflush(stdout);
}
