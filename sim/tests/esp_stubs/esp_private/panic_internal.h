/* Stand-in for ESP-IDF's esp_private/panic_internal.h. */
#pragma once
typedef struct {
    int core;
} panic_info_t;
