/* Stand-in for ESP-IDF's esp_attr.h. */
#pragma once
#define IRAM_ATTR
#define WORD_ALIGNED_ATTR __attribute__((aligned(4)))
