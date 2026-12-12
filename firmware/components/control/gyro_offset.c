#include "gyro_offset.h"

#include <math.h>

void gyro_offset_add(gyro_offset_t *g, float rate) {
    if (g->periods == 0u) {
        g->sum = 0.0f;
        g->lowest = rate;
        g->highest = rate;
    }
    g->sum += rate;
    g->lowest = rate < g->lowest ? rate : g->lowest;
    g->highest = rate > g->highest ? rate : g->highest;
    if (!(g->highest - g->lowest <= GYRO_OFFSET_SPREAD_RAD_S)) {
        g->periods = 0u; /* moved: start again */
        return;
    }
    if (++g->periods < GYRO_OFFSET_PERIODS) {
        return;
    }
    g->periods = 0u;
    float mean = g->sum / (float)GYRO_OFFSET_PERIODS;
    if (fabsf(mean) <= GYRO_OFFSET_MAX_RAD_S) {
        g->offset = mean;
        g->known = true;
    }
}
