#include "telemetry.h"

#include <inttypes.h>
#include <stdio.h>

/* put is written by one task only, got by the other. Release and acquire make the record itself visible to
 * the other core before the number that announces it. */
void telemetry_put(telemetry_ring_t *ring, const telemetry_t *record) {
    const uint32_t put = ring->put;
    if (put - __atomic_load_n(&ring->got, __ATOMIC_ACQUIRE) >= TELEMETRY_RECORDS) {
        __atomic_store_n(&ring->lost, ring->lost + 1u, __ATOMIC_RELAXED);
        return;
    }
    ring->records[put % TELEMETRY_RECORDS] = *record;
    __atomic_store_n(&ring->put, put + 1u, __ATOMIC_RELEASE);
}

bool telemetry_get(telemetry_ring_t *ring, telemetry_t *record) {
    const uint32_t got = ring->got;
    if (__atomic_load_n(&ring->put, __ATOMIC_ACQUIRE) == got) {
        return false;
    }
    *record = ring->records[got % TELEMETRY_RECORDS];
    __atomic_store_n(&ring->got, got + 1u, __ATOMIC_RELEASE);
    return true;
}

uint32_t telemetry_lost(const telemetry_ring_t *ring) {
    return __atomic_load_n(&ring->lost, __ATOMIC_RELAXED);
}

bool telemetry_add(telemetry_group_t *group, const telemetry_t *record) {
    const bool switched = record->on != group->last.on;
    group->last = *record;
    group->periods++;
    group->old_accel += record->accel_old ? 1u : 0u;
    group->missed += record->missed;
    if (record->work_us > group->work_us) {
        group->work_us = record->work_us;
    }
    return switched || group->periods >= TELEMETRY_PERIODS;
}

void telemetry_line(telemetry_group_t *group, uint32_t lost, char *out, size_t size) {
    const telemetry_t *r = &group->last;
    snprintf(out, size,
             "T,%" PRId64 ",%" PRIu32 ",%d,%d,%.5g,%.5g,%.5g,%.5g,%.5g,%.5g,%" PRId32 ",%" PRId32 ",%" PRIu32
             ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32,
             r->time_us, group->periods, r->on ? 1 : 0, (int)r->reason, (double)r->tilt, (double)r->lean_ref,
             (double)r->accel_angle, (double)r->gyro, (double)r->speed, (double)r->volts, r->left, r->right,
             r->battery_mv, group->old_accel, group->missed, group->work_us, lost);
    group->periods = group->old_accel = group->missed = group->work_us = 0u;
}
