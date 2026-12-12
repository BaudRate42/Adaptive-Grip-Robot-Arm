/*
 * tof_stats.h - running statistics for the STATS command.
 *
 * Collects a set number of readings (good and bad) and reports how many
 * were good, their average, their spread (standard deviation), the
 * smallest and largest, and the actual reading rate. No hardware code, so
 * it is tested on the laptop (host_tests).
 */
#ifndef TOF_STATS_H
#define TOF_STATS_H

#include <stdbool.h>
#include <stdint.h>
#include "util.h"

typedef struct {
    uint32_t target;    /* readings to collect; 0 = not running            */
    uint32_t n;         /* readings seen so far (good and bad)             */
    uint32_t valid;     /* good readings (range status 0)                  */
    float    mean;      /* average of the good readings (mm)               */
    float    m2;        /* running sum of squared differences (Welford)    */
    uint16_t min_mm;
    uint16_t max_mm;
    uint32_t t_first;   /* time of the first reading (ms)                  */
    uint32_t t_last;    /* time of the latest reading (ms)                 */
} tof_stats_t;

void stats_start(tof_stats_t *s, uint32_t target);
bool stats_running(const tof_stats_t *s);

/* Adds one reading. Returns true when this reading completes the set;
 * the results stay in s until the next stats_start().                    */
bool stats_add(tof_stats_t *s, uint32_t t_ms, uint16_t mm, uint8_t status);

float stats_std(const tof_stats_t *s);       /* sample standard deviation */
float stats_rate_hz(const tof_stats_t *s);   /* readings per second       */

/* "STATS n=... valid=... invalid=... mean=... std=... min=... max=... rate_hz=..." */
void stats_format(const tof_stats_t *s, strbuf_t *out);

#endif /* TOF_STATS_H */
