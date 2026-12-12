/*
 * tof_stats.c - see tof_stats.h.
 *
 * The spread is computed with Welford's method, which updates the average
 * and the sum of squared differences one reading at a time. It needs no
 * buffer and does not lose precision the way "sum of squares minus square
 * of sum" does when the readings are large and the spread is small.
 */
#include "tof_stats.h"
#include <math.h>
#include <string.h>

void stats_start(tof_stats_t *s, uint32_t target)
{
    memset(s, 0, sizeof(*s));
    s->target = target;
    s->min_mm = 0xFFFFu;
}

bool stats_running(const tof_stats_t *s)
{
    return s->target > 0u && s->n < s->target;
}

bool stats_add(tof_stats_t *s, uint32_t t_ms, uint16_t mm, uint8_t status)
{
    if (!stats_running(s)) {
        return false;
    }
    if (s->n == 0u) {
        s->t_first = t_ms;
    }
    s->t_last = t_ms;
    s->n++;
    if (status == 0u) {
        s->valid++;
        float x = (float)mm;
        float d = x - s->mean;
        s->mean += d / (float)s->valid;
        s->m2 += d * (x - s->mean);
        if (mm < s->min_mm) s->min_mm = mm;
        if (mm > s->max_mm) s->max_mm = mm;
    }
    return s->n == s->target;
}

float stats_std(const tof_stats_t *s)
{
    if (s->valid < 2u) {
        return 0.0f;
    }
    return sqrtf(s->m2 / (float)(s->valid - 1u));
}

float stats_rate_hz(const tof_stats_t *s)
{
    if (s->n < 2u || s->t_last == s->t_first) {
        return 0.0f;
    }
    return (float)(s->n - 1u) * 1000.0f / (float)(s->t_last - s->t_first);
}

void stats_format(const tof_stats_t *s, strbuf_t *out)
{
    sb_str(out, "STATS n=");      sb_uint(out, s->n);
    sb_str(out, " valid=");       sb_uint(out, s->valid);
    sb_str(out, " invalid=");     sb_uint(out, s->n - s->valid);
    sb_str(out, " mean=");        sb_float(out, s->mean, 2);
    sb_str(out, " std=");         sb_float(out, stats_std(s), 3);
    sb_str(out, " min=");         sb_uint(out, s->valid ? s->min_mm : 0u);
    sb_str(out, " max=");         sb_uint(out, s->max_mm);
    sb_str(out, " rate_hz=");     sb_float(out, stats_rate_hz(s), 1);
}
