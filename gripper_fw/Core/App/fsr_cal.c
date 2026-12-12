/*
 * fsr_cal.c - FSR calibration table (see fsr_cal.h).
 */
#include "fsr_cal.h"

fsr_cal_t g_fsr_cal;

void fsr_cal_defaults(fsr_cal_t *cal)
{
    /* Rough curve for a 10 kOhm divider and a typical FSR whose resistance
     * is about 6 kOhm at 1 N and falls roughly in proportion to 1/force.
     * Replace it with a measured table (fsr_calibrate.py).               */
    static const float r[] = {0.000f, 0.333f, 0.625f, 0.769f, 0.893f, 0.943f};
    static const float f[] = {0.0f,   0.3f,   1.0f,   2.0f,   5.0f,   10.0f};
    (void)fsr_cal_load(cal, (int)(sizeof(r) / sizeof(r[0])), r, f);
    cal->measured = false;
}

bool fsr_cal_load(fsr_cal_t *cal, int n, const float *ratio, const float *force)
{
    if (n < 2 || n > FSR_CAL_MAX_POINTS) {
        return false;
    }
    for (int i = 0; i < n; i++) {
        if (ratio[i] < 0.0f || ratio[i] > 1.0f || force[i] < 0.0f) {
            return false;
        }
        if (i > 0 && (ratio[i] <= ratio[i - 1] || force[i] < force[i - 1])) {
            return false;
        }
    }
    cal->n = n;
    for (int i = 0; i < n; i++) {
        cal->ratio[i] = ratio[i];
        cal->force[i] = force[i];
    }
    cal->measured = true;
    return true;
}

float fsr_cal_force(const fsr_cal_t *cal, float ratio)
{
    if (cal->n < 2) {
        return 0.0f;
    }
    if (ratio <= cal->ratio[0]) {
        return cal->force[0];
    }
    /* find the segment that contains the ratio; past the last point, keep
     * using the last segment (a straight-line extension)                   */
    int i = 1;
    while (i < cal->n - 1 && ratio > cal->ratio[i]) {
        i++;
    }
    float r0 = cal->ratio[i - 1], r1 = cal->ratio[i];
    float f0 = cal->force[i - 1], f1 = cal->force[i];
    float f = f0 + (f1 - f0) * (ratio - r0) / (r1 - r0);
    return (f < 0.0f) ? 0.0f : f;
}
