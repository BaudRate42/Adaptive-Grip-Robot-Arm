/*
 * fsr_cal.h - converts the FSR reading into newtons.
 *
 * The reading is stored as a ratio: ADC value / 4095. Because the FSR
 * divider and the ADC both run from the same 3 V supply, the ratio does not
 * change if that supply drifts a little (Section IV-B).
 *
 * The conversion uses a calibration table of (ratio, force) points measured
 * with known weights. Between points it draws a straight line. The laptop
 * script fsr_calibrate.py measures the table and uploads it with the
 * FSRCAL command, so no reflashing is needed.
 */
#ifndef FSR_CAL_H
#define FSR_CAL_H

#include <stdbool.h>
#include "config.h"

typedef struct {
    int   n;                              /* number of points in use      */
    float ratio[FSR_CAL_MAX_POINTS];      /* rising ADC ratios, 0 to 1     */
    float force[FSR_CAL_MAX_POINTS];      /* matching forces in newtons    */
    bool  measured;                       /* false = rough default table   */
} fsr_cal_t;

extern fsr_cal_t g_fsr_cal;

/* Loads a rough table so the code runs before calibration. It is NOT
 * accurate; calibrate before trusting any force value.                   */
void fsr_cal_defaults(fsr_cal_t *cal);

/* Replaces the table. Ratios must rise and forces must not fall.
 * Returns false (and leaves the table unchanged) if the data is invalid. */
bool fsr_cal_load(fsr_cal_t *cal, int n, const float *ratio, const float *force);

/* ADC ratio (0 to 1) to force in newtons. */
float fsr_cal_force(const fsr_cal_t *cal, float ratio);

#endif /* FSR_CAL_H */
