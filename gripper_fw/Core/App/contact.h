/*
 * contact.h - turns one frame of tactile-array readings into the three
 * things the grasp logic uses (Section IV-C):
 *   - how many points are pressed (n_active)
 *   - how hard they are pressed in total (sum, an uncalibrated number)
 *   - where the center of the contact is (u_mm along the finger,
 *     v_mm across it, both measured from the middle of the array)
 *
 * The baseline is recorded with the jaw open, so readings that are always
 * slightly above zero do not count as contact.
 */
#ifndef CONTACT_H
#define CONTACT_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

typedef struct {
    uint32_t acc[TACTILE_POINTS];     /* running sums while recording       */
    uint16_t peak[TACTILE_POINTS];    /* highest value seen while recording */
    uint16_t base[TACTILE_POINTS];    /* final baseline per point           */
    uint16_t frames;                  /* frames recorded so far             */
    bool     ready;                   /* baseline finished                  */
} contact_baseline_t;

typedef struct {
    int   n_active;
    float sum;
    float u_mm;
    float v_mm;
} contact_metrics_t;

void contact_baseline_start(contact_baseline_t *b);
void contact_baseline_add(contact_baseline_t *b, const uint16_t *raw);
/* Finishes recording. Each point's baseline becomes its highest value seen,
 * so normal noise never counts as contact.                                  */
void contact_baseline_finish(contact_baseline_t *b);

/* margin: counts above the baseline needed to count a point as pressed */
void contact_compute(const contact_baseline_t *b, const uint16_t *raw,
                     int margin, contact_metrics_t *out);

/* Position of register index k on the jaw, in mm from the array center. */
void contact_point_uv(int k, float *u_mm, float *v_mm);

#endif /* CONTACT_H */
