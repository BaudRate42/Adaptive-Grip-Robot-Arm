/*
 * contact.c - tactile-array contact metrics (see contact.h).
 */
#include "contact.h"
#include <string.h>

void contact_baseline_start(contact_baseline_t *b)
{
    memset(b, 0, sizeof(*b));
}

void contact_baseline_add(contact_baseline_t *b, const uint16_t *raw)
{
    for (int k = 0; k < TACTILE_POINTS; k++) {
        b->acc[k] += raw[k];
        if (raw[k] > b->peak[k]) {
            b->peak[k] = raw[k];
        }
    }
    if (b->frames < 0xFFFFu) {
        b->frames++;
    }
}

void contact_baseline_finish(contact_baseline_t *b)
{
    for (int k = 0; k < TACTILE_POINTS; k++) {
        b->base[k] = b->peak[k];
    }
    b->ready = (b->frames > 0);
}

void contact_point_uv(int k, float *u_mm, float *v_mm)
{
    int row = k / TACTILE_COLS;
    int col = k % TACTILE_COLS;

    /* position from the center of the grid, in units of one pitch */
    float r = (float)row - 0.5f * (float)(TACTILE_ROWS - 1);
    float c = (float)col - 0.5f * (float)(TACTILE_COLS - 1);

#if TACTILE_U_ALONG_ROWS
    float u = r, v = c;
#else
    float u = c, v = r;
#endif
#if TACTILE_FLIP_U
    u = -u;
#endif
#if TACTILE_FLIP_V
    v = -v;
#endif
    *u_mm = u * TACTILE_PITCH_MM;
    *v_mm = v * TACTILE_PITCH_MM;
}

void contact_compute(const contact_baseline_t *b, const uint16_t *raw,
                     int margin, contact_metrics_t *out)
{
    float sum = 0.0f, su = 0.0f, sv = 0.0f;
    int n = 0;
    for (int k = 0; k < TACTILE_POINTS; k++) {
        int base = b->ready ? (int)b->base[k] : 0;
        int w = (int)raw[k] - base - margin;
        if (w <= 0) {
            continue;
        }
        float u, v;
        contact_point_uv(k, &u, &v);
        sum += (float)w;
        su += (float)w * u;
        sv += (float)w * v;
        n++;
    }
    out->n_active = n;
    out->sum = sum;
    if (sum > 0.0f) {
        out->u_mm = su / sum;
        out->v_mm = sv / sum;
    } else {
        out->u_mm = 0.0f;
        out->v_mm = 0.0f;
    }
}
