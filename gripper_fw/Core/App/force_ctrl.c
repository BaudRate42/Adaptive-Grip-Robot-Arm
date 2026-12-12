/*
 * force_ctrl.c - grip force step controller (see force_ctrl.h).
 */
#include "force_ctrl.h"

void jaw_from_cfg(const cfg_t *c, jaw_t *j)
{
    j->open_pos = c->open_pos;
    j->limit_pos = c->limit_pos;
    j->dir = (c->limit_pos >= c->open_pos) ? 1 : -1;
}

int32_t jaw_clamp(const jaw_t *j, int32_t pos)
{
    int32_t lo = (j->dir > 0) ? j->open_pos : j->limit_pos;
    int32_t hi = (j->dir > 0) ? j->limit_pos : j->open_pos;
    return clampi(pos, lo, hi);
}

float force_band(const cfg_t *c, float f_target)
{
    float band = c->band_frac * f_target;
    return (band < c->band_min) ? c->band_min : band;
}

int32_t force_ctrl_step(const cfg_t *c, const jaw_t *j, float f_target,
                        float f_meas, int32_t p_cmd, fc_status_t *st)
{
    float err = f_target - f_meas;
    float band = force_band(c, f_target);

    st->in_band = (absf(err) <= band);
    st->at_limit = false;
    if (st->in_band) {
        return p_cmd;
    }

    float raw = c->k_gain * err;
    int32_t step = (int32_t)(raw >= 0.0f ? raw + 0.5f : raw - 0.5f);
    if (step == 0) {
        step = (err > 0.0f) ? 1 : -1;   /* always move at least one count */
    }
    step = clampi(step, -c->dp_max, c->dp_max);

    int32_t wanted = p_cmd + j->dir * step;
    int32_t p_new = jaw_clamp(j, wanted);
    if (err > 0.0f && p_new != wanted) {
        st->at_limit = true;            /* wants more force but cannot close further */
    }
    return p_new;
}
