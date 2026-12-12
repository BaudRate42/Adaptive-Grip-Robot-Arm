/*
 * cfg.c - runtime settings table (see cfg.h).
 *
 * Defaults are starting points only. Sections II-B and II-D of the report
 * say the force ceiling, lift height, hold time and thresholds are set from
 * testing; change them in laptop/config.yaml, not here.
 */
#include "cfg.h"
#include "config.h"
#include <string.h>

cfg_t g_cfg;

typedef enum { T_INT, T_FLOAT } cfg_type_t;

typedef struct {
    const char *name;
    cfg_type_t  type;
    size_t      offset;
    float       min;
    float       max;
} cfg_entry_t;

#define EI(field, lo, hi) { #field, T_INT,   offsetof(cfg_t, field), (float)(lo), (float)(hi) }
#define EF(field, lo, hi) { #field, T_FLOAT, offsetof(cfg_t, field), (float)(lo), (float)(hi) }

static const cfg_entry_t k_table[] = {
    EI(open_pos,        0, 4095),
    EI(limit_pos,       0, 4095),
    EI(torque_limit,    0, 1000),
    EI(close_step,      1, 100),
    EF(f_contact,       0.05, 5),
    EF(f0,              0.1, 20),
    EF(f_growth,        1.05, 3),
    EF(f_max,           0.2, 20),
    EI(max_attempts,    1, 20),
    EF(k_gain,          0, 200),
    EI(dp_max,          1, 200),
    EF(band_frac,       0, 1),
    EF(band_min,        0, 5),
    EI(settle_ticks,    1, 200),
    EI(regulate_ms,     100, 20000),
    EI(tof_budget_ms,   10, 200),
    EI(tof_stale_ms,    20, 2000),
    EI(n_base,          1, 100),
    EI(n_hold,          1, 100),
    EI(settle_ms,       0, 5000),
    EF(d_th,            0.1, 50),
    EI(tof_sign,        -1, 1),
    EI(slip_count,      1, 50),
    EI(wait_ms,         1000, 120000),
    EI(verify,          0, 1),
    EI(array_enabled,   0, 1),
    EI(n_min,           1, TACTILE_POINTS),
    EF(u_max,           0, 20),
    EF(v_max,           0, 20),
    EF(c_th,            0, 20),
    EF(s_keep,          0, 1),
    EF(f_array_min,     0, 20),
    EI(array_margin,    0, 4095),
    EI(array_stale_ms,  20, 2000),
    EI(array_thld,      0, 4095),
    EI(tel_hz,          0, 50),
};

#define TABLE_LEN (sizeof(k_table) / sizeof(k_table[0]))

void cfg_defaults(cfg_t *c)
{
    memset(c, 0, sizeof(*c));
    c->open_pos       = 0;      /* must be measured and sent by the laptop */
    c->limit_pos      = 0;
    c->torque_limit   = 600;
    c->close_step     = 8;

    c->f_contact      = 0.3f;   /* FSR actuation force from its datasheet */
    c->f0             = 1.0f;   /* Section IV-F: start at 1.0 N */
    c->f_growth       = 1.5f;   /* Section IV-F: +50% after each failed lift */
    c->f_max          = 8.0f;   /* placeholder; set from testing (II-B) */
    c->max_attempts   = 8;
    c->k_gain         = 10.0f;
    c->dp_max         = 10;
    c->band_frac      = 0.10f;  /* Table 3: settle within +-10% of target */
    c->band_min       = 0.05f;
    c->settle_ticks   = 10;     /* 10 periods = 0.2 s */
    c->regulate_ms    = 3000;

    c->tof_budget_ms  = 10;     /* Section II-D: 10 ms at 100 Hz */
    c->tof_stale_ms   = 100;
    c->n_base         = 10;
    c->n_hold         = 10;
    c->settle_ms      = 200;
    c->d_th           = 2.0f;   /* starting value; set from measured noise */
    c->tof_sign       = 1;
    c->slip_count     = 3;
    c->wait_ms        = 15000;
    c->verify         = 1;

    c->array_enabled  = 1;
    c->n_min          = 2;
    c->u_max          = 4.0f;
    c->v_max          = 4.0f;
    c->c_th           = 1.0f;
    c->s_keep         = 0.7f;
    c->f_array_min    = 2.0f;
    c->array_margin   = 30;
    c->array_stale_ms = 100;
    c->array_thld     = 50;     /* sensor default */

    c->tel_hz         = 20;
}

static const cfg_entry_t *find(const char *name)
{
    for (size_t i = 0; i < TABLE_LEN; i++) {
        if (strcmp(k_table[i].name, name) == 0) {
            return &k_table[i];
        }
    }
    return NULL;
}

int cfg_set(cfg_t *c, const char *name, const char *value)
{
    const cfg_entry_t *e = find(name);
    if (e == NULL) {
        return -1;
    }
    float f;
    if (!parse_float(value, &f)) {
        return -2;
    }
    if (f < e->min || f > e->max) {
        return -3;
    }
    uint8_t *base = (uint8_t *)c;
    if (e->type == T_INT) {
        long v = (long)(f < 0 ? f - 0.5f : f + 0.5f);
        *(int32_t *)(base + e->offset) = (int32_t)v;
    } else {
        *(float *)(base + e->offset) = f;
    }
    return 0;
}

bool cfg_describe(const cfg_t *c, size_t index, strbuf_t *out)
{
    if (index >= TABLE_LEN) {
        return false;
    }
    const cfg_entry_t *e = &k_table[index];
    const uint8_t *base = (const uint8_t *)c;
    sb_str(out, e->name);
    sb_char(out, '=');
    if (e->type == T_INT) {
        sb_int(out, *(const int32_t *)(base + e->offset));
    } else {
        sb_float(out, *(const float *)(base + e->offset), 3);
    }
    return true;
}

bool cfg_gripper_ready(const cfg_t *c)
{
    int32_t span = c->limit_pos - c->open_pos;
    if (span < 0) {
        span = -span;
    }
    /* both set, and far enough apart to be a real jaw travel */
    return c->open_pos > 0 && c->limit_pos > 0 && span >= 50;
}
