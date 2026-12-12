/*
 * cfg.h - settings that can be changed at runtime with "SET name value".
 *
 * Every setting has a short name, a default, and an allowed range. The
 * laptop sends its values from laptop/config.yaml when it connects, so the
 * defaults below only matter if the board is used on its own.
 *
 * Units: forces in newtons (N), distances in millimeters (mm), times in
 * milliseconds (ms), servo positions in servo counts (4096 per turn).
 */
#ifndef CFG_H
#define CFG_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "util.h"

typedef struct {
    /* gripper jaw (servo counts). 0 means "not set yet"; the jaw will not
     * move until both are set. Measure them during bring-up.               */
    int32_t open_pos;        /* jaw fully open                               */
    int32_t limit_pos;       /* most closed the jaw is ever allowed to go    */
    int32_t torque_limit;    /* servo torque limit, 0 to 1000 (per mille)    */
    int32_t close_step;      /* counts per control period while closing      */

    /* force control */
    float   f_contact;       /* force that counts as first contact (N)       */
    float   f0;              /* first target force (N)                       */
    float   f_growth;        /* target multiplier after a failed lift        */
    float   f_max;           /* force ceiling (N), set from testing          */
    int32_t max_attempts;    /* retry limit                                  */
    float   k_gain;          /* servo counts per newton of force error       */
    int32_t dp_max;          /* largest servo step per control period        */
    float   band_frac;       /* "close enough" band, fraction of target      */
    float   band_min;        /* smallest band (N)                            */
    int32_t settle_ticks;    /* periods inside the band to count as settled  */
    int32_t regulate_ms;     /* give up settling after this long             */

    /* ToF test lift */
    int32_t tof_budget_ms;   /* sensor timing budget (10 ms = 100 Hz)        */
    int32_t tof_stale_ms;    /* reading older than this = sensor fault       */
    int32_t n_base;          /* samples averaged before the lift             */
    int32_t n_hold;          /* samples averaged during the hold             */
    int32_t settle_ms;       /* wait after the lift before averaging         */
    float   d_th;            /* distance change that means "not held" (mm)   */
    int32_t tof_sign;        /* +1 if distance grows when the object drops   */
    int32_t slip_count;      /* readings over d_th in a row during transport */
    int32_t wait_ms;         /* longest wait for the laptop (lift/lower)     */
    int32_t verify;          /* 1 = test lift decides; 0 = fixed-force       */
                             /* baseline run: always carry (Section II-E)    */

    /* tactile array */
    int32_t array_enabled;   /* 0 = ignore the array (if it is not fitted)   */
    int32_t n_min;           /* fewest pressed points for a centered grasp   */
    float   u_max;           /* contact center must be within +-u_max (mm)   */
    float   v_max;           /* and within +-v_max (mm)                      */
    float   c_th;            /* contact-center shift during hold = moving    */
    float   s_keep;          /* total pressure must stay above this fraction */
    float   f_array_min;     /* above this force, an empty array = misaligned*/
    int32_t array_margin;    /* counts above baseline to count as pressed    */
    int32_t array_stale_ms;  /* frame older than this = sensor fault         */
    int32_t array_thld;      /* sensor's own threshold register (0 to 4095)  */

    /* telemetry */
    int32_t tel_hz;          /* telemetry lines per second (0 = off)         */
} cfg_t;

extern cfg_t g_cfg;

void cfg_defaults(cfg_t *c);

/* Returns 0 on success, -1 unknown name, -2 bad number, -3 out of range. */
int cfg_set(cfg_t *c, const char *name, const char *value);

/* Writes "name=value" for one setting; returns false if index is past the
 * end. Used by the CFG? command to list every setting.                     */
bool cfg_describe(const cfg_t *c, size_t index, strbuf_t *out);

/* True once the jaw positions have been set to usable values. */
bool cfg_gripper_ready(const cfg_t *c);

#endif /* CFG_H */
