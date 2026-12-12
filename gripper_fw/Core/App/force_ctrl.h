/*
 * force_ctrl.h - grip force control by small servo position steps.
 *
 * The STS3215 is a position servo. Commanding a position slightly past the
 * point of contact makes the jaw press harder, so force is controlled by
 * nudging the commanded position (Section IV-F):
 *   error = target force - measured force
 *   step  = gain x error, limited to +-dp_max counts per control period
 * No step is taken while the force is already inside the "close enough"
 * band, and the jaw never goes past the open or limit positions.
 */
#ifndef FORCE_CTRL_H
#define FORCE_CTRL_H

#include <stdbool.h>
#include <stdint.h>
#include "cfg.h"

typedef struct {
    int32_t open_pos;
    int32_t limit_pos;
    int32_t dir;          /* +1 if closing means counting up, else -1 */
} jaw_t;

typedef struct {
    bool in_band;         /* force is close enough to the target          */
    bool at_limit;        /* jaw is at its closing limit and still wants more */
} fc_status_t;

void jaw_from_cfg(const cfg_t *c, jaw_t *j);

/* Keeps a position between the open and limit positions. */
int32_t jaw_clamp(const jaw_t *j, int32_t pos);

/* The "close enough" band around a target force. */
float force_band(const cfg_t *c, float f_target);

/* One control period. Returns the new commanded position. */
int32_t force_ctrl_step(const cfg_t *c, const jaw_t *j, float f_target,
                        float f_meas, int32_t p_cmd, fc_status_t *st);

#endif /* FORCE_CTRL_H */
