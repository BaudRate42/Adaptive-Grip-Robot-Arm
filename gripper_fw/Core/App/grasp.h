/*
 * grasp.h - the grasp-verification sequence (report Fig. 7).
 *
 * This file has no hardware code. app.c gathers the sensor readings and the
 * laptop's commands into a grasp_in_t every control period, calls
 * grasp_step(), and then carries out what grasp_out_t asks for (move the
 * servo, send a message). Keeping the logic separate lets the host tests
 * run complete simulated grasps on a laptop.
 *
 * Sequence, matching Fig. 7:
 *   IDLE --GRASP--> CLOSING (slowly, until the FSR feels contact)
 *        -> REGULATE (adjust to the target force)
 *        -> CHECK (is the contact centered on the array?)
 *             no  -> release, laptop locates the object again
 *        -> BASELINE (record the starting ToF distance) -> "READY_TO_LIFT"
 *        -> WAIT_LIFT --LIFTED--> SETTLE -> HOLD (average ToF during hold)
 *             held     -> "HELD" -> TRANSPORT (keep force, watch for slip)
 *             not held -> "NOT_HELD" -> WAIT_LOWER --LOWERED-->
 *                  raise target force and go back to REGULATE,
 *                  or stop if the force or retry limit is reached.
 */
#ifndef GRASP_H
#define GRASP_H

#include <stdbool.h>
#include <stdint.h>
#include "cfg.h"
#include "contact.h"
#include "force_ctrl.h"

typedef enum {
    GS_IDLE = 0,
    GS_OPENING,
    GS_CLOSING,
    GS_REGULATE,
    GS_CHECK,
    GS_BASELINE,
    GS_WAIT_LIFT,
    GS_SETTLE,
    GS_HOLD,
    GS_WAIT_LOWER,
    GS_TRANSPORT,
    GS_STOPPED,
    GS_FAULT
} grasp_state_t;

typedef enum {
    GC_NONE = 0,
    GC_GRASP,     /* start a grasp                                       */
    GC_LIFTED,    /* laptop finished the small test lift                 */
    GC_LOWERED,   /* laptop put the object back down after a failed lift */
    GC_RELEASE,   /* open the jaw                                        */
    GC_STOP,      /* freeze the jaw where it is                          */
    GC_CLEAR      /* leave FAULT/STOPPED without moving the jaw          */
} grasp_cmd_t;

typedef struct {
    uint32_t now_ms;

    float   force_n;          /* FSR force, newtons                      */
    bool    force_ok;

    bool    servo_ok;         /* last servo transaction succeeded        */
    int32_t servo_pos;        /* present jaw position, counts            */

    bool    tof_new;          /* a new ToF sample arrived this period    */
    bool    tof_valid;        /* that sample's range status was good     */
    float   tof_mm;
    uint32_t tof_age_ms;      /* time since the last valid sample        */

    bool    array_new;        /* a new array frame arrived this period   */
    contact_metrics_t contact;
    uint32_t array_age_ms;    /* time since the last good frame          */

    grasp_cmd_t cmd;          /* command from the laptop, if any         */
} grasp_in_t;

#define GRASP_MSG_LEN 128

typedef struct {
    bool    move;             /* send a new goal position to the servo   */
    int32_t goal;
    char    msg[GRASP_MSG_LEN]; /* message for the laptop ("" = none)    */
} grasp_out_t;

typedef struct {
    grasp_state_t state;
    uint32_t t_state;         /* time the current state started          */
    jaw_t    jaw;

    int      attempt;
    float    f_target;
    int32_t  p_cmd;           /* commanded jaw position                  */
    int32_t  p_sent;          /* last position sent to the servo         */
    bool     sent_valid;
    int      settle_count;
    uint32_t t_limit;         /* when the jaw first hit its limit        */
    bool     at_limit_timing;

    /* ToF averaging */
    float    acc;
    int      n;
    int      n_bad;
    float    d0;              /* average distance before the lift        */

    /* array reference captured before the lift */
    bool     have_c0;
    float    u0;
    float    s0;

    /* checks during the hold */
    float    hold_fmin;
    float    hold_udev;
    float    hold_smin;
    bool     hold_array_seen;

    int      slip_run;
    bool     slip_reported;
} grasp_t;

void grasp_init(grasp_t *g, const cfg_t *c, uint32_t now_ms);
void grasp_step(grasp_t *g, const cfg_t *c, const grasp_in_t *in, grasp_out_t *out);
const char *grasp_state_name(grasp_state_t s);

/* True while the controller is holding something and must keep its force. */
bool grasp_is_gripping(const grasp_t *g);

#endif /* GRASP_H */
