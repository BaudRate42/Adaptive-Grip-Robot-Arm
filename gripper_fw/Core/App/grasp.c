/*
 * grasp.c - grasp-verification state machine (see grasp.h and report Fig. 7).
 */
#include "grasp.h"
#include <string.h>

#define OPEN_TOLERANCE      30      /* counts: "jaw is open" when this close  */
#define OPEN_TIMEOUT_MS     1500u   /* stop waiting for the jaw to open        */
#define LIMIT_GRACE_MS      300u    /* time at the jaw limit before giving up  */
#define HOLD_BAND_MULT      2.0f    /* force may wander 2 bands during a lift  */

static const char *k_names[] = {
    "IDLE", "OPENING", "CLOSING", "REGULATE", "CHECK", "BASELINE",
    "WAIT_LIFT", "SETTLE", "HOLD", "WAIT_LOWER", "TRANSPORT", "STOPPED", "FAULT"
};

const char *grasp_state_name(grasp_state_t s)
{
    if ((unsigned)s < sizeof(k_names) / sizeof(k_names[0])) {
        return k_names[s];
    }
    return "?";
}

bool grasp_is_gripping(const grasp_t *g)
{
    return g->state >= GS_REGULATE && g->state <= GS_TRANSPORT;
}

/* ------------------------------------------------------------ helpers --- */

static void enter(grasp_t *g, grasp_state_t s, uint32_t now)
{
    g->state = s;
    g->t_state = now;
    g->settle_count = 0;
    g->acc = 0.0f;
    g->n = 0;
    g->n_bad = 0;
    g->at_limit_timing = false;
}

static uint32_t elapsed(const grasp_t *g, uint32_t now)
{
    return now - g->t_state;
}

/* Starts a message: "EVT <name>" */
static void msg_begin(grasp_out_t *out, strbuf_t *sb, const char *prefix, const char *name)
{
    sb_init(sb, out->msg, sizeof(out->msg));
    sb_str(sb, prefix);
    sb_char(sb, ' ');
    sb_str(sb, name);
}

static void msg_kv_f(strbuf_t *sb, const char *key, float v, int dec)
{
    sb_char(sb, ' ');
    sb_str(sb, key);
    sb_char(sb, '=');
    sb_float(sb, v, dec);
}

static void msg_kv_i(strbuf_t *sb, const char *key, long v)
{
    sb_char(sb, ' ');
    sb_str(sb, key);
    sb_char(sb, '=');
    sb_int(sb, v);
}

static void msg_kv_s(strbuf_t *sb, const char *key, const char *v)
{
    sb_char(sb, ' ');
    sb_str(sb, key);
    sb_char(sb, '=');
    sb_str(sb, v);
}

static void go_fault(grasp_t *g, grasp_out_t *out, const char *reason, uint32_t now)
{
    strbuf_t sb;
    grasp_state_t was = g->state;
    msg_begin(out, &sb, "EVT", "FAULT");
    msg_kv_s(&sb, "reason", reason);
    msg_kv_s(&sb, "state", grasp_state_name(was));
    enter(g, GS_FAULT, now);
}

static void go_opening(grasp_t *g, uint32_t now)
{
    g->p_cmd = g->jaw.open_pos;
    enter(g, GS_OPENING, now);
}

static void go_abort(grasp_t *g, grasp_out_t *out, const char *reason, uint32_t now)
{
    strbuf_t sb;
    msg_begin(out, &sb, "EVT", "ABORT");
    msg_kv_s(&sb, "reason", reason);
    msg_kv_i(&sb, "attempt", g->attempt);
    go_opening(g, now);
}

static void err_unexpected(grasp_t *g, grasp_out_t *out, const char *cmd)
{
    strbuf_t sb;
    msg_begin(out, &sb, "ERR", "unexpected");
    sb_char(&sb, ' ');
    sb_str(&sb, cmd);
    msg_kv_s(&sb, "state", grasp_state_name(g->state));
}

/* Runs one force-control period. Returns false if the jaw is stuck at its
 * limit without reaching the target for longer than LIMIT_GRACE_MS.      */
static bool regulate(grasp_t *g, const cfg_t *c, const grasp_in_t *in, fc_status_t *st)
{
    g->p_cmd = force_ctrl_step(c, &g->jaw, g->f_target, in->force_n, g->p_cmd, st);
    if (st->in_band) {
        g->settle_count++;
    } else {
        g->settle_count = 0;
    }
    if (st->at_limit) {
        if (!g->at_limit_timing) {
            g->at_limit_timing = true;
            g->t_limit = in->now_ms;
        } else if (in->now_ms - g->t_limit > LIMIT_GRACE_MS) {
            return false;
        }
    } else {
        g->at_limit_timing = false;
    }
    return true;
}

/* Adds a ToF sample to the running average. Returns true when n samples
 * are collected. Bad samples are counted so a sensor that only returns bad
 * readings becomes a fault instead of waiting forever.                   */
static bool tof_collect(grasp_t *g, const grasp_in_t *in, int n_needed)
{
    if (!in->tof_new) {
        return false;
    }
    if (!in->tof_valid) {
        g->n_bad++;
        return false;
    }
    g->acc += in->tof_mm;
    g->n++;
    return g->n >= n_needed;
}

/* ------------------------------------------------------------ public --- */

void grasp_init(grasp_t *g, const cfg_t *c, uint32_t now_ms)
{
    memset(g, 0, sizeof(*g));
    jaw_from_cfg(c, &g->jaw);
    g->f_target = c->f0;
    enter(g, GS_IDLE, now_ms);
}

void grasp_step(grasp_t *g, const cfg_t *c, const grasp_in_t *in, grasp_out_t *out)
{
    strbuf_t sb;
    fc_status_t st = {false, false};
    uint32_t now = in->now_ms;

    out->move = false;
    out->goal = g->p_cmd;
    out->msg[0] = '\0';

    /* the jaw positions may have been changed with SET since last time */
    jaw_from_cfg(c, &g->jaw);

    /* ---------------- commands that work in every state ---------------- */
    if (in->cmd == GC_RELEASE) {
        if (!cfg_gripper_ready(c)) {
            msg_begin(out, &sb, "ERR", "jaw positions not set (SET open_pos / limit_pos)");
            return;
        }
        go_opening(g, now);
    } else if (in->cmd == GC_STOP) {
        msg_begin(out, &sb, "EVT", "STOPPED");
        enter(g, GS_STOPPED, now);
        return;
    } else if (in->cmd == GC_CLEAR) {
        if (g->state == GS_FAULT || g->state == GS_STOPPED) {
            msg_begin(out, &sb, "EVT", "CLEARED");
            enter(g, GS_IDLE, now);
        } else {
            err_unexpected(g, out, "CLEAR");
        }
        return;
    }

    /* --------------------------- fault checks --------------------------- */
    bool active = (g->state != GS_IDLE && g->state != GS_STOPPED && g->state != GS_FAULT);
    bool needs_force = (g->state >= GS_CLOSING && g->state <= GS_TRANSPORT);
    bool needs_tof = (g->state >= GS_BASELINE && g->state <= GS_TRANSPORT);

    if (active && !in->servo_ok) {
        go_fault(g, out, "servo", now);
        return;
    }
    if (needs_force && !in->force_ok) {
        go_fault(g, out, "fsr", now);
        return;
    }
    if (needs_tof && in->tof_age_ms > (uint32_t)c->tof_stale_ms) {
        go_fault(g, out, "tof", now);
        return;
    }

    /* ---------------------------- states -------------------------------- */
    switch (g->state) {

    case GS_IDLE:
        if (in->cmd == GC_GRASP) {
            if (!cfg_gripper_ready(c)) {
                msg_begin(out, &sb, "ERR", "jaw positions not set (SET open_pos / limit_pos)");
                break;
            }
            g->attempt = 1;
            g->f_target = c->f0;
            g->have_c0 = false;
            g->slip_reported = false;
            g->p_cmd = jaw_clamp(&g->jaw, in->servo_pos);
            enter(g, GS_CLOSING, now);
        } else if (in->cmd == GC_LIFTED || in->cmd == GC_LOWERED) {
            err_unexpected(g, out, in->cmd == GC_LIFTED ? "LIFTED" : "LOWERED");
        }
        break;

    case GS_OPENING: {
        g->p_cmd = g->jaw.open_pos;
        int32_t d = in->servo_pos - g->jaw.open_pos;
        if (d < 0) d = -d;
        if (d <= OPEN_TOLERANCE || elapsed(g, now) > OPEN_TIMEOUT_MS) {
            msg_begin(out, &sb, "EVT", "OPEN");
            enter(g, GS_IDLE, now);
        }
        break;
    }

    case GS_CLOSING:
        if (in->force_n >= c->f_contact) {
            msg_begin(out, &sb, "EVT", "CONTACT");
            msg_kv_f(&sb, "force", in->force_n, 2);
            msg_kv_i(&sb, "pos", in->servo_pos);
            g->p_cmd = jaw_clamp(&g->jaw, in->servo_pos);  /* stop where the jaw is */
            enter(g, GS_REGULATE, now);
            break;
        }
        {
            int32_t next = jaw_clamp(&g->jaw, g->p_cmd + g->jaw.dir * c->close_step);
            if (next == g->p_cmd) {
                /* reached the closing limit without touching anything */
                if (!g->at_limit_timing) {
                    g->at_limit_timing = true;
                    g->t_limit = now;
                } else if (now - g->t_limit > LIMIT_GRACE_MS) {
                    msg_begin(out, &sb, "EVT", "NO_CONTACT");
                    go_opening(g, now);
                }
            }
            g->p_cmd = next;
        }
        break;

    case GS_REGULATE:
        if (!regulate(g, c, in, &st)) {
            go_abort(g, out, "jaw_limit", now);
            break;
        }
        if (g->settle_count >= c->settle_ticks) {
            enter(g, GS_CHECK, now);
        } else if (elapsed(g, now) > (uint32_t)c->regulate_ms) {
            go_abort(g, out, "no_settle", now);
        }
        break;

    case GS_CHECK:
        if (!regulate(g, c, in, &st)) {
            go_abort(g, out, "jaw_limit", now);
            break;
        }
        if (!c->array_enabled) {
            g->have_c0 = false;
            enter(g, GS_BASELINE, now);
            break;
        }
        if (elapsed(g, now) > (uint32_t)c->array_stale_ms && in->array_age_ms > (uint32_t)c->array_stale_ms) {
            go_fault(g, out, "array", now);
            break;
        }
        if (!in->array_new) {
            break;   /* wait for a frame taken after the force settled */
        }
        {
            const contact_metrics_t *m = &in->contact;
            bool strong = (in->force_n >= c->f_array_min);
            bool centered;
            if (m->n_active < c->n_min) {
                /* Very light grips may press few or no points (Section IV-C).
                 * Only treat an empty array as misaligned once the grip is
                 * firm enough that the array should feel it.               */
                centered = !strong;
            } else {
                centered = (absf(m->u_mm) <= c->u_max) && (absf(m->v_mm) <= c->v_max);
            }
            if (!centered) {
                msg_begin(out, &sb, "EVT", "MISALIGNED");
                msg_kv_i(&sb, "n", m->n_active);
                msg_kv_f(&sb, "u", m->u_mm, 1);
                msg_kv_f(&sb, "v", m->v_mm, 1);
                msg_kv_f(&sb, "force", in->force_n, 2);
                go_opening(g, now);
                break;
            }
            g->have_c0 = (m->n_active > 0);
            g->u0 = m->u_mm;
            g->s0 = m->sum;
            enter(g, GS_BASELINE, now);
        }
        break;

    case GS_BASELINE:
        if (!regulate(g, c, in, &st)) {
            go_abort(g, out, "jaw_limit", now);
            break;
        }
        if (tof_collect(g, in, c->n_base)) {
            g->d0 = g->acc / (float)g->n;
            msg_begin(out, &sb, "EVT", "READY_TO_LIFT");
            msg_kv_i(&sb, "attempt", g->attempt);
            msg_kv_f(&sb, "target", g->f_target, 2);
            msg_kv_f(&sb, "force", in->force_n, 2);
            msg_kv_f(&sb, "d0", g->d0, 1);
            enter(g, GS_WAIT_LIFT, now);
        } else if (g->n_bad > 3 * c->n_base) {
            go_fault(g, out, "tof_invalid", now);
        }
        break;

    case GS_WAIT_LIFT:
        if (!regulate(g, c, in, &st)) {
            go_abort(g, out, "jaw_limit", now);
            break;
        }
        if (in->cmd == GC_LIFTED) {
            enter(g, GS_SETTLE, now);
        } else if (in->cmd == GC_LOWERED) {
            err_unexpected(g, out, "LOWERED");
        } else if (elapsed(g, now) > (uint32_t)c->wait_ms) {
            /* the object has not been lifted yet, so releasing is safe */
            go_abort(g, out, "lift_timeout", now);
        }
        break;

    case GS_SETTLE:
        (void)regulate(g, c, in, &st);
        if (elapsed(g, now) >= (uint32_t)c->settle_ms) {
            enter(g, GS_HOLD, now);
            g->hold_fmin = in->force_n;
            g->hold_udev = 0.0f;
            g->hold_smin = g->s0;
            g->hold_array_seen = false;
        }
        break;

    case GS_HOLD: {
        (void)regulate(g, c, in, &st);
        if (in->force_n < g->hold_fmin) {
            g->hold_fmin = in->force_n;
        }
        if (c->array_enabled && g->have_c0 && in->array_new) {
            float du = absf(in->contact.u_mm - g->u0);
            if (du > g->hold_udev) g->hold_udev = du;
            if (in->contact.sum < g->hold_smin) g->hold_smin = in->contact.sum;
            g->hold_array_seen = true;
        }
        if (!tof_collect(g, in, c->n_hold)) {
            if (g->n_bad > 3 * c->n_hold) {
                go_fault(g, out, "tof_invalid", now);
            }
            break;
        }
        float d1 = g->acc / (float)g->n;
        float dd = (float)c->tof_sign * (d1 - g->d0);
        float band = force_band(c, g->f_target);

        const char *reason = NULL;
        if (dd >= c->d_th) {
            reason = "tof";
        } else if (g->hold_array_seen && g->hold_udev >= c->c_th) {
            reason = "contact_shift";
        } else if (g->hold_array_seen && g->s0 > 0.0f && g->hold_smin < c->s_keep * g->s0) {
            reason = "pressure_drop";
        } else if (g->hold_fmin < g->f_target - HOLD_BAND_MULT * band) {
            reason = "force_drop";
        }

        if (reason == NULL || !c->verify) {
            msg_begin(out, &sb, "EVT", "HELD");
            msg_kv_i(&sb, "attempt", g->attempt);
            msg_kv_f(&sb, "dd", dd, 2);
            msg_kv_f(&sb, "du", g->hold_udev, 2);
            msg_kv_f(&sb, "force", in->force_n, 2);
            if (reason != NULL) {
                /* baseline run: carry anyway, but say what the test found */
                msg_kv_s(&sb, "unverified", reason);
            }
            enter(g, GS_TRANSPORT, now);
            g->slip_run = 0;
            g->slip_reported = false;
        } else {
            msg_begin(out, &sb, "EVT", "NOT_HELD");
            msg_kv_i(&sb, "attempt", g->attempt);
            msg_kv_f(&sb, "dd", dd, 2);
            msg_kv_s(&sb, "reason", reason);
            enter(g, GS_WAIT_LOWER, now);
        }
        break;
    }

    case GS_WAIT_LOWER:
        (void)regulate(g, c, in, &st);
        if (in->cmd == GC_LOWERED) {
            bool at_ceiling = (g->f_target >= c->f_max - 1e-3f);
            if (at_ceiling || g->attempt >= c->max_attempts) {
                go_abort(g, out, at_ceiling ? "force_limit" : "retry_limit", now);
                break;
            }
            g->f_target *= c->f_growth;
            if (g->f_target > c->f_max) {
                g->f_target = c->f_max;
            }
            g->attempt++;
            msg_begin(out, &sb, "EVT", "RETRY");
            msg_kv_i(&sb, "attempt", g->attempt);
            msg_kv_f(&sb, "target", g->f_target, 2);
            enter(g, GS_REGULATE, now);
        } else if (in->cmd == GC_LIFTED) {
            err_unexpected(g, out, "LIFTED");
        } else if (elapsed(g, now) > (uint32_t)c->wait_ms) {
            /* the object may still be in the air: hold it, do not open */
            go_fault(g, out, "lower_timeout", now);
        }
        break;

    case GS_TRANSPORT:
        (void)regulate(g, c, in, &st);
        if (in->tof_new && in->tof_valid) {
            float dd = (float)c->tof_sign * (in->tof_mm - g->d0);
            g->slip_run = (dd >= c->d_th) ? g->slip_run + 1 : 0;
            if (g->slip_run >= c->slip_count && !g->slip_reported) {
                g->slip_reported = true;
                msg_begin(out, &sb, "EVT", "SLIP");
                msg_kv_f(&sb, "dd", dd, 2);
            }
        }
        if (in->cmd == GC_LIFTED || in->cmd == GC_LOWERED || in->cmd == GC_GRASP) {
            err_unexpected(g, out, "command");
        }
        break;

    case GS_STOPPED:
    case GS_FAULT:
        /* hold the jaw where it is; only RELEASE or CLEAR leave this state */
        if (in->cmd == GC_GRASP || in->cmd == GC_LIFTED || in->cmd == GC_LOWERED) {
            err_unexpected(g, out, "command");
        }
        break;
    }

    /* ---------------------- send the jaw position ----------------------- */
    bool may_move = (g->state != GS_STOPPED && g->state != GS_FAULT && g->state != GS_IDLE)
                    || (g->state == GS_IDLE && in->cmd == GC_RELEASE);
    if (may_move && (!g->sent_valid || g->p_cmd != g->p_sent)) {
        out->move = true;
        out->goal = g->p_cmd;
        g->p_sent = g->p_cmd;
        g->sent_valid = true;
    }
}
