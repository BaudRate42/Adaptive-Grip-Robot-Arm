/*
 * app.c - gripper controller main program.
 *
 * App_Loop() runs as fast as possible:
 *   - sends queued text to the laptop and handles received commands
 *   - collects new ToF readings and tactile-array frames
 *   - every 20 ms (50 Hz): reads the servo and FSR, runs the grasp logic
 *     (grasp.c), and moves the jaw if asked
 *   - sends telemetry at the rate set with TEL
 *
 * LEDs: green = idle and healthy, orange = holding an object,
 *       red = fault or stopped, blue = blinks once a second (alive).
 */
#include "app.h"
#include "board.h"
#include "config.h"
#include "cfg.h"
#include "util.h"
#include "fsr.h"
#include "fsr_cal.h"
#include "servo.h"
#include "sts_packet.h"
#include "tof.h"
#include "tactile.h"
#include "contact.h"
#include "grasp.h"
#include "link.h"
#include "protocol.h"
#include <string.h>

#define BASELINE_FRAMES 25u   /* 0.5 s of array frames at 50 Hz */

static grasp_t            s_grasp;
static contact_baseline_t s_base;
static contact_metrics_t  s_contact;
static bool               s_taring = false;

static bool     s_servo_ok = false;
static int32_t  s_servo_pos = 0;
static int16_t  s_servo_load = 0;
static bool     s_torque_on = false;

static grasp_cmd_t s_pending = GC_NONE;
static uint32_t s_tof_seq_seen = 0;
static uint32_t s_array_seq_seen = 0;
static uint32_t s_last_ctrl = 0;
static uint32_t s_last_tel = 0;
static uint32_t s_tick = 0;
static float    s_force = 0.0f;
static float    s_ratio = 0.0f;

/* ---------------------------------------------------------- messages --- */

static void reply(const char *a, const char *b)
{
    char buf[160];
    strbuf_t sb;
    sb_init(&sb, buf, sizeof(buf));
    sb_str(&sb, a);
    if (b && *b) {
        sb_char(&sb, ' ');
        sb_str(&sb, b);
    }
    link_writeln(buf);
}

static void send_tel_header(void)
{
    link_writeln("TELHDR,t_ms,state,attempt,target_n,force_n,fsr_ratio,servo_cmd,servo_pos,"
                 "servo_load,tof_mm,tof_status,tof_age_ms,n_active,sum,u_mm,v_mm");
}

static void send_telemetry(uint32_t now)
{
    char buf[200];
    strbuf_t sb;
    const tof_sample_t *t = tof_latest();
    sb_init(&sb, buf, sizeof(buf));
    sb_str(&sb, "TEL,");
    sb_uint(&sb, now);                                  sb_char(&sb, ',');
    sb_str(&sb, grasp_state_name(s_grasp.state));       sb_char(&sb, ',');
    sb_int(&sb, s_grasp.attempt);                       sb_char(&sb, ',');
    sb_float(&sb, s_grasp.f_target, 2);                 sb_char(&sb, ',');
    sb_float(&sb, s_force, 3);                          sb_char(&sb, ',');
    sb_float(&sb, s_ratio, 4);                          sb_char(&sb, ',');
    sb_int(&sb, s_grasp.p_cmd);                         sb_char(&sb, ',');
    sb_int(&sb, s_servo_ok ? s_servo_pos : -1);         sb_char(&sb, ',');
    sb_int(&sb, s_servo_load);                          sb_char(&sb, ',');
    sb_uint(&sb, t->mm);                                sb_char(&sb, ',');
    sb_uint(&sb, t->status);                            sb_char(&sb, ',');
    sb_uint(&sb, t->ever_valid ? (now - t->t_valid_ms) : 99999u); sb_char(&sb, ',');
    sb_int(&sb, s_contact.n_active);                    sb_char(&sb, ',');
    sb_float(&sb, s_contact.sum, 0);                    sb_char(&sb, ',');
    sb_float(&sb, s_contact.u_mm, 2);                   sb_char(&sb, ',');
    sb_float(&sb, s_contact.v_mm, 2);
    link_writeln(buf);
}

static void send_status(uint32_t now)
{
    char buf[200];
    strbuf_t sb;
    const tof_sample_t *t = tof_latest();
    sb_init(&sb, buf, sizeof(buf));
    sb_str(&sb, "STATUS state=");   sb_str(&sb, grasp_state_name(s_grasp.state));
    sb_str(&sb, " jaw_set=");       sb_int(&sb, cfg_gripper_ready(&g_cfg) ? 1 : 0);
    sb_str(&sb, " servo=");         sb_str(&sb, s_servo_ok ? "ok" : "none");
    sb_str(&sb, " pos=");           sb_int(&sb, s_servo_pos);
    sb_str(&sb, " torque=");        sb_int(&sb, s_torque_on ? 1 : 0);
    sb_str(&sb, " servo_err=");     sb_uint(&sb, servo_last_error());
    sb_str(&sb, " force=");         sb_float(&sb, s_force, 2);
    sb_str(&sb, " fsr_cal=");       sb_str(&sb, g_fsr_cal.measured ? "measured" : "default");
    sb_str(&sb, " tof=");           sb_str(&sb, tof_present() ? "ok" : "none");
    sb_str(&sb, " tof_mm=");        sb_uint(&sb, t->mm);
    sb_str(&sb, " tof_age=");       sb_uint(&sb, t->ever_valid ? now - t->t_valid_ms : 99999u);
    sb_str(&sb, " array=");         sb_str(&sb, tactile_present() ? "ok" : "none");
    sb_str(&sb, " array_err=");     sb_uint(&sb, tactile_errors());
    sb_str(&sb, " dropped=");       sb_uint(&sb, link_dropped());
    link_writeln(buf);
}

/* ------------------------------------------------------------- servo --- */

static bool torque_enable(bool on)
{
    if (on) {
        /* hold the present position first so the jaw does not jump */
        uint16_t pos;
        if (!servo_read_u16(GRIP_SERVO_ID, STS_REG_PRESENT_POS, &pos)) return false;
        if (!servo_write_u16(GRIP_SERVO_ID, STS_REG_GOAL_POSITION, pos)) return false;
        if (!servo_write_u16(GRIP_SERVO_ID, STS_REG_TORQUE_LIMIT, (uint16_t)g_cfg.torque_limit)) return false;
        if (!servo_write_u8(GRIP_SERVO_ID, STS_REG_ACCELERATION, SERVO_MOVE_ACC)) return false;
        if (!servo_write_u16(GRIP_SERVO_ID, STS_REG_GOAL_SPEED, SERVO_MOVE_SPEED)) return false;
    }
    if (!servo_write_u8(GRIP_SERVO_ID, STS_REG_TORQUE_ENABLE, on ? 1u : 0u)) return false;
    s_torque_on = on;
    return true;
}

static bool move_jaw(int32_t goal)
{
    if (!s_torque_on && !torque_enable(true)) {
        return false;
    }
    return servo_write_u16(GRIP_SERVO_ID, STS_REG_GOAL_POSITION, (uint16_t)clampi(goal, 0, 4095));
}

/* ---------------------------------------------------------- commands --- */

static bool grasp_idle_like(void)
{
    return s_grasp.state == GS_IDLE || s_grasp.state == GS_STOPPED || s_grasp.state == GS_FAULT;
}

static void handle_set(const proto_line_t *p)
{
    if (p->argc != 2) {
        reply("ERR", "usage: SET name value");
        return;
    }
    int r = cfg_set(&g_cfg, p->argv[0], p->argv[1]);
    if (r == -1) { reply("ERR unknown setting", p->argv[0]); return; }
    if (r == -2) { reply("ERR not a number", p->argv[1]);    return; }
    if (r == -3) { reply("ERR out of range", p->argv[0]);    return; }

    /* settings that must be passed on to hardware right away */
    if (strcmp(p->argv[0], "tof_budget_ms") == 0 && tof_present()) {
        (void)tof_set_budget((uint32_t)g_cfg.tof_budget_ms);
    } else if (strcmp(p->argv[0], "array_thld") == 0 && grasp_idle_like()) {
        (void)tactile_set_threshold((uint16_t)g_cfg.array_thld);
    } else if (strcmp(p->argv[0], "torque_limit") == 0 && s_torque_on) {
        (void)servo_write_u16(GRIP_SERVO_ID, STS_REG_TORQUE_LIMIT, (uint16_t)g_cfg.torque_limit);
    }

    char buf[64];
    strbuf_t sb;
    sb_init(&sb, buf, sizeof(buf));
    sb_str(&sb, p->argv[0]);
    sb_char(&sb, '=');
    sb_str(&sb, p->argv[1]);
    reply("ACK SET", buf);
}

static void handle_fsrcal(const proto_line_t *p)
{
    long n;
    if (p->argc < 1 || !parse_long(p->argv[0], &n) || n < 2 || n > FSR_CAL_MAX_POINTS
        || p->argc != 1 + 2 * n) {
        reply("ERR", "usage: FSRCAL n r1 f1 r2 f2 ...");
        return;
    }
    float r[FSR_CAL_MAX_POINTS], f[FSR_CAL_MAX_POINTS];
    for (long i = 0; i < n; i++) {
        if (!parse_float(p->argv[1 + 2 * i], &r[i]) || !parse_float(p->argv[2 + 2 * i], &f[i])) {
            reply("ERR", "FSRCAL bad number");
            return;
        }
    }
    if (!fsr_cal_load(&g_fsr_cal, (int)n, r, f)) {
        reply("ERR", "FSRCAL ratios must rise and forces must not fall");
        return;
    }
    reply("ACK", "FSRCAL");
}

static void handle_fsrcal_query(void)
{
    char buf[200];
    strbuf_t sb;
    sb_init(&sb, buf, sizeof(buf));
    sb_str(&sb, "FSRCAL ");
    sb_int(&sb, g_fsr_cal.n);
    for (int i = 0; i < g_fsr_cal.n; i++) {
        sb_char(&sb, ' ');
        sb_float(&sb, g_fsr_cal.ratio[i], 4);
        sb_char(&sb, ' ');
        sb_float(&sb, g_fsr_cal.force[i], 3);
    }
    sb_str(&sb, g_fsr_cal.measured ? " measured" : " default");
    link_writeln(buf);
}

static void handle_line(char *line, uint32_t now)
{
    proto_line_t p;
    proto_parse(line, &p);

    switch (p.cmd) {
    case P_EMPTY:
        break;
    case P_PING:
        link_writeln("PONG");
        break;
    case P_VER:
        reply("ACK VER", FW_VERSION);
        break;
    case P_GRASP:   s_pending = GC_GRASP;   reply("ACK", "GRASP");   break;
    case P_LIFTED:  s_pending = GC_LIFTED;  reply("ACK", "LIFTED");  break;
    case P_LOWERED: s_pending = GC_LOWERED; reply("ACK", "LOWERED"); break;
    case P_RELEASE: s_pending = GC_RELEASE; reply("ACK", "RELEASE"); break;
    case P_STOP:    s_pending = GC_STOP;    reply("ACK", "STOP");    break;
    case P_CLEAR:   s_pending = GC_CLEAR;   reply("ACK", "CLEAR");   break;
    case P_STATUS:
        send_status(now);
        break;
    case P_TARE:
        if (!grasp_idle_like() || !tactile_present()) {
            reply("ERR", "TARE needs an idle gripper and a connected array");
            break;
        }
        contact_baseline_start(&s_base);
        s_taring = true;
        reply("ACK", "TARE");
        break;
    case P_TEL: {
        long hz;
        if (p.argc != 1 || !parse_long(p.argv[0], &hz) || hz < 0 || hz > 50) {
            reply("ERR", "usage: TEL 0..50");
            break;
        }
        g_cfg.tel_hz = (int32_t)hz;
        reply("ACK", "TEL");
        send_tel_header();
        break;
    }
    case P_SET:
        handle_set(&p);
        break;
    case P_CFG_Q: {
        char buf[64];
        for (size_t i = 0;; i++) {
            strbuf_t sb;
            sb_init(&sb, buf, sizeof(buf));
            sb_str(&sb, "CFG ");
            if (!cfg_describe(&g_cfg, i, &sb)) {
                break;
            }
            link_writeln(buf);
        }
        link_writeln("CFG END");
        break;
    }
    case P_FSRCAL:
        handle_fsrcal(&p);
        break;
    case P_FSRCAL_Q:
        handle_fsrcal_query();
        break;
    case P_TORQUE: {
        long on;
        if (p.argc != 1 || !parse_long(p.argv[0], &on)) {
            reply("ERR", "usage: TORQUE 0|1");
        } else if (!grasp_idle_like()) {
            reply("ERR", "TORQUE only when idle, stopped or faulted");
        } else if (!torque_enable(on != 0)) {
            reply("ERR", "servo did not answer");
        } else {
            reply("ACK", on ? "TORQUE 1" : "TORQUE 0");
        }
        break;
    }
    case P_JAW: {
        long pos;
        if (p.argc != 1 || !parse_long(p.argv[0], &pos) || pos < 0 || pos > 4095) {
            reply("ERR", "usage: JAW 0..4095");
        } else if (s_grasp.state != GS_IDLE) {
            reply("ERR", "JAW only when idle");
        } else if (!move_jaw((int32_t)pos)) {
            reply("ERR", "servo did not answer");
        } else {
            reply("ACK", "JAW");
        }
        break;
    }
    case P_UNKNOWN:
    default:
        reply("ERR unknown command", p.word);
        break;
    }
}

/* ------------------------------------------------------- control step --- */

static void control_step(uint32_t now)
{
    s_tick++;

    /* servo position every period, load every 5th period */
    uint16_t v;
    s_servo_ok = servo_read_u16(GRIP_SERVO_ID, STS_REG_PRESENT_POS, &v);
    if (s_servo_ok) {
        s_servo_pos = (int32_t)v;
        if ((s_tick % 5u) == 0u && servo_read_u16(GRIP_SERVO_ID, STS_REG_PRESENT_LOAD, &v)) {
            s_servo_load = sts_decode_load(v);
        }
    }

    /* FSR */
    s_ratio = fsr_ratio();
    s_force = fsr_cal_force(&g_fsr_cal, s_ratio);

    /* ToF */
    const tof_sample_t *t = tof_latest();
    bool tof_new = (t->seq != s_tof_seq_seen);
    s_tof_seq_seen = t->seq;

    /* tactile array */
    bool array_new = false;
    if (tactile_seq() != s_array_seq_seen) {
        s_array_seq_seen = tactile_seq();
        contact_compute(&s_base, tactile_frame(), g_cfg.array_margin, &s_contact);
        array_new = true;
    }

    grasp_in_t in;
    in.now_ms      = now;
    in.force_n     = s_force;
    in.force_ok    = fsr_running();
    in.servo_ok    = s_servo_ok;
    in.servo_pos   = s_servo_pos;
    in.tof_new     = tof_new;
    in.tof_valid   = (t->status == 0u);
    in.tof_mm      = (float)t->mm;
    in.tof_age_ms  = t->ever_valid ? (now - t->t_valid_ms) : 0xFFFFFFFFu;
    in.array_new   = array_new;
    in.contact     = s_contact;
    in.array_age_ms = (tactile_seq() > 0u) ? (now - tactile_last_ok_ms()) : 0xFFFFFFFFu;
    in.cmd         = s_pending;
    s_pending      = GC_NONE;

    grasp_out_t out;
    grasp_step(&s_grasp, &g_cfg, &in, &out);

    if (out.move && !move_jaw(out.goal)) {
        s_servo_ok = false;   /* grasp logic will report the fault next period */
    }
    if (out.msg[0] != '\0') {
        link_writeln(out.msg);
    }
}

static void update_leds(uint32_t now)
{
    bool fault = (s_grasp.state == GS_FAULT || s_grasp.state == GS_STOPPED);
    HAL_GPIO_WritePin(LED_PORT, LED_RED_PIN, fault ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_PORT, LED_ORANGE_PIN, grasp_is_gripping(&s_grasp) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_PORT, LED_GREEN_PIN,
                      (s_grasp.state == GS_IDLE && s_servo_ok) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_PORT, LED_BLUE_PIN, ((now / 500u) % 2u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* --------------------------------------------------------------- API --- */

void App_Init(void)
{
    cfg_defaults(&g_cfg);
    fsr_cal_defaults(&g_fsr_cal);
    link_init();

    bool fsr_ok   = fsr_init();
    s_servo_ok    = servo_ping(GRIP_SERVO_ID);
    if (s_servo_ok) {
        (void)servo_write_u8(GRIP_SERVO_ID, STS_REG_TORQUE_ENABLE, 0u);  /* jaw free until needed */
        s_torque_on = false;
    }
    bool tof_ok   = tof_init((uint32_t)g_cfg.tof_budget_ms);
    bool array_ok = tactile_init((uint16_t)g_cfg.array_thld);

    contact_baseline_start(&s_base);
    s_taring = array_ok;      /* record the array baseline with the jaw open */

    uint32_t now = HAL_GetTick();
    grasp_init(&s_grasp, &g_cfg, now);
    s_last_ctrl = now;
    s_last_tel = now;

    char buf[128];
    strbuf_t sb;
    sb_init(&sb, buf, sizeof(buf));
    sb_str(&sb, "EVT BOOT fw=");   sb_str(&sb, FW_VERSION);
    sb_str(&sb, " fsr=");          sb_str(&sb, fsr_ok ? "ok" : "fail");
    sb_str(&sb, " servo=");        sb_str(&sb, s_servo_ok ? "ok" : "none");
    sb_str(&sb, " tof=");          sb_str(&sb, tof_ok ? "ok" : "none");
    sb_str(&sb, " array=");        sb_str(&sb, array_ok ? "ok" : "none");
    link_writeln(buf);   /* sent once the laptop opens the port */
    send_tel_header();
}

void App_Loop(void)
{
    uint32_t now = HAL_GetTick();
    char line[LINK_LINE_MAX];

    link_poll();
    while (link_read_line(line, sizeof(line))) {
        handle_line(line, now);
    }

    tof_poll(now);
    tactile_poll(now);

    if (s_taring && tactile_seq() != s_array_seq_seen) {
        /* control_step() would also mark this frame as seen; take it here */
        s_array_seq_seen = tactile_seq();
        contact_baseline_add(&s_base, tactile_frame());
        if (s_base.frames >= BASELINE_FRAMES) {
            contact_baseline_finish(&s_base);
            s_taring = false;
            link_writeln("EVT TARED");
        }
    }

    if (now - s_last_ctrl >= CTRL_PERIOD_MS) {
        s_last_ctrl += CTRL_PERIOD_MS;
        if (now - s_last_ctrl > 5u * CTRL_PERIOD_MS) {
            s_last_ctrl = now;   /* fell far behind (e.g. during start-up) */
        }
        control_step(now);
        update_leds(now);
    }

    if (g_cfg.tel_hz > 0 && now - s_last_tel >= 1000u / (uint32_t)g_cfg.tel_hz) {
        s_last_tel = now;
        send_telemetry(now);
    }
}

/* ------------------------------------------------- HAL UART callbacks --- */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == UART4) {
        tactile_rx_event(Size);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4) {
        tactile_rx_error();
    }
}
