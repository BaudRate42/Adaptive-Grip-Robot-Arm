/*
 * tof_app.c - stand-alone test firmware for the VL53L4CD ToF sensor.
 *
 * Uses the same sensor code as the full gripper firmware (tof.c, ST's
 * driver, vl53l4cd_platform.c) and the same USB link (link.c), so what is
 * measured here is what the gripper firmware will see.
 *
 * Commands (one per line, from tof_tool.py or any serial terminal):
 *   PING            -> PONG
 *   VER             -> ACK VER <version>
 *   STATUS          -> STATUS tof=ok budget=10 stream=0 readings=... ...
 *   STREAM 1 | 0    start or stop sending every reading as a "D," line
 *   BUDGET <ms>     timing budget, 10 to 200 ms (10 ms = 100 readings/s)
 *   STATS <n>       collect the next n readings, then reply with
 *                   "STATS n= valid= invalid= mean= std= min= max= rate_hz="
 *   RESET           reset the sensor with XSHUT and start it again
 *   HELP            list the commands
 *
 * Reading lines (while streaming), one per reading:
 *   D,<t_ms>,<seq>,<mm>,<status>,<signal_kcps>,<ambient_kcps>,<sigma_mm>
 * status 0 means a good reading; anything else is ST's error code.
 *
 * LEDs: green  = good readings arriving
 *       red    = sensor not found, or the latest reading is bad or late
 *       orange = blinks as readings arrive (faster budget, faster blink)
 *       blue   = streaming to the laptop
 */
#include "app.h"
#include "board.h"
#include "config.h"
#include "link.h"
#include "tof.h"
#include "tof_cmd.h"
#include "tof_stats.h"
#include "util.h"
#include <string.h>

#define STALE_MS          200u   /* no good reading for this long = red LED */
#define BLINK_EVERY       25u    /* readings per orange LED toggle          */

static bool        s_stream = false;
static tof_stats_t s_stats;
static uint32_t    s_seq_seen = 0;
static uint32_t    s_readings = 0;
static uint32_t    s_valid = 0;
static uint32_t    s_budget_ms = TOF_DEFAULT_BUDGET_MS;

/* ----------------------------------------------------------- messages --- */

static void reply2(const char *a, const char *b)
{
    char buf[96];
    strbuf_t sb;
    sb_init(&sb, buf, sizeof(buf));
    sb_str(&sb, a);
    if (b && *b) {
        sb_char(&sb, ' ');
        sb_str(&sb, b);
    }
    link_writeln(buf);
}

static void reply_uint(const char *a, unsigned long v)
{
    char num[16];
    strbuf_t sb;
    sb_init(&sb, num, sizeof(num));
    sb_uint(&sb, v);
    reply2(a, num);
}

static void send_header(void)
{
    link_writeln("DHDR,t_ms,seq,mm,status,signal_kcps,ambient_kcps,sigma_mm");
}

static void send_reading(const tof_sample_t *t)
{
    char buf[80];
    strbuf_t sb;
    sb_init(&sb, buf, sizeof(buf));
    sb_str(&sb, "D,");
    sb_uint(&sb, t->t_ms);         sb_char(&sb, ',');
    sb_uint(&sb, t->seq);          sb_char(&sb, ',');
    sb_uint(&sb, t->mm);           sb_char(&sb, ',');
    sb_uint(&sb, t->status);       sb_char(&sb, ',');
    sb_uint(&sb, t->signal_kcps);  sb_char(&sb, ',');
    sb_uint(&sb, t->ambient_kcps); sb_char(&sb, ',');
    sb_uint(&sb, t->sigma_mm);
    link_writeln(buf);
}

static void send_tof_state(const char *prefix)
{
    char buf[96];
    strbuf_t sb;
    sb_init(&sb, buf, sizeof(buf));
    sb_str(&sb, prefix);
    sb_str(&sb, " tof=");     sb_str(&sb, tof_present() ? "ok" : "none");
    sb_str(&sb, " budget=");  sb_uint(&sb, s_budget_ms);
    link_writeln(buf);
}

static void send_status(uint32_t now)
{
    const tof_sample_t *t = tof_latest();
    char buf[200];
    strbuf_t sb;
    sb_init(&sb, buf, sizeof(buf));
    sb_str(&sb, "STATUS tof=");    sb_str(&sb, tof_present() ? "ok" : "none");
    sb_str(&sb, " budget=");       sb_uint(&sb, s_budget_ms);
    sb_str(&sb, " stream=");       sb_uint(&sb, s_stream ? 1u : 0u);
    sb_str(&sb, " readings=");     sb_uint(&sb, s_readings);
    sb_str(&sb, " valid=");        sb_uint(&sb, s_valid);
    sb_str(&sb, " last_mm=");      sb_uint(&sb, t->mm);
    sb_str(&sb, " last_status=");  sb_uint(&sb, t->status);
    sb_str(&sb, " age_ms=");       sb_uint(&sb, t->ever_valid ? now - t->t_valid_ms : 99999u);
    sb_str(&sb, " i2c_errors=");   sb_uint(&sb, tof_i2c_errors());
    sb_str(&sb, " dropped=");      sb_uint(&sb, link_dropped());
    link_writeln(buf);
}

/* ----------------------------------------------------------- commands --- */

static bool arg_long(const tof_cmd_t *c, long lo, long hi, long *out)
{
    return c->argc == 1 && parse_long(c->argv[0], out) && *out >= lo && *out <= hi;
}

static void handle(const char *line, uint32_t now)
{
    tof_cmd_t c;
    bool too_long;
    if (!tof_cmd_parse(line, &c, &too_long)) {
        return;
    }
    long v;
    if (strcmp(c.word, "PING") == 0) {
        link_writeln("PONG");
    } else if (strcmp(c.word, "VER") == 0) {
        reply2("ACK VER", FW_VERSION);
    } else if (strcmp(c.word, "STATUS") == 0) {
        send_status(now);
    } else if (strcmp(c.word, "STREAM") == 0) {
        if (!arg_long(&c, 0, 1, &v)) {
            reply2("ERR", "usage: STREAM 0|1");
            return;
        }
        s_stream = (v == 1);
        reply_uint("ACK STREAM", (unsigned long)v);
        if (s_stream) {
            send_header();
        }
    } else if (strcmp(c.word, "BUDGET") == 0) {
        if (!arg_long(&c, TOF_BUDGET_MIN_MS, TOF_BUDGET_MAX_MS, &v)) {
            reply2("ERR", "usage: BUDGET 10..200");
        } else if (!tof_present()) {
            reply2("ERR", "no sensor (try RESET)");
        } else if (!tof_set_budget((uint32_t)v)) {
            reply2("ERR", "sensor did not accept the budget");
        } else {
            s_budget_ms = (uint32_t)v;
            reply_uint("ACK BUDGET", (unsigned long)v);
        }
    } else if (strcmp(c.word, "STATS") == 0) {
        if (!arg_long(&c, 1, TOF_STATS_MAX, &v)) {
            reply2("ERR", "usage: STATS 1..20000");
        } else if (!tof_present()) {
            reply2("ERR", "no sensor (try RESET)");
        } else {
            stats_start(&s_stats, (uint32_t)v);
            reply_uint("ACK STATS", (unsigned long)v);
        }
    } else if (strcmp(c.word, "RESET") == 0) {
        reply2("ACK", "RESET");
        (void)tof_init(s_budget_ms);
        send_tof_state("EVT TOF");
    } else if (strcmp(c.word, "HELP") == 0) {
        link_writeln("ACK HELP PING VER STATUS STREAM 0|1 BUDGET 10..200 STATS n RESET");
    } else {
        reply2("ERR unknown command", c.word);
    }
}

/* --------------------------------------------------------------- LEDs --- */

static void leds(uint32_t now)
{
    const tof_sample_t *t = tof_latest();
    bool fresh_good = tof_present() && t->ever_valid && t->status == 0u
                      && (now - t->t_valid_ms) <= STALE_MS;
    HAL_GPIO_WritePin(LED_PORT, LED_GREEN_PIN, fresh_good ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_PORT, LED_RED_PIN, fresh_good ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_PORT, LED_BLUE_PIN, s_stream ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* --------------------------------------------------------- entry points - */

void App_Init(void)
{
    s_stream = false;
    s_readings = 0;
    s_valid = 0;
    s_budget_ms = TOF_DEFAULT_BUDGET_MS;
    stats_start(&s_stats, 0);
    s_seq_seen = tof_latest()->seq;
    link_init();
    (void)tof_init(s_budget_ms);
    send_tof_state("EVT BOOT fw=" FW_VERSION);
}

void App_Loop(void)
{
    uint32_t now = HAL_GetTick();
    char line[LINK_LINE_MAX];

    link_poll();
    while (link_read_line(line, sizeof(line))) {
        handle(line, now);
    }

    tof_poll(now);
    const tof_sample_t *t = tof_latest();
    if (t->seq != s_seq_seen) {
        s_seq_seen = t->seq;
        s_readings++;
        if (t->status == 0u) {
            s_valid++;
        }
        if (s_stream) {
            send_reading(t);
        }
        if (stats_add(&s_stats, t->t_ms, t->mm, t->status)) {
            char buf[160];
            strbuf_t sb;
            sb_init(&sb, buf, sizeof(buf));
            stats_format(&s_stats, &sb);
            link_writeln(buf);
        }
        if (s_readings % BLINK_EVERY == 0u) {
            HAL_GPIO_TogglePin(LED_PORT, LED_ORANGE_PIN);
        }
    }
    leds(now);
}
