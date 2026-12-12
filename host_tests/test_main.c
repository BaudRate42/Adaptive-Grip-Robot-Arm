/*
 * test_main.c - laptop-side tests for the firmware's hardware-free code.
 *
 * Build and run (VS Code terminal, or any terminal with gcc and make):
 *     cd host_tests
 *     make
 * On Windows without make, see README.md for the single gcc command.
 *
 * The grasp tests drive grasp.c with a simple simulated gripper: the jaw
 * goes exactly where it is told, force rises in proportion to how far the
 * jaw is pushed past the object's surface, and the ToF reading jumps by the
 * lift height when the grip is too weak to lift the object.
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "util.h"
#include "cfg.h"
#include "fsr_cal.h"
#include "modbus_rtu.h"
#include "sts_packet.h"
#include "contact.h"
#include "force_ctrl.h"
#include "grasp.h"
#include "protocol.h"

static int g_fail = 0, g_pass = 0;

#define CHECK(cond) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } \
} while (0)

#define CHECK_NEAR(a, b, tol) CHECK(fabs((double)(a) - (double)(b)) <= (tol))

/* ------------------------------------------------------------- util --- */
static void test_util(void)
{
    char buf[32];
    strbuf_t sb;
    sb_init(&sb, buf, sizeof(buf)); sb_float(&sb, 1.05f, 2);  CHECK(strcmp(buf, "1.05") == 0);
    sb_init(&sb, buf, sizeof(buf)); sb_float(&sb, -0.5f, 1);  CHECK(strcmp(buf, "-0.5") == 0);
    sb_init(&sb, buf, sizeof(buf)); sb_float(&sb, 12.0f, 0);  CHECK(strcmp(buf, "12") == 0);
    sb_init(&sb, buf, sizeof(buf)); sb_float(&sb, 0.0049f, 3); CHECK(strcmp(buf, "0.005") == 0);
    sb_init(&sb, buf, sizeof(buf)); sb_int(&sb, -42);         CHECK(strcmp(buf, "-42") == 0);
    sb_init(&sb, buf, 5); sb_str(&sb, "abcdefgh");            CHECK(strcmp(buf, "abcd") == 0);
    float f; long l;
    CHECK(parse_float("2.5", &f) && f == 2.5f);
    CHECK(!parse_float("2.5x", &f));
    CHECK(parse_long("-7", &l) && l == -7);
    CHECK(!parse_long("", &l));
}

/* -------------------------------------------------------------- cfg --- */
static void test_cfg(void)
{
    cfg_t c;
    cfg_defaults(&c);
    CHECK(!cfg_gripper_ready(&c));
    CHECK(cfg_set(&c, "open_pos", "2600") == 0);
    CHECK(cfg_set(&c, "limit_pos", "1500") == 0);
    CHECK(cfg_gripper_ready(&c));
    CHECK(cfg_set(&c, "d_th", "3.5") == 0 && c.d_th == 3.5f);
    CHECK(cfg_set(&c, "nope", "1") == -1);
    CHECK(cfg_set(&c, "d_th", "abc") == -2);
    CHECK(cfg_set(&c, "torque_limit", "5000") == -3);
    char buf[64];
    strbuf_t sb;
    sb_init(&sb, buf, sizeof(buf));
    CHECK(cfg_describe(&c, 0, &sb) && strcmp(buf, "open_pos=2600") == 0);
    size_t n = 0;
    while (1) { sb_init(&sb, buf, sizeof(buf)); if (!cfg_describe(&c, n, &sb)) break; n++; }
    CHECK(n > 30);
}

/* ---------------------------------------------------------- fsr_cal --- */
static void test_fsr_cal(void)
{
    fsr_cal_t cal;
    fsr_cal_defaults(&cal);
    CHECK(!cal.measured);
    CHECK_NEAR(fsr_cal_force(&cal, 0.625f), 1.0f, 1e-4);
    CHECK_NEAR(fsr_cal_force(&cal, 0.0f), 0.0f, 1e-6);
    float r[] = {0.1f, 0.5f, 0.9f};
    float f[] = {0.0f, 2.0f, 6.0f};
    CHECK(fsr_cal_load(&cal, 3, r, f) && cal.measured);
    CHECK_NEAR(fsr_cal_force(&cal, 0.3f), 1.0f, 1e-5);
    CHECK_NEAR(fsr_cal_force(&cal, 0.7f), 4.0f, 1e-5);
    CHECK_NEAR(fsr_cal_force(&cal, 0.95f), 6.5f, 1e-4);   /* extends last segment */
    float bad_r[] = {0.5f, 0.4f};
    float bad_f[] = {1.0f, 2.0f};
    CHECK(!fsr_cal_load(&cal, 2, bad_r, bad_f));
    CHECK_NEAR(fsr_cal_force(&cal, 0.3f), 1.0f, 1e-5);    /* old table kept */
}

/* ----------------------------------------------------------- modbus --- */
static void test_modbus(void)
{
    uint8_t b[16];
    /* known Modbus example: 01 04 00 07 00 24 -> CRC from a reference tool */
    size_t n = mb_build_read_input(1, 0x0007, 36, b);
    CHECK(n == 8);
    CHECK(b[0] == 0x01 && b[1] == 0x04 && b[2] == 0x00 && b[3] == 0x07 && b[5] == 0x24);
    CHECK(mb_crc16(b, 8) == 0);   /* CRC over a frame including its CRC is 0 */

    /* the classic textbook frame 01 03 00 00 00 0A has CRC C5 CD */
    uint8_t ref[6] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x0A};
    uint16_t crc = mb_crc16(ref, 6);
    CHECK((crc & 0xFF) == 0xC5 && (crc >> 8) == 0xCD);

    n = mb_build_write_value(1, 0x0008, 1, b);
    CHECK(n == 11 && b[1] == 0x10 && b[7] == 0x01 && b[8] == 0x00);   /* value low byte first */

    /* build a fake reply with 36 registers */
    uint8_t rep[3 + 72 + 2];
    rep[0] = 1; rep[1] = 4; rep[2] = 72;
    for (int i = 0; i < 36; i++) { rep[3 + 2 * i] = (uint8_t)(i >> 8); rep[4 + 2 * i] = (uint8_t)(i * 7); }
    uint16_t c2 = mb_crc16(rep, 75);
    rep[75] = (uint8_t)(c2 & 0xFF); rep[76] = (uint8_t)(c2 >> 8);
    uint16_t regs[36];
    CHECK(mb_parse_read_input(rep, 77, 1, 36, regs) == MB_OK);
    CHECK(regs[5] == 35 && regs[35] == (uint16_t)((35 * 7) & 0xFF));
    CHECK(mb_parse_read_input(rep, 50, 1, 36, regs) == MB_ERR_SHORT);
    rep[10] ^= 0x01;
    CHECK(mb_parse_read_input(rep, 77, 1, 36, regs) == MB_ERR_CRC);
    CHECK(mb_parse_read_input(rep, 77, 2, 36, regs) == MB_ERR_ADDR);

    /* write acknowledgement */
    uint8_t ack[8] = {1, 0x10, 0x00, 0x08, 0x00, 0x01, 0, 0};
    uint16_t c3 = mb_crc16(ack, 6);
    ack[6] = (uint8_t)(c3 & 0xFF); ack[7] = (uint8_t)(c3 >> 8);
    CHECK(mb_parse_write_ack(ack, 8, 1, 0x0008) == MB_OK);
    CHECK(mb_parse_write_ack(ack, 8, 1, 0x0006) == MB_ERR_FORMAT);
}

/* -------------------------------------------------------------- sts --- */
static void test_sts(void)
{
    uint8_t tx[32];
    /* Feetech manual example: read position of ID 1 -> FF FF 01 04 02 38 02 BE */
    size_t n = sts_build_read(1, 0x38, 2, tx);
    uint8_t want[] = {0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, 0xBE};
    CHECK(n == sizeof(want) && memcmp(tx, want, n) == 0);

    /* reply: FF FF 01 04 00 <lo> <hi> CHK  for position 0x0800 */
    uint8_t rep[8] = {0xFF, 0xFF, 0x01, 0x04, 0x00, 0x00, 0x08, 0};
    rep[7] = (uint8_t)~(0x01 + 0x04 + 0x00 + 0x00 + 0x08);
    uint8_t err = 0xAA, np = 0;
    const uint8_t *p = NULL;
    CHECK(sts_find_status(rep, 8, 1, tx, n, &err, &p, &np) == STS_FOUND);
    CHECK(err == 0 && np == 2 && (p[0] | (p[1] << 8)) == 0x0800);

    /* same reply preceded by an echo of the request */
    uint8_t both[16];
    memcpy(both, tx, n);
    memcpy(both + n, rep, 8);
    CHECK(sts_find_status(both, n + 8, 1, tx, n, &err, &p, &np) == STS_FOUND);
    CHECK((p[0] | (p[1] << 8)) == 0x0800);

    /* only the echo so far: keep waiting */
    CHECK(sts_find_status(both, n, 1, tx, n, &err, &p, &np) == STS_NEED_MORE);
    /* half a reply: keep waiting */
    CHECK(sts_find_status(both, n + 5, 1, tx, n, &err, &p, &np) == STS_NEED_MORE);
    /* corrupted reply */
    both[n + 6] ^= 0x10;
    CHECK(sts_find_status(both, n + 8, 1, tx, n, &err, &p, &np) == STS_BAD_CHECK);

    CHECK(sts_decode_load(0x0064) == 100);
    CHECK(sts_decode_load(0x0464) == -100);

    n = sts_build_write_u16(6, 42, 0x0123, tx);
    CHECK(n == 9 && tx[2] == 6 && tx[3] == 5 && tx[4] == 3 && tx[5] == 42 && tx[6] == 0x23 && tx[7] == 0x01);
}

/* ---------------------------------------------------------- contact --- */
static void test_contact(void)
{
    contact_baseline_t b;
    contact_baseline_start(&b);
    uint16_t raw[TACTILE_POINTS];
    for (int f = 0; f < 5; f++) {
        for (int k = 0; k < TACTILE_POINTS; k++) raw[k] = (uint16_t)(10 + (k + f) % 4);
        contact_baseline_add(&b, raw);
    }
    contact_baseline_finish(&b);
    CHECK(b.ready);

    contact_metrics_t m;
    contact_compute(&b, raw, 20, &m);
    CHECK(m.n_active == 0 && m.sum == 0.0f);

    /* press the two center-most points equally: center of contact near 0 */
    int k1 = (TACTILE_ROWS / 2) * TACTILE_COLS + TACTILE_COLS / 2;
    int k2 = (TACTILE_ROWS / 2 - 1) * TACTILE_COLS + TACTILE_COLS / 2 - 1;
    raw[k1] = 500; raw[k2] = 500;
    contact_compute(&b, raw, 20, &m);
    CHECK(m.n_active == 2);
    CHECK_NEAR(m.u_mm, 0.0, 1e-4);
    CHECK_NEAR(m.v_mm, 0.0, 1e-4);

    /* press only the first point: corner of the grid */
    for (int k = 0; k < TACTILE_POINTS; k++) raw[k] = 10;
    raw[0] = 800;
    contact_compute(&b, raw, 20, &m);
    float u0, v0;
    contact_point_uv(0, &u0, &v0);
    CHECK(m.n_active == 1);
    CHECK_NEAR(m.u_mm, u0, 1e-4);
    CHECK_NEAR(fabs(u0), 0.5 * (TACTILE_ROWS - 1) * TACTILE_PITCH_MM, 1e-4);
}

/* ------------------------------------------------------- force_ctrl --- */
static void test_force_ctrl(void)
{
    cfg_t c;
    cfg_defaults(&c);
    c.open_pos = 2600; c.limit_pos = 1500;   /* closing counts down */
    jaw_t j;
    jaw_from_cfg(&c, &j);
    CHECK(j.dir == -1);
    CHECK(jaw_clamp(&j, 3000) == 2600 && jaw_clamp(&j, 1000) == 1500);

    fc_status_t st;
    int32_t p = force_ctrl_step(&c, &j, 2.0f, 1.0f, 2000, &st);   /* need more force */
    CHECK(!st.in_band && p == 2000 - 10);                         /* gain 10/N, capped at 10 */
    p = force_ctrl_step(&c, &j, 2.0f, 2.1f, 2000, &st);           /* inside +-10% */
    CHECK(st.in_band && p == 2000);
    p = force_ctrl_step(&c, &j, 2.0f, 2.5f, 2000, &st);           /* too much: open a bit */
    CHECK(p == 2005);
    p = force_ctrl_step(&c, &j, 5.0f, 0.0f, 1505, &st);           /* at the limit */
    CHECK(p == 1500 && st.at_limit);
}

/* ------------------------------------------------------- protocol --- */
static void test_protocol(void)
{
    char line[64];
    proto_line_t p;
    strcpy(line, "  set d_th 2.5\r");
    proto_parse(line, &p);
    CHECK(p.cmd == P_SET && p.argc == 2 && strcmp(p.argv[0], "d_th") == 0 && strcmp(p.argv[1], "2.5") == 0);
    strcpy(line, "open");
    proto_parse(line, &p);
    CHECK(p.cmd == P_RELEASE && p.argc == 0);
    strcpy(line, "CFG?");
    proto_parse(line, &p);
    CHECK(p.cmd == P_CFG_Q);
    strcpy(line, "bogus 1");
    proto_parse(line, &p);
    CHECK(p.cmd == P_UNKNOWN && strcmp(p.word, "bogus") == 0);
    strcpy(line, "   ");
    proto_parse(line, &p);
    CHECK(p.cmd == P_EMPTY);
}

/* ============================================ simulated grasp tests === */

typedef struct {
    cfg_t   cfg;
    grasp_t g;
    uint32_t now;
    int32_t jaw;            /* present jaw position (follows commands)  */
    int32_t surface;        /* jaw position where it touches the object */
    float   n_per_count;    /* force per count pushed past the surface  */
    float   f_needed;       /* grip force the object needs to be lifted */
    float   base_mm;        /* ToF distance to the object top           */
    float   lift_mm;        /* test lift height                          */
    bool    lifted;
    bool    tof_alive;
    bool    centered;
    char    events[2048];   /* every EVT line, joined                    */
} sim_t;

static void sim_init(sim_t *s)
{
    memset(s, 0, sizeof(*s));
    cfg_defaults(&s->cfg);
    s->cfg.open_pos = 2600;
    s->cfg.limit_pos = 1500;
    s->now = 1000;
    s->jaw = 2600;
    s->surface = 2200;
    s->n_per_count = 0.05f;
    s->f_needed = 1.18f;       /* egg estimate, Section II-B */
    s->base_mm = 30.0f;
    s->lift_mm = 5.0f;
    s->tof_alive = true;
    s->centered = true;
    grasp_init(&s->g, &s->cfg, s->now);
}

static float sim_force(const sim_t *s)
{
    int32_t pushed = s->surface - s->jaw;   /* closing counts down */
    return pushed > 0 ? (float)pushed * s->n_per_count : 0.0f;
}

/* Runs one 20 ms control period with an optional command. */
static void sim_tick(sim_t *s, grasp_cmd_t cmd)
{
    grasp_in_t in;
    memset(&in, 0, sizeof(in));
    s->now += 20;
    in.now_ms = s->now;
    in.force_n = sim_force(s);
    in.force_ok = true;
    in.servo_ok = true;
    in.servo_pos = s->jaw;

    /* ToF: 100 Hz, so a new sample every period */
    in.tof_new = s->tof_alive;
    in.tof_valid = true;
    bool held = sim_force(s) >= s->f_needed;
    in.tof_mm = s->base_mm + ((s->lifted && !held) ? s->lift_mm : 0.0f);
    in.tof_age_ms = s->tof_alive ? 0 : 5000;

    /* array: a frame every period */
    in.array_new = true;
    in.array_age_ms = 0;
    in.contact.n_active = (sim_force(s) > 0.5f) ? 4 : 0;
    in.contact.sum = sim_force(s) * 100.0f;
    in.contact.u_mm = s->centered ? 0.5f : 6.0f;
    in.contact.v_mm = 0.2f;
    in.cmd = cmd;

    grasp_out_t out;
    grasp_step(&s->g, &s->cfg, &in, &out);
    if (out.move) {
        s->jaw = out.goal;      /* the simulated servo moves instantly */
    }
    if (strncmp(out.msg, "EVT", 3) == 0 || strncmp(out.msg, "ERR", 3) == 0) {
        strncat(s->events, out.msg, sizeof(s->events) - strlen(s->events) - 2);
        strcat(s->events, "\n");
    }
}

/* Plays the laptop's part: lifts after READY_TO_LIFT, lowers after NOT_HELD. */
static void sim_run_laptop(sim_t *s, int max_ticks)
{
    size_t seen = 0;
    grasp_cmd_t next = GC_GRASP;
    for (int i = 0; i < max_ticks; i++) {
        sim_tick(s, next);
        next = GC_NONE;
        const char *ev = s->events + seen;
        if (strstr(ev, "READY_TO_LIFT")) { s->lifted = true;  next = GC_LIFTED; }
        if (strstr(ev, "NOT_HELD"))      { s->lifted = false; next = GC_LOWERED; }
        seen = strlen(s->events);
        if (s->g.state == GS_TRANSPORT || s->g.state == GS_IDLE || s->g.state == GS_FAULT) {
            if (i > 5) break;
        }
    }
}

static int count(const char *hay, const char *needle)
{
    int n = 0;
    for (const char *p = strstr(hay, needle); p; p = strstr(p + 1, needle)) n++;
    return n;
}

static void test_grasp_egg_second_attempt(void)
{
    sim_t s;
    sim_init(&s);
    sim_run_laptop(&s, 2000);
    /* Section IV-F: 1.0 N is not enough for an egg needing 1.18 N; held at 1.5 N */
    CHECK(s.g.state == GS_TRANSPORT);
    CHECK(count(s.events, "EVT READY_TO_LIFT") == 2);
    CHECK(count(s.events, "EVT NOT_HELD") == 1);
    CHECK(count(s.events, "EVT HELD attempt=2") == 1);
    CHECK(count(s.events, "target=1.50") >= 1);
    CHECK_NEAR(s.g.f_target, 1.5, 1e-4);
    CHECK(fabs(sim_force(&s) - 1.5f) <= force_band(&s.cfg, 1.5f) + 0.05f);
}

static void test_grasp_held_first_try(void)
{
    sim_t s;
    sim_init(&s);
    s.f_needed = 0.8f;
    sim_run_laptop(&s, 2000);
    CHECK(s.g.state == GS_TRANSPORT);
    CHECK(count(s.events, "EVT HELD attempt=1") == 1);
    CHECK(count(s.events, "NOT_HELD") == 0);

    /* transport: object slides 5 mm -> SLIP after slip_count readings */
    s.lifted = true;
    s.f_needed = 99.0f;
    for (int i = 0; i < 10; i++) sim_tick(&s, GC_NONE);
    CHECK(count(s.events, "EVT SLIP") == 1);

    /* release */
    sim_tick(&s, GC_RELEASE);
    for (int i = 0; i < 5; i++) sim_tick(&s, GC_NONE);
    CHECK(s.g.state == GS_IDLE && s.jaw == 2600);
    CHECK(count(s.events, "EVT OPEN") == 1);
}

static void test_grasp_force_limit(void)
{
    sim_t s;
    sim_init(&s);
    s.f_needed = 50.0f;       /* far beyond the ceiling */
    s.cfg.f_max = 3.0f;
    sim_run_laptop(&s, 5000);
    /* 1.0, 1.5, 2.25, 3.0 (capped) -> abort after the 4th failed lift */
    CHECK(count(s.events, "EVT READY_TO_LIFT") == 4);
    CHECK(count(s.events, "EVT ABORT reason=force_limit") == 1);
    CHECK(s.g.state == GS_IDLE && s.jaw == 2600);
}

static void test_grasp_misaligned(void)
{
    sim_t s;
    sim_init(&s);
    s.centered = false;
    sim_run_laptop(&s, 1000);
    CHECK(count(s.events, "EVT MISALIGNED") == 1);
    CHECK(count(s.events, "READY_TO_LIFT") == 0);
    CHECK(s.g.state == GS_IDLE);
}

static void test_grasp_no_contact(void)
{
    sim_t s;
    sim_init(&s);
    s.surface = 1000;         /* object narrower than the jaw can close */
    sim_run_laptop(&s, 1000);
    CHECK(count(s.events, "EVT NO_CONTACT") == 1);
    CHECK(s.g.state == GS_IDLE);
}

static void test_grasp_tof_fault_holds_jaw(void)
{
    sim_t s;
    sim_init(&s);
    sim_tick(&s, GC_GRASP);
    for (int i = 0; i < 200 && s.g.state != GS_WAIT_LIFT; i++) sim_tick(&s, GC_NONE);
    CHECK(s.g.state == GS_WAIT_LIFT);
    int32_t jaw_before = s.jaw;
    s.tof_alive = false;
    sim_tick(&s, GC_NONE);
    CHECK(s.g.state == GS_FAULT);
    CHECK(count(s.events, "EVT FAULT reason=tof") == 1);
    sim_tick(&s, GC_LIFTED);                       /* lift refused */
    CHECK(s.g.state == GS_FAULT && s.jaw == jaw_before);
    CHECK(count(s.events, "ERR unexpected") == 1);
    sim_tick(&s, GC_CLEAR);
    CHECK(s.g.state == GS_IDLE);
}

static void test_grasp_needs_jaw_positions(void)
{
    sim_t s;
    sim_init(&s);
    s.cfg.open_pos = 0;
    sim_tick(&s, GC_GRASP);
    CHECK(s.g.state == GS_IDLE);
    CHECK(count(s.events, "ERR jaw positions not set") == 1);
}

static void test_grasp_array_disabled(void)
{
    sim_t s;
    sim_init(&s);
    s.cfg.array_enabled = 0;
    s.centered = false;       /* would be misaligned, but the array is ignored */
    sim_run_laptop(&s, 2000);
    CHECK(s.g.state == GS_TRANSPORT);
}

/* Fixed-force baseline (Section II-E): verify = 0 carries even a weak grip,
 * but the HELD event still says what the test lift found.                  */
static void test_grasp_fixed_force_baseline(void)
{
    sim_t s;
    sim_init(&s);
    s.cfg.verify = 0;
    s.cfg.max_attempts = 1;
    sim_run_laptop(&s, 2000);
    CHECK(s.g.state == GS_TRANSPORT);
    CHECK(count(s.events, "EVT HELD attempt=1") == 1);
    CHECK(count(s.events, "unverified=tof") == 1);
    CHECK(count(s.events, "NOT_HELD") == 0);
    CHECK_NEAR(s.g.f_target, 1.0, 1e-4);
}

int main(void)
{
    test_util();
    test_cfg();
    test_fsr_cal();
    test_modbus();
    test_sts();
    test_contact();
    test_force_ctrl();
    test_protocol();
    test_grasp_egg_second_attempt();
    test_grasp_held_first_try();
    test_grasp_force_limit();
    test_grasp_misaligned();
    test_grasp_no_contact();
    test_grasp_tof_fault_holds_jaw();
    test_grasp_needs_jaw_positions();
    test_grasp_array_disabled();
    test_grasp_fixed_force_baseline();

    printf("%d checks passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
