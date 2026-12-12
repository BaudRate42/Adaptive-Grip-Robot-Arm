/*
 * tactile.c - SEN0704 tactile array driver (see tactile.h).
 *
 * Registers (from DFRobot's library):
 *   input   0x0007..  one value per sensing point (36 for SEN0704)
 *   input   0x002B    model (1 = 6x6 SEN0704, 0 = 4x8 SEN0705)
 *   holding 0x0006    threshold, 0 to 4095 (default 50)
 *   holding 0x0008    sample rate (0 = 20 Hz, 1 = 50 Hz)
 */
#include "tactile.h"
#include "board.h"
#include "modbus_rtu.h"
#include <string.h>

#define REG_DATA          0x0007u
#define REG_MODEL         0x002Bu
#define REG_THRESHOLD     0x0006u
#define REG_SAMPLE_RATE   0x0008u
#define RATE_50HZ         1u

#define POLL_PERIOD_MS    20u
#define REPLY_TIMEOUT_MS  40u

typedef enum { T_IDLE, T_WAITING } tstate_t;

static uint8_t  s_tx[16];
static size_t   s_tx_len;
static uint8_t  s_rx[3 + 2 * TACTILE_POINTS + 2 + 8];
static volatile uint16_t s_rx_len;
static volatile bool s_rx_event;
static volatile bool s_rx_error;

static tstate_t s_state = T_IDLE;
static uint32_t s_t_req = 0;
static uint16_t s_frame[TACTILE_POINTS];
static uint32_t s_seq = 0;
static uint32_t s_t_ok = 0;
static uint32_t s_errors = 0;
static bool     s_present = false;

/* ----------------------------------------------------- receive helpers --- */

static bool start_rx(size_t offset)
{
    s_rx_event = false;
    s_rx_error = false;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart4, &s_rx[offset], (uint16_t)(sizeof(s_rx) - offset)) != HAL_OK) {
        return false;
    }
    /* only the "line went idle" event is wanted, not the half-full event */
    __HAL_DMA_DISABLE_IT(huart4.hdmarx, DMA_IT_HT);
    return true;
}

static bool send_request(const uint8_t *tx, size_t len)
{
    (void)HAL_UART_AbortReceive(&huart4);
    s_rx_len = 0;
    if (!start_rx(0)) {
        return false;
    }
    return HAL_UART_Transmit(&huart4, (uint8_t *)tx, (uint16_t)len, 10) == HAL_OK;
}

void tactile_rx_event(uint16_t size)
{
    /* size counts from the start of the buffer passed to start_rx() */
    uint16_t base = s_rx_len;
    s_rx_len = (uint16_t)(base + size);
    s_rx_event = true;
}

void tactile_rx_error(void)
{
    s_rx_error = true;
}

/* Blocking exchange, used only during start-up. Returns the parse result. */
static int blocking_exchange(const uint8_t *tx, size_t len, uint16_t expect_reg,
                             bool is_write, uint16_t *regs, uint16_t count)
{
    if (!send_request(tx, len)) {
        return MB_ERR_SHORT;
    }
    uint32_t t0 = HAL_GetTick();
    int r = MB_ERR_SHORT;
    while (HAL_GetTick() - t0 < 100u) {
        if (s_rx_event) {
            s_rx_event = false;
            r = is_write ? mb_parse_write_ack(s_rx, s_rx_len, TACTILE_ADDR, expect_reg)
                         : mb_parse_read_input(s_rx, s_rx_len, TACTILE_ADDR, count, regs);
            if (r != MB_ERR_SHORT) {
                break;
            }
            (void)start_rx(s_rx_len);   /* reply arrived in pieces; keep going */
        }
    }
    (void)HAL_UART_AbortReceive(&huart4);
    return r;
}

static bool write_value(uint16_t reg, uint16_t value)
{
    size_t n = mb_build_write_value(TACTILE_ADDR, reg, value, s_tx);
    return blocking_exchange(s_tx, n, reg, true, NULL, 0) == MB_OK;
}

/* ------------------------------------------------------------- public --- */

bool tactile_init(uint16_t threshold)
{
    uint16_t model = 0xFFFF;
    size_t n;

    HAL_Delay(500);   /* the array needs time after power-up (DFRobot library) */

    n = mb_build_read_input(TACTILE_ADDR, REG_MODEL, 1, s_tx);
    if (blocking_exchange(s_tx, n, 0, false, &model, 1) != MB_OK) {
        s_present = false;
        return false;
    }
    /* A different model still works if TACTILE_SEN0705 in config.h is wrong,
     * but the grid size would be wrong, so treat it as "not present".       */
    if (model != TACTILE_MODEL_ID) {
        s_present = false;
        return false;
    }
    (void)write_value(REG_SAMPLE_RATE, RATE_50HZ);
    (void)write_value(REG_THRESHOLD, threshold);
    s_present = true;
    s_state = T_IDLE;
    return true;
}

bool tactile_present(void)
{
    return s_present;
}

bool tactile_set_threshold(uint16_t threshold)
{
    if (!s_present) {
        return false;
    }
    (void)HAL_UART_AbortReceive(&huart4);
    s_state = T_IDLE;
    return write_value(REG_THRESHOLD, threshold);
}

void tactile_poll(uint32_t now_ms)
{
    if (!s_present) {
        return;
    }
    if (s_state == T_IDLE) {
        if (now_ms - s_t_req < POLL_PERIOD_MS) {
            return;
        }
        s_t_req = now_ms;
        s_tx_len = mb_build_read_input(TACTILE_ADDR, REG_DATA, TACTILE_POINTS, s_tx);
        if (send_request(s_tx, s_tx_len)) {
            s_state = T_WAITING;
        } else {
            s_errors++;
        }
        return;
    }

    /* T_WAITING */
    if (s_rx_error) {
        s_errors++;
        (void)HAL_UART_AbortReceive(&huart4);
        s_state = T_IDLE;
        return;
    }
    if (s_rx_event) {
        s_rx_event = false;
        uint16_t regs[TACTILE_POINTS];
        int r = mb_parse_read_input(s_rx, s_rx_len, TACTILE_ADDR, TACTILE_POINTS, regs);
        if (r == MB_OK) {
            memcpy(s_frame, regs, sizeof(s_frame));
            s_seq++;
            s_t_ok = now_ms;
            (void)HAL_UART_AbortReceive(&huart4);
            s_state = T_IDLE;
            return;
        }
        if (r == MB_ERR_SHORT && now_ms - s_t_req < REPLY_TIMEOUT_MS) {
            (void)start_rx(s_rx_len);   /* rest of the reply is still coming */
            return;
        }
        s_errors++;
        (void)HAL_UART_AbortReceive(&huart4);
        s_state = T_IDLE;
        return;
    }
    if (now_ms - s_t_req > REPLY_TIMEOUT_MS) {
        s_errors++;
        (void)HAL_UART_AbortReceive(&huart4);
        s_state = T_IDLE;
    }
}

const uint16_t *tactile_frame(void) { return s_frame; }
uint32_t tactile_seq(void)          { return s_seq; }
uint32_t tactile_last_ok_ms(void)   { return s_t_ok; }
uint32_t tactile_errors(void)       { return s_errors; }
