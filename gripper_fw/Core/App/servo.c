/*
 * servo.c - STS3215 transactions over USART3 (see servo.h).
 *
 * Receiving: before sending a request, DMA reception is started into a
 * buffer. While waiting, the code checks how many bytes the DMA has stored
 * and looks for the servo's reply. This cannot miss bytes at 1 Mbaud, and
 * it works whether or not the servo board echoes the request back.
 */
#include "servo.h"
#include "board.h"
#include "config.h"
#include "sts_packet.h"
#include <string.h>

static uint8_t s_rx[64];
static uint8_t s_last_err = 0;

static bool transact(uint8_t id, const uint8_t *tx, size_t tx_len,
                     uint8_t *data, uint8_t data_len)
{
    (void)HAL_UART_AbortReceive(&huart3);
    if (HAL_UART_Receive_DMA(&huart3, s_rx, sizeof(s_rx)) != HAL_OK) {
        return false;
    }
    if (HAL_UART_Transmit(&huart3, (uint8_t *)tx, (uint16_t)tx_len, 5) != HAL_OK) {
        (void)HAL_UART_AbortReceive(&huart3);
        return false;
    }

    bool ok = false;
    uint32_t t0 = HAL_GetTick();
    for (;;) {
        size_t got = sizeof(s_rx) - (size_t)__HAL_DMA_GET_COUNTER(huart3.hdmarx);
        uint8_t err = 0, np = 0;
        const uint8_t *params = NULL;
        int r = sts_find_status(s_rx, got, id, tx, tx_len, &err, &params, &np);
        if (r == STS_FOUND) {
            s_last_err = err;
            if (np >= data_len) {
                if (data_len > 0) {
                    memcpy(data, params, data_len);
                }
                ok = true;
            }
            break;
        }
        if (r == STS_BAD_CHECK) {
            break;
        }
        if (HAL_GetTick() - t0 > SERVO_REPLY_TIMEOUT_MS) {
            break;
        }
    }
    (void)HAL_UART_AbortReceive(&huart3);
    return ok;
}

bool servo_ping(uint8_t id)
{
    uint8_t tx[STS_MAX_PACKET];
    size_t n = sts_build(id, STS_INST_PING, NULL, 0, tx);
    return transact(id, tx, n, NULL, 0);
}

bool servo_read_u8(uint8_t id, uint8_t reg, uint8_t *value)
{
    uint8_t tx[STS_MAX_PACKET];
    size_t n = sts_build_read(id, reg, 1, tx);
    return transact(id, tx, n, value, 1);
}

bool servo_read_u16(uint8_t id, uint8_t reg, uint16_t *value)
{
    uint8_t tx[STS_MAX_PACKET];
    uint8_t d[2];
    size_t n = sts_build_read(id, reg, 2, tx);
    if (!transact(id, tx, n, d, 2)) {
        return false;
    }
    *value = (uint16_t)(d[0] | ((uint16_t)d[1] << 8));   /* low byte first */
    return true;
}

bool servo_write_u8(uint8_t id, uint8_t reg, uint8_t value)
{
    uint8_t tx[STS_MAX_PACKET];
    size_t n = sts_build_write_u8(id, reg, value, tx);
    return transact(id, tx, n, NULL, 0);
}

bool servo_write_u16(uint8_t id, uint8_t reg, uint16_t value)
{
    uint8_t tx[STS_MAX_PACKET];
    size_t n = sts_build_write_u16(id, reg, value, tx);
    return transact(id, tx, n, NULL, 0);
}

uint8_t servo_last_error(void)
{
    return s_last_err;
}
