/*
 * modbus_rtu.c - Modbus RTU framing for the tactile array (see modbus_rtu.h).
 */
#include "modbus_rtu.h"

uint16_t mb_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 1u) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static size_t append_crc(uint8_t *out, size_t n)
{
    uint16_t crc = mb_crc16(out, n);
    out[n++] = (uint8_t)(crc & 0xFFu);   /* Modbus sends the CRC low byte first */
    out[n++] = (uint8_t)(crc >> 8);
    return n;
}

static int check_crc(const uint8_t *buf, size_t len)
{
    if (len < 4) {
        return MB_ERR_SHORT;
    }
    uint16_t got = (uint16_t)(buf[len - 2] | ((uint16_t)buf[len - 1] << 8));
    return (got == mb_crc16(buf, len - 2)) ? MB_OK : MB_ERR_CRC;
}

size_t mb_build_read_input(uint8_t addr, uint16_t start, uint16_t count, uint8_t *out)
{
    size_t n = 0;
    out[n++] = addr;
    out[n++] = MB_FUNC_READ_INPUT;
    out[n++] = (uint8_t)(start >> 8);
    out[n++] = (uint8_t)(start & 0xFFu);
    out[n++] = (uint8_t)(count >> 8);
    out[n++] = (uint8_t)(count & 0xFFu);
    return append_crc(out, n);
}

size_t mb_build_write_value(uint8_t addr, uint16_t reg, uint16_t value, uint8_t *out)
{
    size_t n = 0;
    out[n++] = addr;
    out[n++] = MB_FUNC_WRITE_MULTI;
    out[n++] = (uint8_t)(reg >> 8);
    out[n++] = (uint8_t)(reg & 0xFFu);
    out[n++] = 0x00;           /* one register */
    out[n++] = 0x01;
    out[n++] = 0x02;           /* two data bytes */
    out[n++] = (uint8_t)(value & 0xFFu);   /* low byte first, as DFRobot does */
    out[n++] = (uint8_t)(value >> 8);
    return append_crc(out, n);
}

int mb_parse_read_input(const uint8_t *buf, size_t len, uint8_t addr,
                        uint16_t count, uint16_t *regs)
{
    if (len < 5) {
        return MB_ERR_SHORT;
    }
    if (buf[0] != addr) {
        return MB_ERR_ADDR;
    }
    if (buf[1] == (MB_FUNC_READ_INPUT | 0x80u)) {
        return (check_crc(buf, 5) == MB_OK) ? MB_ERR_EXCEPT : MB_ERR_CRC;
    }
    if (buf[1] != MB_FUNC_READ_INPUT) {
        return MB_ERR_FUNC;
    }
    size_t want = 3u + 2u * count + 2u;
    if (len < want) {
        return MB_ERR_SHORT;
    }
    if (buf[2] != 2u * count) {
        return MB_ERR_FORMAT;
    }
    int c = check_crc(buf, want);
    if (c != MB_OK) {
        return c;
    }
    for (uint16_t i = 0; i < count; i++) {
        regs[i] = (uint16_t)(((uint16_t)buf[3 + 2 * i] << 8) | buf[4 + 2 * i]);
    }
    return MB_OK;
}

int mb_parse_write_ack(const uint8_t *buf, size_t len, uint8_t addr, uint16_t reg)
{
    if (len < 5) {
        return MB_ERR_SHORT;
    }
    if (buf[0] != addr) {
        return MB_ERR_ADDR;
    }
    if (buf[1] == (MB_FUNC_WRITE_MULTI | 0x80u)) {
        return (check_crc(buf, 5) == MB_OK) ? MB_ERR_EXCEPT : MB_ERR_CRC;
    }
    if (buf[1] != MB_FUNC_WRITE_MULTI) {
        return MB_ERR_FUNC;
    }
    if (len < 8) {
        return MB_ERR_SHORT;
    }
    int c = check_crc(buf, 8);
    if (c != MB_OK) {
        return c;
    }
    uint16_t got_reg = (uint16_t)(((uint16_t)buf[2] << 8) | buf[3]);
    return (got_reg == reg) ? MB_OK : MB_ERR_FORMAT;
}
