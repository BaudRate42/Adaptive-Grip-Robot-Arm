/*
 * sts_packet.c - Feetech STS3215 packets (see sts_packet.h).
 */
#include "sts_packet.h"
#include <string.h>

size_t sts_build(uint8_t id, uint8_t instr, const uint8_t *params, uint8_t nparams, uint8_t *out)
{
    uint8_t len = (uint8_t)(nparams + 2u);
    uint8_t sum = (uint8_t)(id + len + instr);
    size_t n = 0;
    out[n++] = 0xFF;
    out[n++] = 0xFF;
    out[n++] = id;
    out[n++] = len;
    out[n++] = instr;
    for (uint8_t i = 0; i < nparams; i++) {
        out[n++] = params[i];
        sum = (uint8_t)(sum + params[i]);
    }
    out[n++] = (uint8_t)(~sum);
    return n;
}

size_t sts_build_read(uint8_t id, uint8_t reg, uint8_t nbytes, uint8_t *out)
{
    uint8_t p[2] = {reg, nbytes};
    return sts_build(id, STS_INST_READ, p, 2, out);
}

size_t sts_build_write_u8(uint8_t id, uint8_t reg, uint8_t value, uint8_t *out)
{
    uint8_t p[2] = {reg, value};
    return sts_build(id, STS_INST_WRITE, p, 2, out);
}

size_t sts_build_write_u16(uint8_t id, uint8_t reg, uint16_t value, uint8_t *out)
{
    uint8_t p[3] = {reg, (uint8_t)(value & 0xFFu), (uint8_t)(value >> 8)};
    return sts_build(id, STS_INST_WRITE, p, 3, out);
}

int sts_find_status(const uint8_t *buf, size_t len, uint8_t id,
                    const uint8_t *sent, size_t sent_len,
                    uint8_t *error, const uint8_t **params, uint8_t *nparams)
{
    size_t i = 0;
    while (i + 4 <= len) {
        if (buf[i] != 0xFF || buf[i + 1] != 0xFF) {
            i++;
            continue;
        }
        uint8_t pid = buf[i + 2];
        uint8_t plen = buf[i + 3];
        if (pid == 0xFF) {           /* three FFs in a row: shift by one */
            i++;
            continue;
        }
        size_t total = 4u + plen;    /* FF FF ID LEN + (LEN bytes)      */
        if (plen < 2) {
            i++;
            continue;
        }
        if (i + total > len) {
            return STS_NEED_MORE;    /* packet started, not finished     */
        }
        /* skip an exact copy of our own request (echo) */
        if (sent != NULL && total == sent_len && memcmp(&buf[i], sent, sent_len) == 0) {
            i += total;
            continue;
        }
        if (pid != id) {
            i += total;
            continue;
        }
        uint8_t sum = 0;
        for (size_t k = 2; k < total - 1; k++) {
            sum = (uint8_t)(sum + buf[i + k]);
        }
        if ((uint8_t)(~sum) != buf[i + total - 1]) {
            return STS_BAD_CHECK;
        }
        *error = buf[i + 4];
        *params = &buf[i + 5];
        *nparams = (uint8_t)(plen - 2u);
        return STS_FOUND;
    }
    return STS_NEED_MORE;
}

int16_t sts_decode_load(uint16_t raw)
{
    int16_t mag = (int16_t)(raw & 0x03FFu);
    return (raw & 0x0400u) ? (int16_t)(-mag) : mag;
}
