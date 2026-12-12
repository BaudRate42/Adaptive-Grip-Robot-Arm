/*
 * sts_packet.h - Feetech STS3215 serial packets.
 *
 * Instruction packet: FF FF ID LEN INSTR PARAM... CHK
 * Status packet:      FF FF ID LEN ERROR PARAM... CHK
 * LEN = number of parameters + 2, CHK = ~(ID + LEN + INSTR/ERROR + PARAMS).
 * Multi-byte register values are sent low byte first.
 *
 * Some servo interface boards also return a copy (echo) of what the STM32
 * sent before the servo's reply. sts_find_status() skips that copy.
 */
#ifndef STS_PACKET_H
#define STS_PACKET_H

#include <stddef.h>
#include <stdint.h>

#define STS_INST_PING   0x01u
#define STS_INST_READ   0x02u
#define STS_INST_WRITE  0x03u

/* STS3215 registers used by this project */
#define STS_REG_MIN_POS_LIMIT  9u   /* 2 bytes */
#define STS_REG_MAX_POS_LIMIT 11u   /* 2 bytes */
#define STS_REG_TORQUE_ENABLE 40u   /* 1 byte  */
#define STS_REG_ACCELERATION  41u   /* 1 byte  */
#define STS_REG_GOAL_POSITION 42u   /* 2 bytes */
#define STS_REG_GOAL_TIME     44u   /* 2 bytes */
#define STS_REG_GOAL_SPEED    46u   /* 2 bytes */
#define STS_REG_TORQUE_LIMIT  48u   /* 2 bytes, 0 to 1000 */
#define STS_REG_PRESENT_POS   56u   /* 2 bytes */
#define STS_REG_PRESENT_LOAD  60u   /* 2 bytes, bit 10 = direction */
#define STS_REG_MOVING        66u   /* 1 byte  */

#define STS_MAX_PACKET 32u

/* Builds a packet; returns its length. nparams must be <= 26. */
size_t sts_build(uint8_t id, uint8_t instr, const uint8_t *params, uint8_t nparams, uint8_t *out);

size_t sts_build_read(uint8_t id, uint8_t reg, uint8_t nbytes, uint8_t *out);
size_t sts_build_write_u8(uint8_t id, uint8_t reg, uint8_t value, uint8_t *out);
size_t sts_build_write_u16(uint8_t id, uint8_t reg, uint16_t value, uint8_t *out);

/* Result codes for sts_find_status() */
#define STS_NEED_MORE   0    /* keep receiving                      */
#define STS_FOUND       1    /* reply found                          */
#define STS_BAD_CHECK  -1    /* a packet from our ID failed its check */

/* Looks through the bytes received so far for the servo's reply.
 *   buf, len   bytes received since the request was sent
 *   id         servo ID we expect a reply from
 *   sent, sent_len  the request we sent, so an echo of it can be skipped
 * On STS_FOUND: *error = servo error byte, params/nparams = reply data.   */
int sts_find_status(const uint8_t *buf, size_t len, uint8_t id,
                    const uint8_t *sent, size_t sent_len,
                    uint8_t *error, const uint8_t **params, uint8_t *nparams);

/* Present_Load uses bit 10 as the sign. Returns -1000 to +1000. */
int16_t sts_decode_load(uint16_t raw);

#endif /* STS_PACKET_H */
