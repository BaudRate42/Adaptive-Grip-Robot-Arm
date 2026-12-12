/*
 * modbus_rtu.h - the few Modbus RTU messages the DFRobot tactile array uses.
 *
 * The array answers "read input registers" (function 0x04) with one 16-bit
 * value per sensing point, starting at register 0x0007, high byte first.
 * Settings are written with "write multiple registers" (function 0x10).
 * DFRobot's own library sends setting values low byte first, so
 * mb_build_write_value() does the same.
 */
#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include <stddef.h>
#include <stdint.h>

#define MB_FUNC_READ_INPUT   0x04u
#define MB_FUNC_WRITE_MULTI  0x10u

/* Error codes returned by the parse functions */
#define MB_OK            0
#define MB_ERR_SHORT    -1   /* not enough bytes yet             */
#define MB_ERR_CRC      -2   /* checksum does not match          */
#define MB_ERR_ADDR     -3   /* reply from a different address   */
#define MB_ERR_FUNC     -4   /* unexpected function code         */
#define MB_ERR_EXCEPT   -5   /* device reported an error         */
#define MB_ERR_FORMAT   -6   /* wrong byte count                 */

uint16_t mb_crc16(const uint8_t *data, size_t len);

/* Builds an 8-byte "read input registers" request. Returns its length. */
size_t mb_build_read_input(uint8_t addr, uint16_t start, uint16_t count, uint8_t *out);

/* Builds a request that writes one 16-bit setting, low byte first, the way
 * the DFRobot library does. Returns its length (11 bytes).                 */
size_t mb_build_write_value(uint8_t addr, uint16_t reg, uint16_t value, uint8_t *out);

/* Checks a reply to mb_build_read_input() and copies the register values.
 * len is the number of bytes received.                                     */
int mb_parse_read_input(const uint8_t *buf, size_t len, uint8_t addr,
                        uint16_t count, uint16_t *regs);

/* Checks the 8-byte reply to mb_build_write_value(). */
int mb_parse_write_ack(const uint8_t *buf, size_t len, uint8_t addr, uint16_t reg);

#endif /* MODBUS_RTU_H */
