/*
 * servo.h - gripper servo (STS3215, ID 6) on USART3 through servo board 2.
 *
 * Every call sends one request and waits up to SERVO_REPLY_TIMEOUT_MS for
 * the reply. At 1 Mbaud a full exchange takes well under 1 ms.
 * Servo board 2 must be in UART mode (jumper on A) with its TX pin wired to
 * the STM32's TX (PD8) and RX to RX (PD9), not crossed.
 */
#ifndef SERVO_H
#define SERVO_H

#include <stdbool.h>
#include <stdint.h>

bool servo_ping(uint8_t id);
bool servo_read_u8(uint8_t id, uint8_t reg, uint8_t *value);
bool servo_read_u16(uint8_t id, uint8_t reg, uint16_t *value);
bool servo_write_u8(uint8_t id, uint8_t reg, uint8_t value);
bool servo_write_u16(uint8_t id, uint8_t reg, uint16_t value);

/* Last error byte reported by the servo (0 = none).
 * Bits: 0 voltage, 1 sensor, 2 temperature, 3 current, 4 angle, 5 overload */
uint8_t servo_last_error(void);

#endif /* SERVO_H */
