/*
 * platform.h - I2C functions that ST's VL53L4CD driver calls.
 *
 * Written for this project (not part of ST's package). ST's driver files in
 * this folder (vl53l4cd_api.c/.h, vl53l4cd_calibration.c/.h) are used
 * unchanged and include this header. The implementations are in
 * vl53l4cd_platform.c and use I2C1 on the STM32F407G-DISC1.
 *
 * Dev_t is the sensor's 8-bit I2C address (0x52 by default).
 */
#ifndef _PLATFORM_H_
#define _PLATFORM_H_

#include <stdint.h>
#include <string.h>

typedef uint16_t Dev_t;

uint8_t VL53L4CD_RdByte(Dev_t dev, uint16_t RegisterAdress, uint8_t *p_value);
uint8_t VL53L4CD_WrByte(Dev_t dev, uint16_t RegisterAdress, uint8_t value);
uint8_t VL53L4CD_RdWord(Dev_t dev, uint16_t RegisterAdress, uint16_t *p_value);
uint8_t VL53L4CD_WrWord(Dev_t dev, uint16_t RegisterAdress, uint16_t value);
uint8_t VL53L4CD_RdDWord(Dev_t dev, uint16_t RegisterAdress, uint32_t *p_value);
uint8_t VL53L4CD_WrDWord(Dev_t dev, uint16_t RegisterAdress, uint32_t value);
uint8_t VL53L4CD_WaitMs(Dev_t dev, uint32_t TimeMs);

#endif /* _PLATFORM_H_ */
