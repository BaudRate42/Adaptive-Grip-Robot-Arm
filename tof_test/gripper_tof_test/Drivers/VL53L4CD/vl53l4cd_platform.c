/*
 * vl53l4cd_platform.c - I2C1 implementation of platform.h for ST's
 * VL53L4CD driver. Registers use 16-bit addresses and multi-byte values
 * are sent high byte first.
 */
#include "platform.h"
#include "main.h"

extern I2C_HandleTypeDef hi2c1;

#define I2C_TIMEOUT_MS 10u

static uint8_t rd(Dev_t dev, uint16_t reg, uint8_t *buf, uint16_t n)
{
    return (HAL_I2C_Mem_Read(&hi2c1, dev, reg, I2C_MEMADD_SIZE_16BIT, buf, n, I2C_TIMEOUT_MS) == HAL_OK) ? 0u : 255u;
}

static uint8_t wr(Dev_t dev, uint16_t reg, uint8_t *buf, uint16_t n)
{
    return (HAL_I2C_Mem_Write(&hi2c1, dev, reg, I2C_MEMADD_SIZE_16BIT, buf, n, I2C_TIMEOUT_MS) == HAL_OK) ? 0u : 255u;
}

uint8_t VL53L4CD_RdByte(Dev_t dev, uint16_t RegisterAdress, uint8_t *p_value)
{
    return rd(dev, RegisterAdress, p_value, 1);
}

uint8_t VL53L4CD_WrByte(Dev_t dev, uint16_t RegisterAdress, uint8_t value)
{
    return wr(dev, RegisterAdress, &value, 1);
}

uint8_t VL53L4CD_RdWord(Dev_t dev, uint16_t RegisterAdress, uint16_t *p_value)
{
    uint8_t b[2];
    uint8_t st = rd(dev, RegisterAdress, b, 2);
    *p_value = (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
    return st;
}

uint8_t VL53L4CD_WrWord(Dev_t dev, uint16_t RegisterAdress, uint16_t value)
{
    uint8_t b[2] = {(uint8_t)(value >> 8), (uint8_t)(value & 0xFFu)};
    return wr(dev, RegisterAdress, b, 2);
}

uint8_t VL53L4CD_RdDWord(Dev_t dev, uint16_t RegisterAdress, uint32_t *p_value)
{
    uint8_t b[4];
    uint8_t st = rd(dev, RegisterAdress, b, 4);
    *p_value = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
    return st;
}

uint8_t VL53L4CD_WrDWord(Dev_t dev, uint16_t RegisterAdress, uint32_t value)
{
    uint8_t b[4] = {(uint8_t)(value >> 24), (uint8_t)(value >> 16),
                    (uint8_t)(value >> 8), (uint8_t)(value & 0xFFu)};
    return wr(dev, RegisterAdress, b, 4);
}

uint8_t VL53L4CD_WaitMs(Dev_t dev, uint32_t TimeMs)
{
    (void)dev;
    HAL_Delay(TimeMs);
    return 0;
}
