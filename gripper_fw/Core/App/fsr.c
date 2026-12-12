/*
 * fsr.c - FSR ADC reading (see fsr.h).
 */
#include "fsr.h"
#include "board.h"
#include "config.h"

static uint16_t s_buf[FSR_ADC_BUF_LEN];
static bool s_running = false;

bool fsr_init(void)
{
    s_running = (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_buf, FSR_ADC_BUF_LEN) == HAL_OK);
    return s_running;
}

bool fsr_running(void)
{
    return s_running;
}

float fsr_ratio(void)
{
    uint32_t sum = 0;
    for (uint32_t i = 0; i < FSR_ADC_BUF_LEN; i++) {
        sum += s_buf[i];   /* DMA keeps writing; each 16-bit read is complete */
    }
    return ((float)sum / (float)FSR_ADC_BUF_LEN) / 4095.0f;
}
