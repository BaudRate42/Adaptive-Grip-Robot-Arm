/*
 * tof.c - VL53L4CD wrapper (see tof.h). Uses ST's driver in
 * firmware/Drivers/VL53L4CD.
 */
#include "tof.h"
#include "board.h"
#include "config.h"
#include "vl53l4cd_api.h"

static tof_sample_t s_sample;
static bool s_present = false;
static uint32_t s_last_poll = 0;
static uint32_t s_budget_ms = 0;
static uint32_t s_errors = 0;

bool tof_init(uint32_t budget_ms)
{
    uint16_t id = 0;

    /* hardware reset: hold XSHUT low, then release */
    HAL_GPIO_WritePin(TOF_XSHUT_PORT, TOF_XSHUT_PIN, GPIO_PIN_RESET);
    HAL_Delay(5);
    HAL_GPIO_WritePin(TOF_XSHUT_PORT, TOF_XSHUT_PIN, GPIO_PIN_SET);
    HAL_Delay(5);

    s_present = false;
    if (VL53L4CD_GetSensorId(TOF_I2C_ADDR, &id) != VL53L4CD_ERROR_NONE || id != TOF_SENSOR_ID) {
        s_errors++;
        return false;
    }
    if (VL53L4CD_SensorInit(TOF_I2C_ADDR) != VL53L4CD_ERROR_NONE) {
        s_errors++;
        return false;
    }
    s_present = tof_set_budget(budget_ms);
    return s_present;
}

bool tof_present(void)
{
    return s_present;
}

bool tof_set_budget(uint32_t budget_ms)
{
    (void)VL53L4CD_StopRanging(TOF_I2C_ADDR);
    /* inter-measurement 0 = start the next reading right away */
    if (VL53L4CD_SetRangeTiming(TOF_I2C_ADDR, budget_ms, 0) != VL53L4CD_ERROR_NONE) {
        s_errors++;
        return false;
    }
    if (VL53L4CD_StartRanging(TOF_I2C_ADDR) != VL53L4CD_ERROR_NONE) {
        s_errors++;
        return false;
    }
    s_budget_ms = budget_ms;
    return true;
}

uint32_t tof_budget(void)
{
    return s_budget_ms;
}

uint32_t tof_i2c_errors(void)
{
    return s_errors;
}

void tof_poll(uint32_t now_ms)
{
    if (!s_present || now_ms == s_last_poll) {
        return;                         /* at most one check per millisecond */
    }
    s_last_poll = now_ms;

    uint8_t ready = 0;
    if (VL53L4CD_CheckForDataReady(TOF_I2C_ADDR, &ready) != VL53L4CD_ERROR_NONE) {
        s_errors++;
        return;
    }
    if (!ready) {
        return;
    }
    VL53L4CD_ResultsData_t r;
    if (VL53L4CD_GetResult(TOF_I2C_ADDR, &r) != VL53L4CD_ERROR_NONE) {
        s_errors++;
        return;
    }
    if (VL53L4CD_ClearInterrupt(TOF_I2C_ADDR) != VL53L4CD_ERROR_NONE) {
        s_errors++;
    }

    s_sample.mm = r.distance_mm;
    s_sample.status = r.range_status;
    s_sample.signal_kcps = r.signal_rate_kcps;
    s_sample.ambient_kcps = r.ambient_rate_kcps;
    s_sample.sigma_mm = r.sigma_mm;
    s_sample.t_ms = now_ms;
    s_sample.seq++;
    if (r.range_status == 0) {
        s_sample.t_valid_ms = now_ms;
        s_sample.ever_valid = true;
    }
}

const tof_sample_t *tof_latest(void)
{
    return &s_sample;
}
