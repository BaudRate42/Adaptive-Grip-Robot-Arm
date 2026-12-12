/*
 * config.h - compile-time settings for the ToF test firmware.
 *
 * The ToF and USB link values are the same as in the full gripper
 * firmware's config.h, so tof.c and link.c are shared unchanged.
 */
#ifndef CONFIG_H
#define CONFIG_H

#define FW_VERSION "tof-test-1.0.0"

/* ----------------------------------------------------------------- ToF --- */
#define TOF_I2C_ADDR            0x52u /* 8-bit address (7-bit 0x29)          */
#define TOF_SENSOR_ID           0xEBAAu
#define TOF_DEFAULT_BUDGET_MS   10u   /* 10 ms = 100 readings/s (Section II-D) */
#define TOF_BUDGET_MIN_MS       10u   /* ST driver limits                    */
#define TOF_BUDGET_MAX_MS       200u
#define TOF_STATS_MAX           20000u /* most readings one STATS can take   */

/* ------------------------------------------------------------ USB link --- */
#define LINK_RX_RING_SIZE       512u
#define LINK_TX_RING_SIZE       2048u
#define LINK_LINE_MAX           160u

#endif /* CONFIG_H */
