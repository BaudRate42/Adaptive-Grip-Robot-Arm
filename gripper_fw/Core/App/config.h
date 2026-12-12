/*
 * config.h - compile-time settings for the gripper firmware.
 *
 * Settings that need tuning during testing (force targets, thresholds, jaw
 * positions) are NOT here. They live in cfg.c and can be changed at runtime
 * with "SET name value" commands, which the laptop sends automatically from
 * laptop/config.yaml every time it connects. That way tuning never requires
 * reflashing the board.
 */
#ifndef CONFIG_H
#define CONFIG_H

#define FW_VERSION "1.0.0"

/* ---------------------------------------------------------------- timing */
#define CTRL_PERIOD_MS          20u   /* control loop: 50 times per second   */

/* ------------------------------------------------------- tactile array --- */
/* Report Sections II-C and IV-C use the 6 x 6 SEN0704. If the team uses the
 * 4 x 8 SEN0705 instead, set TACTILE_SEN0705 to 1. Nothing else changes.     */
#define TACTILE_SEN0705         1

#if TACTILE_SEN0705
#define TACTILE_ROWS            4
#define TACTILE_COLS            8
#define TACTILE_MODEL_ID        0     /* value of the model register        */
#else
#define TACTILE_ROWS            6
#define TACTILE_COLS            6
#define TACTILE_MODEL_ID        1
#endif
#define TACTILE_POINTS          (TACTILE_ROWS * TACTILE_COLS)
#define TACTILE_PITCH_MM        2.5f  /* spacing between sensing points      */
#define TACTILE_ADDR            1u    /* Modbus device address (default 1)   */
#define TACTILE_BAUD            115200u

/* How the array is mounted on the fixed jaw. "u" runs along the finger
 * (vertical during a top-down grasp) and "v" runs across it. Check these
 * during bring-up by pressing near one end of the pad and watching u and v
 * in the telemetry.                                                         */
#define TACTILE_U_ALONG_ROWS    1     /* 1: u follows the row index          */
#define TACTILE_FLIP_U          0
#define TACTILE_FLIP_V          0

/* --------------------------------------------------------------- servo --- */
#define GRIP_SERVO_ID           6u    /* SO-100 gripper motor ID             */
#define SERVO_REPLY_TIMEOUT_MS  5u
#define SERVO_MOVE_SPEED        1500  /* steps/s used when opening the jaw   */
#define SERVO_MOVE_ACC          50    /* acceleration register value         */

/* ----------------------------------------------------------------- ToF --- */
#define TOF_I2C_ADDR            0x52u /* 8-bit address (7-bit 0x29)          */
#define TOF_SENSOR_ID           0xEBAAu

/* --------------------------------------------------------------- FSR ----- */
#define FSR_ADC_BUF_LEN         512u  /* samples averaged for each reading   */
#define FSR_CAL_MAX_POINTS      12

/* ------------------------------------------------------------ USB link --- */
#define LINK_RX_RING_SIZE       512u
#define LINK_TX_RING_SIZE       2048u
#define LINK_LINE_MAX           160u

#endif /* CONFIG_H */
