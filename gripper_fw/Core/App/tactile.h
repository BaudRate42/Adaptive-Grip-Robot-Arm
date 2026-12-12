/*
 * tactile.h - DFRobot tactile array (SEN0704) on UART4, Modbus RTU,
 * 115200 baud, through the 3.3 V / 5 V level converter (Section IV-C).
 *
 * tactile_poll() requests a new frame every 20 ms (50 Hz) and never waits;
 * the reply is collected by DMA in the background.
 */
#ifndef TACTILE_H
#define TACTILE_H

#include <stdbool.h>
#include <stdint.h>
#include "config.h"

/* Checks the model register, sets 50 Hz scanning and the sensor threshold.
 * Returns false if the array does not answer.                             */
bool tactile_init(uint16_t threshold);
bool tactile_present(void);

/* Writes the sensor's own threshold register (only call when idle). */
bool tactile_set_threshold(uint16_t threshold);

void tactile_poll(uint32_t now_ms);

/* Latest good frame: TACTILE_POINTS values in register order. */
const uint16_t *tactile_frame(void);
uint32_t tactile_seq(void);          /* counts up with every good frame   */
uint32_t tactile_last_ok_ms(void);   /* when the last good frame arrived  */
uint32_t tactile_errors(void);       /* failed or garbled replies so far  */

/* Called from HAL_UARTEx_RxEventCallback / HAL_UART_ErrorCallback in app.c */
void tactile_rx_event(uint16_t size);
void tactile_rx_error(void);

#endif /* TACTILE_H */
