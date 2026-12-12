/*
 * fsr.h - reads the FSR circuit on PA1 (ADC1 channel 1).
 *
 * The ADC runs continuously and DMA copies every result into a circular
 * buffer. A reading is the average of the whole buffer, which smooths out
 * electrical noise (Section IV-B: "sampled continuously and averaged").
 */
#ifndef FSR_H
#define FSR_H

#include <stdbool.h>

bool  fsr_init(void);
bool  fsr_running(void);
/* Average ADC value divided by 4095, from 0.0 to 1.0. */
float fsr_ratio(void);

#endif /* FSR_H */
