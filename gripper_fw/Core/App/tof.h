/*
 * tof.h - VL53L4CD distance sensor on I2C1 (Section IV-D).
 *
 * The sensor measures continuously. tof_poll() is called from the main loop
 * and picks up each new reading as soon as it is ready.
 */
#ifndef TOF_H
#define TOF_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t mm;            /* last distance                               */
    uint8_t  status;        /* 0 = good reading (ST "range status")        */
    uint32_t t_ms;          /* when it arrived                             */
    uint32_t seq;           /* counts up with every reading                */
    uint32_t t_valid_ms;    /* when the last GOOD reading arrived          */
    bool     ever_valid;
} tof_sample_t;

/* Resets the sensor with XSHUT, checks its ID, and starts ranging.
 * budget_ms: 10 gives 100 readings per second (Section II-D).           */
bool tof_init(uint32_t budget_ms);
bool tof_present(void);
bool tof_set_budget(uint32_t budget_ms);
void tof_poll(uint32_t now_ms);
const tof_sample_t *tof_latest(void);

#endif /* TOF_H */
