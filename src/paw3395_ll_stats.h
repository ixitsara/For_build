/* Sensor numbers for the link debug log (CONFIG_PAW3395_LL_SENSOR_STATS). */
#pragma once

#include <stdint.h>

struct paw3395_ll_stats {
    uint32_t reads;        /* burst reads */
    uint32_t motion_reads; /* reads with dx or dy != 0 */
    uint32_t max_interval_us; /* longest time between two reads while moving */
    uint32_t max_read_us;  /* slowest burst read (incl. waiting for the bus) */
    uint32_t squal_sum, squal_n, squal_min; /* surface quality on motion reads */
    uint32_t lift_reads;   /* reads with the lift bit set */
    uint32_t errors;       /* failed burst reads */
};

/* Copy and clear the counters (call about once a second). */
void paw3395_ll_take_stats(struct paw3395_ll_stats *out);
