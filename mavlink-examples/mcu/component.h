/* component.h: a MAVLink rangefinder component for a microcontroller. */
#ifndef COMPONENT_H
#define COMPONENT_H

#include <stdint.h>

typedef struct {
    uint32_t rx_bytes;        /* bytes read from the UART */
    uint32_t rx_ok;           /* frames with a good checksum */
    uint32_t rx_bad_crc;      /* frames of a known message with a bad checksum: line noise */
    uint32_t rx_unknown;      /* frames of a message our headers do not know: not an error */
    uint32_t last_unknown_id; /* message ID of the latest unknown frame */
    uint32_t tx_bytes;        /* bytes handed to the UART */
    uint32_t tx_dropped;      /* whole messages skipped because the UART buffer was full */
} comp_stats_t;

void app_setup(void);
void app_loop(void);   /* call as often as possible; never blocks */

extern comp_stats_t comp_stats;

#endif
