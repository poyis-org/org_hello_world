/* port.h: the only things the MAVLink code needs from the board.
 *
 * Implement these four functions for your MCU (UART + millisecond timer) and
 * the rest of the code compiles unchanged. port_posix.c implements them on a
 * PC serial port (or a pseudo-terminal), mps2/port_mps2.c on an emulated
 * Cortex-M3 board.
 */
#ifndef PORT_H
#define PORT_H

#include <stdint.h>

uint32_t port_millis(void);                       /* ms since boot, wraps after ~49 days */
int      port_read(uint8_t *buf, int max);        /* bytes received so far, never blocks */
int      port_tx_free(void);                      /* bytes that port_write can take now   */
int      port_write(const uint8_t *buf, int len); /* queue bytes for sending              */
void     port_log(const char *text);              /* debug text, not on the MAVLink UART  */

#endif
