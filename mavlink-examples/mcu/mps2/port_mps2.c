/* port_mps2.c: port.h on a Cortex-M3 (Arm MPS2 AN385 board, which QEMU emulates).
 *
 * This is the part you rewrite for your own MCU. Everything a real board needs is here:
 *   - UART0 = the MAVLink link to the flight controller, 57600 8N1
 *     RX interrupt -> ring buffer, TX ring buffer drained by the TX interrupt
 *   - SysTick = 1 ms clock
 *   - UART1 = debug text (polled), never mixed into the MAVLink stream
 * No vendor HAL: registers are written directly so you can see what each step does.
 */
#include <stdint.h>

#include "port.h"

void app_setup(void);
void app_loop(void);

#define SYSCLK_HZ 25000000u              /* MPS2 FPGA clock */
#define BAUD      57600u

/* CMSDK APB UART registers */
typedef struct {
    volatile uint32_t DATA, STATE, CTRL, INTSTATUS, BAUDDIV;
} cmsdk_uart_t;
#define UART0 ((cmsdk_uart_t *)0x40004000u)
#define UART1 ((cmsdk_uart_t *)0x40005000u)
#define STATE_TXFULL  (1u << 0)
#define STATE_RXFULL  (1u << 1)
#define CTRL_TXEN     (1u << 0)
#define CTRL_RXEN     (1u << 1)
#define CTRL_TXINTEN  (1u << 2)
#define CTRL_RXINTEN  (1u << 3)
#define INT_TX        (1u << 0)
#define INT_RX        (1u << 1)

#define SYST_CSR   (*(volatile uint32_t *)0xE000E010u)
#define SYST_RVR   (*(volatile uint32_t *)0xE000E014u)
#define NVIC_ISER0 (*(volatile uint32_t *)0xE000E100u)
#define UART0RX_IRQn 0                    /* AN385: UART0 RX = IRQ 0, TX = IRQ 1 */
#define UART0TX_IRQn 1

/* Ring buffers: power-of-two sizes so the index wraps with a mask.
 * One side writes head, the other writes tail, so no lock is needed for a
 * single producer and a single consumer. */
#define RX_SIZE 512u                      /* ~90 ms of a full 57600 baud stream */
#define TX_SIZE 512u
static volatile uint8_t rx_buf[RX_SIZE], tx_buf[TX_SIZE];
static volatile uint32_t rx_head, rx_tail, tx_head, tx_tail;
static volatile uint32_t rx_overflows;
static volatile uint32_t ticks_ms;

void SysTick_Handler(void) { ticks_ms++; }

void UART0RX_Handler(void)                /* one byte arrived */
{
    UART0->INTSTATUS = INT_RX;            /* write 1 to clear */
    while (UART0->STATE & STATE_RXFULL) {
        uint8_t c = (uint8_t)UART0->DATA;
        if (rx_head - rx_tail < RX_SIZE) {
            rx_buf[rx_head & (RX_SIZE - 1)] = c;
            rx_head++;
        } else {
            rx_overflows++;               /* main loop too slow: the parser will see a bad frame */
        }
    }
}

void UART0TX_Handler(void)                /* previous byte left the shift register */
{
    UART0->INTSTATUS = INT_TX;
    if (tx_tail != tx_head && !(UART0->STATE & STATE_TXFULL)) {
        UART0->DATA = tx_buf[tx_tail & (TX_SIZE - 1)];
        tx_tail++;
    }
}

uint32_t port_millis(void) { return ticks_ms; }

int port_read(uint8_t *buf, int max)
{
    int n = 0;
    while (n < max && rx_tail != rx_head) {
        buf[n++] = rx_buf[rx_tail & (RX_SIZE - 1)];
        rx_tail++;
    }
    return n;
}

int port_tx_free(void) { return (int)(TX_SIZE - (tx_head - tx_tail)); }

int port_write(const uint8_t *buf, int len)
{
    int n = 0;
    while (n < len && tx_head - tx_tail < TX_SIZE) {
        tx_buf[tx_head & (TX_SIZE - 1)] = buf[n++];
        tx_head++;
    }
    /* If the transmitter is idle no TX interrupt will come, so start it here.
     * Interrupts are masked briefly so the ISR can't take the same byte. */
    __asm volatile("cpsid i" ::: "memory");
    if (tx_tail != tx_head && !(UART0->STATE & STATE_TXFULL)) {
        UART0->DATA = tx_buf[tx_tail & (TX_SIZE - 1)];
        tx_tail++;
    }
    __asm volatile("cpsie i" ::: "memory");
    return n;
}

void port_log(const char *text)           /* polled: slow, but only for debug */
{
    char stamp[16];
    uint32_t t = ticks_ms, i = sizeof stamp - 1;
    stamp[i] = 0;
    stamp[--i] = ' ';
    do { stamp[--i] = (char)('0' + t % 10); t /= 10; } while (t && i);
    for (const char *p = &stamp[i]; *p; p++) { while (UART1->STATE & STATE_TXFULL) {} UART1->DATA = (uint8_t)*p; }
    for (const char *p = text; *p; p++) { while (UART1->STATE & STATE_TXFULL) {} UART1->DATA = (uint8_t)*p; }
    while (UART1->STATE & STATE_TXFULL) {} UART1->DATA = '\r';
    while (UART1->STATE & STATE_TXFULL) {} UART1->DATA = '\n';
}

int main(void)
{
    UART1->BAUDDIV = SYSCLK_HZ / 115200u;
    UART1->CTRL = CTRL_TXEN;

    UART0->BAUDDIV = SYSCLK_HZ / BAUD;
    UART0->CTRL = CTRL_TXEN | CTRL_RXEN | CTRL_TXINTEN | CTRL_RXINTEN;
    NVIC_ISER0 = (1u << UART0RX_IRQn) | (1u << UART0TX_IRQn);

    SYST_RVR = SYSCLK_HZ / 1000u - 1u;   /* 1 ms */
    SYST_CSR = 7u;                        /* processor clock, interrupt, enable */

    app_setup();
    uint32_t reported = 0;
    for (;;) {
        app_loop();
        if (rx_overflows != reported) {
            reported = rx_overflows;
            port_log("RX ring buffer overflow");
        }
        __asm volatile("wfi");            /* sleep until the next interrupt (1 ms tick at the latest) */
    }
}
