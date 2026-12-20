/* startup_mps2.c: what runs before main() on a Cortex-M3.
 * Vector table, copy .data from flash to RAM, zero .bss, call main().
 * Your MCU vendor ships an equivalent file; this one is kept minimal. */
#include <stdint.h>

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
int main(void);

void Reset_Handler(void)
{
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss;) *dst++ = 0;
    main();
    for (;;) {}
}

void Default_Handler(void) { for (;;) {} }   /* a fault ends here: easy to spot in a debugger */
void HardFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void) __attribute__((weak, alias("Default_Handler")));
void UART0RX_Handler(void) __attribute__((weak, alias("Default_Handler")));
void UART0TX_Handler(void) __attribute__((weak, alias("Default_Handler")));

__attribute__((section(".isr_vector"), used))
const void *const vectors[16 + 2] = {
    &_estack,            /* initial stack pointer */
    Reset_Handler,
    Default_Handler,     /* NMI */
    HardFault_Handler,
    Default_Handler, Default_Handler, Default_Handler, 0, 0, 0, 0,  /* MemManage, BusFault, UsageFault */
    Default_Handler,     /* SVCall */
    Default_Handler, 0,  /* DebugMon */
    Default_Handler,     /* PendSV */
    SysTick_Handler,
    UART0RX_Handler,     /* IRQ 0 */
    UART0TX_Handler,     /* IRQ 1 */
};
