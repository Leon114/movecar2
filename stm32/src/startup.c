#include <stdint.h>

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
extern int main(void);
void Reset_Handler(void);
void Default_Handler(void);

/* 16 Cortex-M3 vectors plus 43 STM32F103 medium-density IRQs. */
__attribute__((section(".isr_vector"), used))
const uintptr_t vector_table[59] = {
    [0] = (uintptr_t)&_estack,
    [1] = (uintptr_t)Reset_Handler,
    [2 ... 58] = (uintptr_t)Default_Handler
};

void Reset_Handler(void)
{
    uint32_t *source = &_sidata;
    for (uint32_t *dest = &_sdata; dest < &_edata;) {
        *dest++ = *source++;
    }
    for (uint32_t *dest = &_sbss; dest < &_ebss;) {
        *dest++ = 0u;
    }
    *(volatile uint32_t *)0xE000ED08u = 0x08000000u; /* VTOR */
    (void)main();
    for (;;) { }
}

void Default_Handler(void)
{
    for (;;) { }
}
