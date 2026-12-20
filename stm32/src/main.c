#include <stdint.h>

#define REG32(address) (*(volatile uint32_t *)(address))
#define RCC_CR        REG32(0x40021000u)
#define RCC_CFGR      REG32(0x40021004u)
#define RCC_APB2ENR   REG32(0x40021018u)
#define GPIOC_CRH     REG32(0x40011004u)
#define GPIOC_BSRR    REG32(0x40011010u)
#define SYST_CSR      REG32(0xE000E010u)
#define SYST_RVR      REG32(0xE000E014u)
#define SYST_CVR      REG32(0xE000E018u)

/* Blue Pill onboard LED: PC13, active low. HSI: nominal 8 MHz. */
#define LED_PIN       (1u << 13)
#define LED_HALF_PERIOD_MS 100u
volatile uint32_t led_toggle_count;

static void delay_ms(uint32_t milliseconds)
{
    while (milliseconds--) {
        while ((SYST_CSR & (1u << 16)) == 0u) { }
    }
}

int main(void)
{
    RCC_CR |= 1u;
    while ((RCC_CR & (1u << 1)) == 0u) { }
    RCC_CFGR &= ~3u; /* SYSCLK = HSI. */
    while ((RCC_CFGR & (3u << 2)) != 0u) { }
    RCC_CFGR &= ~((15u << 4) | (7u << 8) | (7u << 11));

    RCC_APB2ENR |= (1u << 4); /* GPIOC clock. */
    (void)RCC_APB2ENR;
    GPIOC_BSRR = LED_PIN; /* Off before enabling output. */
    /* PC13: general-purpose push-pull output, 2 MHz. */
    GPIOC_CRH = (GPIOC_CRH & ~(15u << 20)) | (2u << 20);

    SYST_RVR = 8000u - 1u;
    SYST_CVR = 0u;
    SYST_CSR = 5u; /* HCLK source, enabled, no interrupt. */

    for (;;) {
        GPIOC_BSRR = LED_PIN << 16; /* On for 100 ms. */
        ++led_toggle_count;
        delay_ms(LED_HALF_PERIOD_MS);
        GPIOC_BSRR = LED_PIN;       /* Off for 100 ms. */
        ++led_toggle_count;
        delay_ms(LED_HALF_PERIOD_MS);
    }
}
