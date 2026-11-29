#include "stm32f10x.h"
#include "Delay.h"
#define DELAY_DWT_CTRL   (*(volatile uint32_t *)0xE0001000UL)
#define DELAY_DWT_CYCCNT (*(volatile uint32_t *)0xE0001004UL)
/* DWT delays never reconfigure the 1 ms SysTick timebase. */
void Delay_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DELAY_DWT_CYCCNT = 0U;
    DELAY_DWT_CTRL |= 1U;
}
void Delay_us(uint32_t us)
{
    uint32_t start, chunk, cycles;
    while (us != 0U) {
        chunk = (us > 1000U) ? 1000U : us;
        cycles = (SystemCoreClock / 1000000U) * chunk;
        start = DELAY_DWT_CYCCNT;
        while ((uint32_t)(DELAY_DWT_CYCCNT - start) < cycles) { }
        us -= chunk;
    }
}
void Delay_ms(uint32_t ms) { while (ms-- != 0U) Delay_us(1000U); }
void Delay_s(uint32_t seconds) { while (seconds-- != 0U) Delay_ms(1000U); }
