#include "stm32f10x.h"
#include "Timebase.h"
static volatile uint32_t milliseconds;
void Timebase_Init(void)
{
    milliseconds = 0;
    SystemCoreClockUpdate();
    SysTick_Config(SystemCoreClock / 1000U);
    /* Priority group 2: preemption 2, subpriority 0; USART2 preemption 1. */
    NVIC_SetPriority(SysTick_IRQn, 8U);
}
uint32_t Timebase_Millis(void) { return milliseconds; }
void Timebase_TickISR(void) { ++milliseconds; }
