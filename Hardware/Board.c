#include "Board.h"
#include "BoardConfig.h"
void Board_Init(void)
{
    SystemCoreClockUpdate();
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOA |
                          RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC, ENABLE);
    /* Release PA15 for buzzer and PB3/PB4 for gray; retain SWD PA13/PA14. */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
}
