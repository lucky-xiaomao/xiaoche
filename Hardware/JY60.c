#include "BoardConfig.h"
#include "JY60.h"
#include "Timebase.h"
#define RX_CAPACITY 256U
typedef struct { uint32_t received_ms; uint8_t byte; } RxItem;
static volatile RxItem queue[RX_CAPACITY];
static volatile uint16_t head, tail;
static volatile uint8_t queue_fault;
static volatile JY60_RxStats stats;
static JY60_Parser parser;
void JY60_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef uart;
    NVIC_InitTypeDef nvic;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    USART_DeInit(USART2);
    head = tail = 0;
    queue_fault = 0;
    stats.received_bytes = stats.uart_errors = stats.queue_overflows = 0;
    JY60_ParserInit(&parser);
    gpio.GPIO_Pin = BOARD_JY60_TX_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(BOARD_JY60_PORT, &gpio);
    gpio.GPIO_Pin = BOARD_JY60_RX_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(BOARD_JY60_PORT, &gpio);
    USART_StructInit(&uart);
    uart.USART_BaudRate = BOARD_JY60_BAUD;
    uart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &uart); /* 9600, 8 data, no parity, 1 stop. */
    nvic.NVIC_IRQChannel = USART2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    USART_ITConfig(USART2, USART_IT_ERR, ENABLE);
    USART_Cmd(USART2, ENABLE);
}
void JY60_RxISR(void)
{
    uint32_t status = USART2->SR;
    uint16_t next;
    uint8_t byte;
    if (!(status & (USART_SR_RXNE | USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE))) return;
    byte = (uint8_t)USART2->DR; /* SR then DR clears RXNE and error flags. */
    if (status & USART_SR_RXNE) ++stats.received_bytes;
    if (status & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
        ++stats.uart_errors;
        queue_fault = 1;
        return;
    }
    next = (uint16_t)((head + 1U) % RX_CAPACITY);
    if (next == tail) {
        ++stats.queue_overflows;
        queue_fault = 1;
        return;
    }
    queue[head].byte = byte;
    queue[head].received_ms = Timebase_Millis();
    head = next;
}
void JY60_Process(void)
{
    uint32_t mask;
    uint8_t fault, available;
    RxItem item;
    /* Bound processing even if an unexpected producer continuously fills the ring. */
    uint16_t budget = RX_CAPACITY;
    while (budget-- != 0U) {
        mask = __get_PRIMASK();
        __disable_irq();
        fault = queue_fault;
        if (fault) {
            tail = head;
            queue_fault = 0;
        }
        available = (tail != head);
        if (available) {
            item.byte = queue[tail].byte;
            item.received_ms = queue[tail].received_ms;
            tail = (uint16_t)((tail + 1U) % RX_CAPACITY);
        }
        __set_PRIMASK(mask);
        if (fault) JY60_ParserInvalidate(&parser);
        if (!available) break;
        JY60_ParserFeed(&parser, item.byte, item.received_ms);
    }
}
void JY60_GetData(JY60_Data *out) { if (out != 0) *out = parser.data; }
void JY60_GetRxStats(JY60_RxStats *out)
{
    uint32_t mask;
    if (out == 0) return;
    mask = __get_PRIMASK();
    __disable_irq();
    *out = stats;
    __set_PRIMASK(mask);
}
uint8_t JY60_AngleOnline(void)
{
    return JY60_ParserFresh(&parser, JY60_ANGLE_VALID,
                            Timebase_Millis(), BOARD_JY60_TIMEOUT_MS);
}
