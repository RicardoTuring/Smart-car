#include "debug_uart.h"
#include "stm32f4xx.h"

#define RX_SIZE 256U
#define TX_SIZE 2048U
static uint8_t rx[RX_SIZE], tx[TX_SIZE];
static volatile uint32_t rx_head, rx_tail, tx_head, tx_tail, rx_errors;

void DebugUart_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef uart;
    rx_head = rx_tail = tx_head = tx_tail = rx_errors = 0U;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);
    USART_StructInit(&uart);
    uart.USART_BaudRate = 115200U;
    uart.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &uart);
    /* CMSIS priority works with the reset PRIGROUP as well. */
    NVIC_ClearPendingIRQ(USART1_IRQn);
    NVIC_SetPriority(USART1_IRQn, 3U);
    NVIC_EnableIRQ(USART1_IRQn);
    USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

void DebugUart_WriteStartup(const char *text)
{
    /* Only before any queued TX; does not depend on USART interrupts. */
    while (text && *text)
    {
        uint32_t guard = 1000000U;
        while (!(USART1->SR & USART_SR_TXE) && --guard) { }
        if (!guard) { return; }
        USART1->DR = (uint8_t)*text++;
    }
}

int DebugUart_Read(uint8_t *byte)
{
    uint32_t tail = rx_tail;
    if (!byte || tail == rx_head) { return 0; }
    *byte = rx[tail];
    __DMB(); rx_tail = (tail + 1U) % RX_SIZE;
    return 1;
}

int DebugUart_Write(const char *data, uint32_t length)
{
    uint32_t head = tx_head, i;
    uint32_t free_bytes = (tx_tail + TX_SIZE - head - 1U) % TX_SIZE;
    if (!data || length > free_bytes) { return 0; }
    for (i = 0U; i < length; i++)
    {
        tx[head] = (uint8_t)data[i]; head = (head + 1U) % TX_SIZE;
    }
    __DMB(); tx_head = head;
    if (length) { USART_ITConfig(USART1, USART_IT_TXE, ENABLE); }
    return 1;
}

int DebugUart_WriteByteBlocking(uint8_t byte)
{
    uint32_t guard = 0U;
    while (!DebugUart_Write((const char *)&byte, 1U))
    {
        if (++guard == 1000000U) { return 0; }
    }
    return 1;
}

void DebugUart_DiscardRx(void)
{
    rx_tail = rx_head;
}

uint32_t DebugUart_RxErrors(void) { return rx_errors; }

void USART1_IRQHandler(void)
{
    uint32_t status = USART1->SR;
    if (status & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))
    {
        uint8_t value = (uint8_t)USART1->DR; /* SR then DR clears RX/error flags. */
        if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) { rx_errors++; }
        if (status & USART_SR_RXNE)
        {
            uint32_t next = (rx_head + 1U) % RX_SIZE;
            if (next != rx_tail) { rx[rx_head] = value; __DMB(); rx_head = next; }
            else { rx_errors++; }
        }
    }
    if ((status & USART_SR_TXE) && (USART1->CR1 & USART_CR1_TXEIE))
    {
        if (tx_tail != tx_head)
        {
            USART1->DR = tx[tx_tail];
            tx_tail = (tx_tail + 1U) % TX_SIZE;
        }
        else { USART_ITConfig(USART1, USART_IT_TXE, DISABLE); }
    }
}
