#include "io.h"
#include <string.h>

Port camera, debug;

static void open_port(Port *p, USART_TypeDef *u, uint16_t tx, uint16_t rx, IRQn_Type irq)
{
    pin(GPIOA,tx,GPIO_MODE_AF_PP,GPIO_NOPULL);
    pin(GPIOA,rx,GPIO_MODE_INPUT,GPIO_PULLUP);
    p->uart.Instance = u;
    p->uart.Init = (UART_InitTypeDef){
        .BaudRate=BAUD, .WordLength=UART_WORDLENGTH_8B,
        .StopBits=UART_STOPBITS_1, .Parity=UART_PARITY_NONE,
        .Mode=UART_MODE_TX_RX, .HwFlowCtl=UART_HWCONTROL_NONE,
        .OverSampling=UART_OVERSAMPLING_16
    };
    require_ok(HAL_UART_Init(&p->uart));
    __HAL_UART_CLEAR_OREFLAG(&p->uart);
    __HAL_UART_ENABLE_IT(&p->uart,UART_IT_RXNE);
    __HAL_UART_ENABLE_IT(&p->uart,UART_IT_ERR);
    HAL_NVIC_SetPriority(irq,2,0);
    HAL_NVIC_EnableIRQ(irq);
}

void uart_init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();
    open_port(&camera,USART2,VISION_TX,VISION_RX,USART2_IRQn);
    if (PRODUCT) {
        __HAL_RCC_USART1_CLK_ENABLE();
        open_port(&debug,USART1,DEBUG_TX,DEBUG_RX,USART1_IRQn);
    }
}

/* HAL 初始化串口，收发由同一组寄存器中断负责，避免两个接收者争读 DR。 */
static void service(Port *p)
{
    USART_TypeDef *u = p->uart.Instance;
    uint32_t sr = u->SR;
    const uint32_t error = USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE;
    if (sr & (USART_SR_RXNE|error)) {
        uint8_t x = (uint8_t)u->DR; /* F1 清错顺序 SR -> DR */
        uint8_t h = p->head, next = (uint8_t)(h+1);
        if (sr & error) ++p->errors;
        else if (next == p->tail) ++p->overflow;
        else {
            p->data[h] = x;
            p->times[h] = HAL_GetTick();
            /* 先写好字节和时间，再用内存屏障确保主循环看到 head 时数据已就绪。 */
            __DMB();
            p->head = next;
        }
    }
    /* TXE 表示可向数据寄存器写下一个字节。最后一个写入后关闭 TXE 中断。 */
    if ((sr & USART_SR_TXE) && (u->CR1 & USART_CR1_TXEIE)) {
        u->DR = p->tx[p->sent++];
        if (p->sent == p->length) {
            __HAL_UART_DISABLE_IT(&p->uart,UART_IT_TXE);
            p->length = 0;
        }
    }
}
void USART1_IRQHandler(void) { service(&debug); }
void USART2_IRQHandler(void) { service(&camera); }

/* 与中断的写入顺序配对。读完数据和时间后，才能通过 tail 归还该槽位。 */
bool pop(Port *p, uint8_t *byte, uint32_t *when)
{
    uint8_t t = p->tail;
    if (t == p->head) return false;
    __DMB();
    *byte = p->data[t];
    *when = p->times[t];
    __DMB();
    p->tail = (uint8_t)(t+1);
    return true;
}

void discard(Port *p) { p->tail = p->head; }

/* 复制到端口自己的缓冲，调用者可以立即复用原数组。忙时记一次跳过，
 * 避免等待整行日志发完而拖慢下一次控制计算。 */
void transmit(Port *p, const void *data, size_t n)
{
    if (p->length || !n || n > sizeof p->tx) {
        ++p->skipped;
        return;
    }
    memcpy(p->tx,data,n);
    p->sent = 0;
    p->length = (uint16_t)n;
    __DMB();
    __HAL_UART_ENABLE_IT(&p->uart,UART_IT_TXE);
}
