// esp_link.c
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// USART1 (PB6 TX, PB7 RX) <-> ESP32-CAM. See esp_link.h.

#include "esp_link.h"
#include "STM32L432KC.h"

volatile uint32_t espGoodLines  = 0;
volatile uint32_t espBadLines   = 0;
volatile uint32_t espRxOverruns = 0;

// ---------------- receive ring buffer (filled by the interrupt) ----------------
#define RX_BUF_SIZE 256                    // power of 2; 20 lines/s * ~20 B = 400 B/s
static volatile uint8_t  rxBuf[RX_BUF_SIZE];
static volatile uint16_t rxHead = 0;       // written by the interrupt
static volatile uint16_t rxTail = 0;       // read by espLinkPoll()

static EspLineBuf_t lineBuf;

void USART1_IRQHandler(void) {
    uint32_t isr = USART1->ISR;

    if (isr & USART_ISR_RXNE) {            // a byte arrived (reading RDR clears RXNE)
        uint8_t  b    = (uint8_t) USART1->RDR;
        uint16_t next = (uint16_t)((rxHead + 1) & (RX_BUF_SIZE - 1));
        if (next != rxTail) {
            rxBuf[rxHead] = b;
            rxHead = next;
        } else {
            espRxOverruns++;               // main loop too slow: drop the byte
        }
    }
    // Errors would keep the interrupt firing if not cleared. A lost or bad
    // byte only breaks one line, which then fails its checksum.
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        if (isr & USART_ISR_ORE) espRxOverruns++;
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    }
}

void initEspLink(void) {
    // Clocks: GPIOB, USART1 (kernel clock = HSI16 so BRR does not depend on the PLL)
    gpioEnable(GPIO_PORT_B);
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY));
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    RCC->CCIPR &= ~RCC_CCIPR_USART1SEL;
    RCC->CCIPR |= _VAL2FLD(RCC_CCIPR_USART1SEL, 0b10);    // 10 = HSI16

    // PB6 = USART1_TX, PB7 = USART1_RX, both alternate function 7
    pinMode(PB6, GPIO_ALT);
    pinMode(PB7, GPIO_ALT);
    GPIOB->AFR[0] &= ~(GPIO_AFRL_AFSEL6 | GPIO_AFRL_AFSEL7);
    GPIOB->AFR[0] |= _VAL2FLD(GPIO_AFRL_AFSEL6, 7) | _VAL2FLD(GPIO_AFRL_AFSEL7, 7);
    pinResistor(PB7, GPIO_PULL_UP);        // RX idles high even if the ESP32 is unplugged

    // 8N1, oversampling by 16: BRR = 16 MHz / 115200 = 139 (0.08 % error)
    USART1->CR1 = 0;                       // UE = 0 while configuring
    USART1->CR2 = 0;                       // 1 stop bit
    USART1->CR3 = 0;
    USART1->BRR = (uint16_t)((HSI_FREQ + ESP_BAUD / 2) / ESP_BAUD);
    USART1->CR1 = USART_CR1_RXNEIE | USART_CR1_TE | USART_CR1_RE;
    USART1->CR1 |= USART_CR1_UE;

    espLineInit(&lineBuf);

    NVIC_SetPriority(USART1_IRQn, 2);
    NVIC_EnableIRQ(USART1_IRQn);
    __enable_irq();
}

int espLinkPoll(EspCommand_t *cmd) {
    int got = 0;
    while (rxTail != rxHead) {
        char c = (char) rxBuf[rxTail];
        rxTail = (uint16_t)((rxTail + 1) & (RX_BUF_SIZE - 1));

        if (espLineFeed(&lineBuf, c)) {
            EspCommand_t tmp;
            if (espParseCommand(lineBuf.buf, &tmp)) {
                *cmd = tmp;                // keep the newest
                got  = 1;
                espGoodLines++;
            } else {
                espBadLines++;
            }
        }
    }
    return got;
}

static void sendByte(char c) {
    while (!(USART1->ISR & USART_ISR_TXE));
    USART1->TDR = (uint8_t) c;
}

void espLinkSendStatus(const EspStatus_t *st) {
    char line[96];
    int n = espFormatStatus(st, line, sizeof line);
    for (int i = 0; i < n; i++) sendByte(line[i]);
}

void espLinkSendWheels(const EspWheels_t *wh) {
    char line[128];
    int n = espFormatWheels(wh, line, sizeof line);
    for (int i = 0; i < n; i++) sendByte(line[i]);
}
