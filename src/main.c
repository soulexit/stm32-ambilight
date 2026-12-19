/*
 * STM32F103 Ambilight Controller
 * WS2812B via Timer PWM + DMA — Adalight protocol over USB CDC
 * LED data pin: PA0 (A0 on board)
 */

#include <stdint.h>
#include "usb_cdc.h"

/* ---- Configuration ---- */
#define NUM_LEDS        178
#define WS_PERIOD       89      /* 1.25us at 72MHz */
#define WS_T0H          26      /* ~0.36us high for bit 0 */
#define WS_T1H          58      /* ~0.80us high for bit 1 */
#define WS_RESET_CYCLES 50

/* ---- Register Definitions ---- */
#define FLASH_ACR       (*(volatile uint32_t *)0x40022000UL)
#define RCC_CR          (*(volatile uint32_t *)0x40021000UL)
#define RCC_CFGR        (*(volatile uint32_t *)0x40021004UL)
#define RCC_APB2ENR     (*(volatile uint32_t *)0x40021018UL)
#define RCC_APB1ENR     (*(volatile uint32_t *)0x4002101CUL)
#define RCC_AHBENR      (*(volatile uint32_t *)0x40021014UL)
#define GPIOA_CRL       (*(volatile uint32_t *)0x40010800UL)
#define TIM2_BASE       0x40000000UL
#define TIM2_CR1        (*(volatile uint32_t *)(TIM2_BASE + 0x00))
#define TIM2_DIER       (*(volatile uint32_t *)(TIM2_BASE + 0x0C))
#define TIM2_SR         (*(volatile uint32_t *)(TIM2_BASE + 0x10))
#define TIM2_CCMR1      (*(volatile uint32_t *)(TIM2_BASE + 0x18))
#define TIM2_CCER       (*(volatile uint32_t *)(TIM2_BASE + 0x20))
#define TIM2_ARR        (*(volatile uint32_t *)(TIM2_BASE + 0x2C))
#define TIM2_CCR1       (*(volatile uint32_t *)(TIM2_BASE + 0x34))
#define DMA1_BASE       0x40020000UL
#define DMA1_ISR        (*(volatile uint32_t *)(DMA1_BASE + 0x00))
#define DMA1_IFCR       (*(volatile uint32_t *)(DMA1_BASE + 0x04))
#define DMA1_CH2_CCR    (*(volatile uint32_t *)(DMA1_BASE + 0x1C))
#define DMA1_CH2_CNDTR  (*(volatile uint32_t *)(DMA1_BASE + 0x20))
#define DMA1_CH2_CPAR   (*(volatile uint32_t *)(DMA1_BASE + 0x24))
#define DMA1_CH2_CMAR   (*(volatile uint32_t *)(DMA1_BASE + 0x28))
#define NVIC_ISER0      (*(volatile uint32_t *)0xE000E100UL)

/* ---- Buffers ---- */
#define DMA_BUF_SIZE    (NUM_LEDS * 24 + WS_RESET_CYCLES)

static uint16_t dma_buf[DMA_BUF_SIZE];
static uint8_t  rgb_buf[NUM_LEDS * 3];
static volatile uint8_t ws_busy;

/* Adalight parser state */
enum { ST_MAGIC0, ST_MAGIC1, ST_MAGIC2, ST_HI, ST_LO, ST_CHK, ST_DATA };
static uint8_t  ada_state;
static uint16_t ada_count;
static uint16_t ada_idx;
static uint8_t  ada_hi, ada_lo;
static uint8_t  frame_ready;

/* ---- Clock: HSE 8MHz -> PLL 72MHz ---- */
static void clock_init(void) {
    RCC_CR |= (1 << 16);
    while (!(RCC_CR & (1 << 17))) {}
    FLASH_ACR = (FLASH_ACR & ~0x07) | 0x02;
    RCC_CFGR &= ~((0xF << 18) | (1 << 16));
    RCC_CFGR |= (0x7 << 18) | (1 << 16);
    RCC_CFGR &= ~(0xF << 4);
    RCC_CFGR &= ~(0x7 << 8);
    RCC_CFGR |= (0x4 << 8);
    RCC_CFGR &= ~(0x7 << 11);
    RCC_CR |= (1 << 24);
    while (!(RCC_CR & (1 << 25))) {}
    RCC_CFGR = (RCC_CFGR & ~0x3) | 0x2;
    while ((RCC_CFGR & (0x3 << 2)) != (0x2 << 2)) {}
}

/* ---- GPIO ---- */
static void gpio_init(void) {
    RCC_APB2ENR |= (1 << 2) | (1 << 0); /* IOPAEN | AFIOEN */
    /* PA0: AF push-pull, 50MHz (TIM2_CH1 for WS2812B) */
    GPIOA_CRL &= ~(0xF << 0);
    GPIOA_CRL |= (0xB << 0);
}

/* ---- WS2812B: TIM2 CH1 + DMA1 CH2 ---- */
static void ws2812_init(void) {
    RCC_APB1ENR |= (1 << 0);
    RCC_AHBENR  |= (1 << 0);
    TIM2_CCMR1 = (0x6 << 4) | (1 << 3);
    TIM2_CCER  = (1 << 0);
    TIM2_ARR   = WS_PERIOD;
    TIM2_CCR1  = 0;
    TIM2_DIER  = (1 << 8);
    for (int i = 0; i < DMA_BUF_SIZE; i++) dma_buf[i] = 0;
    NVIC_ISER0 |= (1 << 12);
}

static void ws2812_send(void) {
    if (ws_busy) return;
    ws_busy = 1;
    DMA1_CH2_CCR = 0;
    DMA1_IFCR = (0xF << 4);
    DMA1_CH2_CPAR  = (uint32_t)&TIM2_CCR1;
    DMA1_CH2_CMAR  = (uint32_t)dma_buf;
    DMA1_CH2_CNDTR = DMA_BUF_SIZE;
    DMA1_CH2_CCR   = (1 << 4) | (1 << 7) | (1 << 8) | (1 << 10)
                    | (1 << 1) | (1 << 0);
    TIM2_CR1 |= (1 << 0);
}

static void rgb_to_dma(void) {
    int pos = 0;
    for (int i = 0; i < NUM_LEDS; i++) {
        uint8_t r = rgb_buf[i * 3 + 0];
        uint8_t g = rgb_buf[i * 3 + 1];
        uint8_t b = rgb_buf[i * 3 + 2];
        for (int bit = 7; bit >= 0; bit--)
            dma_buf[pos++] = (g & (1 << bit)) ? WS_T1H : WS_T0H;
        for (int bit = 7; bit >= 0; bit--)
            dma_buf[pos++] = (r & (1 << bit)) ? WS_T1H : WS_T0H;
        for (int bit = 7; bit >= 0; bit--)
            dma_buf[pos++] = (b & (1 << bit)) ? WS_T1H : WS_T0H;
    }
    for (int i = pos; i < DMA_BUF_SIZE; i++)
        dma_buf[i] = 0;
}

/* ---- Interrupt: DMA1 CH2 Transfer Complete ---- */
void DMA1_Channel2_IRQHandler(void) {
    DMA1_IFCR = (0xF << 4);
    DMA1_CH2_CCR &= ~(1 << 0);
    TIM2_CR1 &= ~(1 << 0);
    TIM2_CCR1 = 0;
    ws_busy = 0;
}

/* ---- Adalight parser (called from main loop) ---- */
static void adalight_parse(uint8_t c) {
    switch (ada_state) {
    case ST_MAGIC0:
        if (c == 'A') ada_state = ST_MAGIC1;
        break;
    case ST_MAGIC1:
        ada_state = (c == 'd') ? ST_MAGIC2 : ST_MAGIC0;
        break;
    case ST_MAGIC2:
        ada_state = (c == 'a') ? ST_HI : ST_MAGIC0;
        break;
    case ST_HI:
        ada_hi = c;
        ada_state = ST_LO;
        break;
    case ST_LO:
        ada_lo = c;
        ada_state = ST_CHK;
        break;
    case ST_CHK:
        if (c == (ada_hi ^ ada_lo ^ 0x55)) {
            ada_count = ((uint16_t)ada_hi << 8 | ada_lo) + 1;
            if (ada_count > NUM_LEDS) ada_count = NUM_LEDS;
            ada_idx = 0;
            ada_state = ST_DATA;
        } else {
            ada_state = ST_MAGIC0;
        }
        break;
    case ST_DATA:
        if (ada_idx < ada_count * 3)
            rgb_buf[ada_idx++] = c;
        if (ada_idx >= ada_count * 3) {
            frame_ready = 1;
            ada_state = ST_MAGIC0;
        }
        break;
    default:
        ada_state = ST_MAGIC0;
    }
}

/* ---- Main ---- */
int main(void) {
    clock_init();
    gpio_init();
    ws2812_init();
    usb_cdc_init();

    static const uint8_t greeting[] = "Ada\n";
    uint8_t prev_dtr = 0;
    uint32_t greeting_timer = 0;
    uint8_t got_data = 0;

    while (1) {
        /* Send greeting when DTR goes high (host opens port) */
        uint8_t dtr = usb_cdc_dtr();
        if (dtr && !prev_dtr && usb_cdc_is_configured()) {
            usb_cdc_send(greeting, 4);
            got_data = 0;
            greeting_timer = 0;
        }
        prev_dtr = dtr;

        /* Resend greeting periodically until we get Adalight data */
        if (dtr && usb_cdc_is_configured() && !got_data) {
            greeting_timer++;
            if (greeting_timer >= 2000000) {
                usb_cdc_send(greeting, 4);
                greeting_timer = 0;
            }
        }

        /* Process incoming serial data */
        while (usb_cdc_available()) {
            uint8_t c = usb_cdc_getc();
            got_data = 1;
            adalight_parse(c);
        }

        if (frame_ready) {
            frame_ready = 0;
            rgb_to_dma();
            ws2812_send();
        }
    }
}
