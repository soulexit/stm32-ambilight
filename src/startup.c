/*
 * STM32F103 startup code and vector table
 */

#include <stdint.h>

/* Symbols from linker script */
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
extern int main(void);

void Reset_Handler(void);
void Default_Handler(void);

/* Interrupt handlers (weak, override in main.c) */
void NMI_Handler(void)                    __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void)              __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler(void)              __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler(void)               __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler(void)             __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void)                    __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)                 __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)                __attribute__((weak, alias("Default_Handler")));

/* Peripheral IRQs we use */
void DMA1_Channel2_IRQHandler(void);
void USB_LP_CAN_RX0_IRQHandler(void);

/* Default stubs for other IRQs */
void DMA1_Channel1_IRQHandler(void)       __attribute__((weak, alias("Default_Handler")));
void DMA1_Channel3_IRQHandler(void)       __attribute__((weak, alias("Default_Handler")));
void DMA1_Channel4_IRQHandler(void)       __attribute__((weak, alias("Default_Handler")));
void DMA1_Channel5_IRQHandler(void)       __attribute__((weak, alias("Default_Handler")));
void DMA1_Channel6_IRQHandler(void)       __attribute__((weak, alias("Default_Handler")));
void DMA1_Channel7_IRQHandler(void)       __attribute__((weak, alias("Default_Handler")));
void TIM2_IRQHandler(void)                __attribute__((weak, alias("Default_Handler")));

/* Vector table */
__attribute__((section(".isr_vector")))
void (*const vectors[])(void) = {
    (void (*)(void))&_estack,  /* Initial SP */
    Reset_Handler,             /* Reset */
    NMI_Handler,               /* NMI */
    HardFault_Handler,         /* Hard Fault */
    MemManage_Handler,         /* MPU Fault */
    BusFault_Handler,          /* Bus Fault */
    UsageFault_Handler,        /* Usage Fault */
    0, 0, 0, 0,               /* Reserved */
    SVC_Handler,               /* SVCall */
    0, 0,                      /* Reserved */
    PendSV_Handler,            /* PendSV */
    SysTick_Handler,           /* SysTick */
    /* External IRQs (position 0-42 for STM32F103) */
    Default_Handler,           /* 0: WWDG */
    Default_Handler,           /* 1: PVD */
    Default_Handler,           /* 2: TAMPER */
    Default_Handler,           /* 3: RTC */
    Default_Handler,           /* 4: FLASH */
    Default_Handler,           /* 5: RCC */
    Default_Handler,           /* 6: EXTI0 */
    Default_Handler,           /* 7: EXTI1 */
    Default_Handler,           /* 8: EXTI2 */
    Default_Handler,           /* 9: EXTI3 */
    Default_Handler,           /* 10: EXTI4 */
    DMA1_Channel1_IRQHandler,  /* 11: DMA1_CH1 */
    DMA1_Channel2_IRQHandler,  /* 12: DMA1_CH2 */
    DMA1_Channel3_IRQHandler,  /* 13: DMA1_CH3 */
    DMA1_Channel4_IRQHandler,  /* 14: DMA1_CH4 */
    DMA1_Channel5_IRQHandler,  /* 15: DMA1_CH5 */
    DMA1_Channel6_IRQHandler,  /* 16: DMA1_CH6 */
    DMA1_Channel7_IRQHandler,  /* 17: DMA1_CH7 */
    Default_Handler,           /* 18: ADC1_2 */
    Default_Handler,           /* 19: USB_HP_CAN_TX */
    USB_LP_CAN_RX0_IRQHandler, /* 20: USB_LP_CAN_RX0 */
    Default_Handler,           /* 21: CAN_RX1 */
    Default_Handler,           /* 22: CAN_SCE */
    Default_Handler,           /* 23: EXTI9_5 */
    Default_Handler,           /* 24: TIM1_BRK */
    Default_Handler,           /* 25: TIM1_UP */
    Default_Handler,           /* 26: TIM1_TRG_COM */
    Default_Handler,           /* 27: TIM1_CC */
    TIM2_IRQHandler,           /* 28: TIM2 */
    Default_Handler,           /* 29: TIM3 */
    Default_Handler,           /* 30: TIM4 */
    Default_Handler,           /* 31: I2C1_EV */
    Default_Handler,           /* 32: I2C1_ER */
    Default_Handler,           /* 33: I2C2_EV */
    Default_Handler,           /* 34: I2C2_ER */
    Default_Handler,           /* 35: SPI1 */
    Default_Handler,           /* 36: SPI2 */
    Default_Handler,           /* 37: USART1 */
};

/* Minimal libc stubs — compiler emits calls to these from optimized loops */
void *memset(void *s, int c, unsigned int n) {
    uint8_t *p = (uint8_t *)s;
    while (n--) *p++ = (uint8_t)c;
    return s;
}

void *memcpy(void *dst, const void *src, unsigned int n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (n--) *d++ = *s++;
    return dst;
}

void Reset_Handler(void) {
    /* Copy .data from flash to RAM */
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;

    /* Zero .bss */
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0;

    main();
    while (1) {}
}

void Default_Handler(void) {
    while (1) {}
}
