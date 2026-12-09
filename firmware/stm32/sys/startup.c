/*
 * startup.c — STM32F407 üçün vektor cədvəli və Reset_Handler (C-də, vendor-un startup .s faylı əvəzinə).
 *
 * Niyə öz faylımız: vendor faylında Default_Handler zəif deyil və sonsuz döngüdür — gözlənilməz kəsilmə
 * prioritetinə görə idarəetmə ISR-ini dayandırar, H-körpü isə watchdog reset edənə qədər (~10 ms) son
 * duty ilə işləyərdi. Burada hər gözlənilməz kəsilmə dərhal körpünü söndürür və reset edir (faults.c).
 *
 * Bu fayl skript ilə yaradılıb (IRQ adları stm32f407xx.h-dən); IRQ 79 F407-də yoxdur.
 */
#include <stdint.h>

#include "stm32f4xx.h"

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _sstack, _estack;
extern int      main(void);

void Reset_Handler(void);
void Default_Handler(void);
void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void SVC_Handler(void) __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler(void) __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void) __attribute__((weak, alias("Default_Handler")));
void WWDG_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void PVD_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TAMP_STAMP_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void RTC_WKUP_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void FLASH_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void RCC_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI3_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI4_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA1_Stream0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA1_Stream1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA1_Stream2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA1_Stream3_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA1_Stream4_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA1_Stream5_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA1_Stream6_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void ADC_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void CAN1_TX_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void CAN1_RX0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void CAN1_RX1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void CAN1_SCE_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI9_5_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM1_BRK_TIM9_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM1_UP_TIM10_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM1_TRG_COM_TIM11_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM1_CC_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM3_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM4_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void I2C1_EV_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void I2C1_ER_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void I2C2_EV_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void I2C2_ER_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void SPI1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void SPI2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void USART1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void USART2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void USART3_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI15_10_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void RTC_Alarm_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void OTG_FS_WKUP_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM8_BRK_TIM12_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM8_UP_TIM13_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM8_TRG_COM_TIM14_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM8_CC_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA1_Stream7_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void FSMC_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void SDIO_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM5_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void SPI3_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void UART4_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void UART5_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM6_DAC_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM7_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA2_Stream0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA2_Stream1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA2_Stream2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA2_Stream3_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA2_Stream4_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void ETH_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void ETH_WKUP_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void CAN2_TX_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void CAN2_RX0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void CAN2_RX1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void CAN2_SCE_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void OTG_FS_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA2_Stream5_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA2_Stream6_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA2_Stream7_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void USART6_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void I2C3_EV_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void I2C3_ER_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void OTG_HS_EP1_OUT_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void OTG_HS_EP1_IN_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void OTG_HS_WKUP_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void OTG_HS_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DCMI_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void RNG_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void FPU_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));

#define STACK_PAINT 0xA5A5A5A5u

/* Gözlənilməz kəsilmə: körpünü söndür, qeydə al, reset (sys.c: crash_c) */
__attribute__((naked)) void Default_Handler(void)
{
    __asm volatile("tst lr, #4    \n"
                   "ite eq        \n"
                   "mrseq r0, msp \n"
                   "mrsne r0, psp \n"
                   "movs r1, #3   \n"
                   "b crash_c     \n");
}

typedef void (*vector_t)(void);

__attribute__((section(".isr_vector"), used)) const vector_t g_vectors[16 + 82] = {
    (vector_t)(uintptr_t)&_estack,
    Reset_Handler,
    NMI_Handler,
    HardFault_Handler,
    MemManage_Handler,
    BusFault_Handler,
    UsageFault_Handler,
    0,
    0,
    0,
    0,
    SVC_Handler,
    DebugMon_Handler,
    0,
    PendSV_Handler,
    SysTick_Handler,
    WWDG_IRQHandler, /* 0 */
    PVD_IRQHandler, /* 1 */
    TAMP_STAMP_IRQHandler, /* 2 */
    RTC_WKUP_IRQHandler, /* 3 */
    FLASH_IRQHandler, /* 4 */
    RCC_IRQHandler, /* 5 */
    EXTI0_IRQHandler, /* 6 */
    EXTI1_IRQHandler, /* 7 */
    EXTI2_IRQHandler, /* 8 */
    EXTI3_IRQHandler, /* 9 */
    EXTI4_IRQHandler, /* 10 */
    DMA1_Stream0_IRQHandler, /* 11 */
    DMA1_Stream1_IRQHandler, /* 12 */
    DMA1_Stream2_IRQHandler, /* 13 */
    DMA1_Stream3_IRQHandler, /* 14 */
    DMA1_Stream4_IRQHandler, /* 15 */
    DMA1_Stream5_IRQHandler, /* 16 */
    DMA1_Stream6_IRQHandler, /* 17 */
    ADC_IRQHandler, /* 18 */
    CAN1_TX_IRQHandler, /* 19 */
    CAN1_RX0_IRQHandler, /* 20 */
    CAN1_RX1_IRQHandler, /* 21 */
    CAN1_SCE_IRQHandler, /* 22 */
    EXTI9_5_IRQHandler, /* 23 */
    TIM1_BRK_TIM9_IRQHandler, /* 24 */
    TIM1_UP_TIM10_IRQHandler, /* 25 */
    TIM1_TRG_COM_TIM11_IRQHandler, /* 26 */
    TIM1_CC_IRQHandler, /* 27 */
    TIM2_IRQHandler, /* 28 */
    TIM3_IRQHandler, /* 29 */
    TIM4_IRQHandler, /* 30 */
    I2C1_EV_IRQHandler, /* 31 */
    I2C1_ER_IRQHandler, /* 32 */
    I2C2_EV_IRQHandler, /* 33 */
    I2C2_ER_IRQHandler, /* 34 */
    SPI1_IRQHandler, /* 35 */
    SPI2_IRQHandler, /* 36 */
    USART1_IRQHandler, /* 37 */
    USART2_IRQHandler, /* 38 */
    USART3_IRQHandler, /* 39 */
    EXTI15_10_IRQHandler, /* 40 */
    RTC_Alarm_IRQHandler, /* 41 */
    OTG_FS_WKUP_IRQHandler, /* 42 */
    TIM8_BRK_TIM12_IRQHandler, /* 43 */
    TIM8_UP_TIM13_IRQHandler, /* 44 */
    TIM8_TRG_COM_TIM14_IRQHandler, /* 45 */
    TIM8_CC_IRQHandler, /* 46 */
    DMA1_Stream7_IRQHandler, /* 47 */
    FSMC_IRQHandler, /* 48 */
    SDIO_IRQHandler, /* 49 */
    TIM5_IRQHandler, /* 50 */
    SPI3_IRQHandler, /* 51 */
    UART4_IRQHandler, /* 52 */
    UART5_IRQHandler, /* 53 */
    TIM6_DAC_IRQHandler, /* 54 */
    TIM7_IRQHandler, /* 55 */
    DMA2_Stream0_IRQHandler, /* 56 */
    DMA2_Stream1_IRQHandler, /* 57 */
    DMA2_Stream2_IRQHandler, /* 58 */
    DMA2_Stream3_IRQHandler, /* 59 */
    DMA2_Stream4_IRQHandler, /* 60 */
    ETH_IRQHandler, /* 61 */
    ETH_WKUP_IRQHandler, /* 62 */
    CAN2_TX_IRQHandler, /* 63 */
    CAN2_RX0_IRQHandler, /* 64 */
    CAN2_RX1_IRQHandler, /* 65 */
    CAN2_SCE_IRQHandler, /* 66 */
    OTG_FS_IRQHandler, /* 67 */
    DMA2_Stream5_IRQHandler, /* 68 */
    DMA2_Stream6_IRQHandler, /* 69 */
    DMA2_Stream7_IRQHandler, /* 70 */
    USART6_IRQHandler, /* 71 */
    I2C3_EV_IRQHandler, /* 72 */
    I2C3_ER_IRQHandler, /* 73 */
    OTG_HS_EP1_OUT_IRQHandler, /* 74 */
    OTG_HS_EP1_IN_IRQHandler, /* 75 */
    OTG_HS_WKUP_IRQHandler, /* 76 */
    OTG_HS_IRQHandler, /* 77 */
    DCMI_IRQHandler, /* 78 */
    0, /* 79: rezerv */
    RNG_IRQHandler, /* 80 */
    FPU_IRQHandler, /* 81 */
};

/* FPU, .data/.bss və stekin boyanması. C kodu FPU registrlərindən istifadə edə bilər, ona görə FPU əvvəl
 * assembler-də açılır. */
__attribute__((used, noreturn)) static void reset_c(void)
{
    /* linker simvolları ayrı obyektlərdir: göstəriciləri yox, ünvanları müqayisə edirik */
    const uintptr_t data_end = (uintptr_t)&_edata, bss_end = (uintptr_t)&_ebss;
    const uint32_t *src      = &_sidata;
    for (uintptr_t a = (uintptr_t)&_sdata; a < data_end; a += 4u) {
        *(uint32_t *)a = *src++;
    }
    for (uintptr_t a = (uintptr_t)&_sbss; a < bss_end; a += 4u) {
        *(uint32_t *)a = 0u;
    }
    /* stekin işlənməmiş hissəsini boya: CP_PAR_STACK_FREE nə qədərinə heç toxunulmadığını göstərir */
    const uintptr_t sp = __get_MSP();
    for (uintptr_t a = (uintptr_t)&_sstack; a < sp - 64u; a += 4u) {
        *(uint32_t *)a = STACK_PAINT;
    }
    (void)main();
    for (;;) {
        NVIC_SystemReset();
    }
}

__attribute__((naked, noreturn)) void Reset_Handler(void)
{
    __asm volatile(
        "ldr r0, =0xE000ED88   \n" /* SCB->CPACR */
        "ldr r1, [r0]          \n"
        "orr r1, r1, #(0xF << 20) \n" /* CP10, CP11: tam giriş */
        "str r1, [r0]          \n"
        "dsb                   \n"
        "isb                   \n"
        "ldr r0, =_estack      \n"
        "msr msp, r0           \n"
        "b reset_c             \n");
}
