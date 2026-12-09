/*
 * sys.c — saat, reset səbəbi, qəza işləyiciləri, IWDG, DWT (STM32F407, CMSIS registrləri ilə).
 */
#include "sys.h"

#include "canproto.h"

#define CRASH_MAGIC 0xDEADC0DEu
#define STACK_PAINT 0xA5A5A5A5u

extern uint32_t _sstack, _estack;

sys_crash_t g_crash __attribute__((section(".noinit")));
uint32_t    SystemCoreClock = 16000000u; /* CMSIS dəyişəni (vendor system_stm32f4xx.c istifadə olunmur) */

/* ------------------------------------------------------------------------- */

bool sys_clock_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_VOS; /* gərginlik miqyası 1: 168 MHz üçün lazımdır */

    RCC->CR |= RCC_CR_HSEON;
    for (uint32_t t = 0u; t < 400000u && (RCC->CR & RCC_CR_HSERDY) == 0u; t++) {
    }
    const bool hse = (RCC->CR & RCC_CR_HSERDY) != 0u;
    if (!hse) {
        RCC->CR &= ~RCC_CR_HSEON;
    }

    /* flash gözləmələri tezlik artmazdan ƏVVƏL (VDD 2.7–3.6 V, 168 MHz: 5 WS) */
    FLASH->ACR = FLASH_ACR_ICRST | FLASH_ACR_DCRST;
    FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_5WS) {
    }

    RCC->CFGR = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;

    /* VCO giriş = 1 MHz, VCO = 336 MHz, SYSCLK = 336/2 = 168 MHz, USB/SDIO = 336/7 = 48 MHz */
    const uint32_t m = hse ? 8u : 16u;
    RCC->PLLCFGR     = m | (336u << RCC_PLLCFGR_PLLN_Pos) | (0u << RCC_PLLCFGR_PLLP_Pos) |
                   (hse ? RCC_PLLCFGR_PLLSRC_HSE : RCC_PLLCFGR_PLLSRC_HSI) | (7u << RCC_PLLCFGR_PLLQ_Pos);
    RCC->CR |= RCC_CR_PLLON;
    for (uint32_t t = 0u; (RCC->CR & RCC_CR_PLLRDY) == 0u; t++) {
        if (t > 1000000u) {
            NVIC_SystemReset(); /* PLL kilidlənmir: aparat nasazdır */
        }
    }
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }
    if (hse) {
        RCC->CR |= RCC_CR_CSSON; /* kvars dayansa NMI: körpü söndürülür, reset */
    }
    SystemCoreClock = 168000000u;
    return hse;
}

uint32_t sys_reset_cause(uint32_t *crash_pc)
{
    const uint32_t csr = RCC->CSR;
    uint32_t       r   = 0u;

    if ((csr & RCC_CSR_PORRSTF) != 0u) {
        r |= CP_RST_POWER; /* POR-da BORRSTF də qoyulur: onu ayrıca saymırıq */
    } else if ((csr & RCC_CSR_BORRSTF) != 0u) {
        r |= CP_RST_BROWNOUT;
    }
    if ((csr & RCC_CSR_IWDGRSTF) != 0u) {
        r |= CP_RST_WATCHDOG;
    }
    if ((csr & RCC_CSR_WWDGRSTF) != 0u) {
        r |= CP_RST_WWDG;
    }
    if ((csr & RCC_CSR_LPWRRSTF) != 0u) {
        r |= CP_RST_LOWPOWER;
    }
    *crash_pc = 0u;
    if (g_crash.magic == CRASH_MAGIC && g_crash.check == (CRASH_MAGIC ^ g_crash.pc ^ g_crash.kind)) {
        r |= CP_RST_CRASH;
        *crash_pc = g_crash.pc;
    } else if ((csr & RCC_CSR_SFTRSTF) != 0u) {
        r |= CP_RST_SOFTWARE;
    }
    if (r == 0u && (csr & RCC_CSR_PINRSTF) != 0u) {
        r |= CP_RST_PIN; /* daxili resetlər də NRST-i endirir: yalnız başqa səbəb yoxdursa */
    }
    g_crash.magic = 0u;
    RCC->CSR |= RCC_CSR_RMVF;
    return r;
}

/* ---- qəza işləyiciləri ---- */

__attribute__((used, noreturn)) void crash_c(const uint32_t *frame, uint32_t kind)
{
    port_emergency_off();
    g_crash.kind  = kind;
    g_crash.pc    = frame[6];
    g_crash.lr    = frame[5];
    g_crash.psr   = frame[7];
    g_crash.cfsr  = SCB->CFSR;
    g_crash.hfsr  = SCB->HFSR;
    g_crash.mmfar = SCB->MMFAR;
    g_crash.bfar  = SCB->BFAR;
    g_crash.irq   = __get_IPSR();
    g_crash.check = CRASH_MAGIC ^ g_crash.pc ^ kind;
    g_crash.magic = CRASH_MAGIC;
    __DSB();
    NVIC_SystemReset();
    for (;;) {
    }
}

/* İstisna çərçivəsini (MSP və ya PSP) tap və crash_c(frame, kind)-ə ötür */
#define FAULT_ENTRY(name, kind)                       \
    __attribute__((naked)) void name(void)            \
    {                                                 \
        __asm volatile("tst lr, #4      \n"           \
                       "ite eq          \n"           \
                       "mrseq r0, msp   \n"           \
                       "mrsne r0, psp   \n"           \
                       "movs r1, #" #kind "\n"        \
                       "b crash_c       \n");         \
    }

FAULT_ENTRY(HardFault_Handler, 1)
FAULT_ENTRY(MemManage_Handler, 1)
FAULT_ENTRY(BusFault_Handler, 1)
FAULT_ENTRY(UsageFault_Handler, 1)
/* Default_Handler startup.c-dədir (alias-lar eyni faylda olmalıdır), o da crash_c(frame, 3)-ə gedir */

__attribute__((used)) void nmi_c(const uint32_t *frame)
{
    if ((RCC->CIR & RCC_CIR_CSSF) != 0u) {
        RCC->CIR |= RCC_CIR_CSSC; /* kvars dayandı: sistem artıq HSI-dədir (16 MHz) */
    }
    crash_c(frame, 2u);
}

__attribute__((naked)) void NMI_Handler(void)
{
    __asm volatile("tst lr, #4    \n"
                   "ite eq        \n"
                   "mrseq r0, msp \n"
                   "mrsne r0, psp \n"
                   "b nmi_c       \n");
}

/* ---- IWDG, DWT, stek ---- */

void sys_iwdg_start(void)
{
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP; /* debugger dayandıranda reset etmə */
    IWDG->KR  = 0xCCCCu;
    IWDG->KR  = 0x5555u;
    IWDG->PR  = 0u;  /* LSI / 4 */
    IWDG->RLR = 80u; /* 80 / 8 kHz = 10 ms */
    for (uint32_t t = 0u; IWDG->SR != 0u && t < 100000u; t++) {
    }
    IWDG->KR = 0xAAAAu;
}

void sys_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void sys_delay_cycles(uint32_t n)
{
    const uint32_t t0 = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - t0) < n) {
    }
}

uint32_t sys_stack_free(void)
{
    const uintptr_t end = (uintptr_t)&_estack;
    uint32_t        n   = 0u;
    for (uintptr_t a = (uintptr_t)&_sstack; a < end && *(const uint32_t *)a == STACK_PAINT; a += 4u) {
        n += 4u;
    }
    return n;
}
