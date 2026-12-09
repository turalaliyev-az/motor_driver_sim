/* sys — saat, reset səbəbi, qəza qeydi, watchdog, DWT (STM32F407, registr səviyyəsi). */
#ifndef SYS_H
#define SYS_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx.h"

#define RAMFUNC __attribute__((section(".ramfunc"), noinline, long_call))

/* HSE 8 MHz + PLL -> 168 MHz, APB1 42, APB2 84, flash 5 WS, ART keşlər, CSS.
 * HSE işə düşməsə HSI 16 MHz ilə eyni tezliyə çıxır və false qaytarır (CAN üçün dəqiqlik yetmir). */
bool     sys_clock_init(void);

/* RCC->CSR + qəza qeydi -> CP_RST_* bitləri; bayraqları təmizləyir. crash_pc: son qəzanın PC-si (yoxdursa 0). */
uint32_t sys_reset_cause(uint32_t *crash_pc);

/* Qəza qeydi (.noinit): HardFault/NMI/gözlənilməz IRQ */
typedef struct {
    uint32_t magic;
    uint32_t kind; /* 1 HardFault/MemManage/BusFault/UsageFault, 2 NMI (CSS), 3 gözlənilməz IRQ */
    uint32_t pc, lr, psr, cfsr, hfsr, mmfar, bfar, irq;
    uint32_t check; /* magic ^ pc ^ kind */
} sys_crash_t;
extern sys_crash_t g_crash;

/* Port verir: bütün güc çıxışlarını dərhal söndür (registr yazıları, heç bir asılılıq yoxdur) */
void port_emergency_off(void);

/* IWDG: LSI/4, reload 80 -> nominal 10 ms (LSI 17..47 kHz: 6.8..18.8 ms) */
void sys_iwdg_start(void);
static inline void sys_iwdg_kick(void) { IWDG->KR = 0xAAAAu; }

/* DWT tsikl sayğacı */
void sys_dwt_init(void);
static inline uint32_t sys_cycles(void) { return DWT->CYCCNT; }
void sys_delay_cycles(uint32_t n);

/* Boyanmış stekdən heç toxunulmamış hissə, bayt (əsas döngüdən çağırın: ~8 KB oxuyur) */
uint32_t sys_stack_free(void);

#endif /* SYS_H */
