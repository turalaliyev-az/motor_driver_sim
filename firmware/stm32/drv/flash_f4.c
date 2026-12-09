#include "flash_f4.h"

#include "sys.h"

#define KEY1     0x45670123u
#define KEY2     0xCDEF89ABu
#define OPTKEY1  0x08192A3Bu
#define OPTKEY2  0x4C5D6E7Fu
#define SR_ERR   (FLASH_SR_PGSERR | FLASH_SR_PGPERR | FLASH_SR_PGAERR | FLASH_SR_WRPERR | FLASH_SR_SOP)
#define PSIZE_32 (2u << FLASH_CR_PSIZE_Pos)

extern uint32_t __param_a, __param_b;

/* Bu faylda RAMFUNC olanlar flash-dakı heç bir funksiyanı çağırmamalıdır: köməkçilər always_inline-dır. */
__attribute__((always_inline)) static inline bool wait_bsy(void)
{
    while ((FLASH->SR & FLASH_SR_BSY) != 0u) {
        IWDG->KR = 0xAAAAu;
    }
    return (FLASH->SR & SR_ERR) == 0u;
}

__attribute__((always_inline)) static inline void unlock(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) != 0u) {
        FLASH->KEYR = KEY1;
        FLASH->KEYR = KEY2;
    }
}

/* Silmə/yazmadan sonra ART data keşində köhnə məlumat qalmasın */
__attribute__((always_inline)) static inline void dcache_flush(void)
{
    FLASH->ACR &= ~FLASH_ACR_DCEN;
    FLASH->ACR |= FLASH_ACR_DCRST;
    FLASH->ACR &= ~FLASH_ACR_DCRST;
    FLASH->ACR |= FLASH_ACR_DCEN;
}

RAMFUNC bool flash_erase_sector(uint32_t snb)
{
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    unlock();
    (void)wait_bsy();
    FLASH->SR = SR_ERR | FLASH_SR_EOP;
    FLASH->CR = PSIZE_32 | FLASH_CR_SER | ((snb & 0xFu) << FLASH_CR_SNB_Pos);
    FLASH->CR |= FLASH_CR_STRT;
    const bool ok = wait_bsy();
    FLASH->CR = FLASH_CR_LOCK;
    dcache_flush();
    __set_PRIMASK(pm);
    return ok;
}

RAMFUNC bool flash_program(uint32_t addr, const uint32_t *src, uint32_t n)
{
    bool ok = true;
    for (uint32_t k = 0u; k < n && ok; k++) {
        const uint32_t pm = __get_PRIMASK();
        __disable_irq(); /* bir söz ~16 µs: ISR flash-dan oxumağa çalışıb dayanmasın */
        unlock();
        (void)wait_bsy();
        FLASH->SR                                      = SR_ERR | FLASH_SR_EOP;
        FLASH->CR                                      = PSIZE_32 | FLASH_CR_PG;
        *(volatile uint32_t *)(uintptr_t)(addr + 4u * k) = src[k];
        ok                                             = wait_bsy();
        FLASH->CR                                      = FLASH_CR_LOCK;
        __set_PRIMASK(pm);
    }
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    dcache_flush();
    __set_PRIMASK(pm);
    return ok;
}

RAMFUNC bool flash_ensure_bor3(void)
{
    if ((FLASH->OPTCR & FLASH_OPTCR_BOR_LEV) == 0u) {
        return true; /* 00 = səviyyə 3 */
    }
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    (void)wait_bsy();
    if ((FLASH->OPTCR & FLASH_OPTCR_OPTLOCK) != 0u) {
        FLASH->OPTKEYR = OPTKEY1;
        FLASH->OPTKEYR = OPTKEY2;
    }
    FLASH->OPTCR &= ~FLASH_OPTCR_BOR_LEV;
    FLASH->OPTCR |= FLASH_OPTCR_OPTSTRT;
    const bool ok = wait_bsy();
    FLASH->OPTCR |= FLASH_OPTCR_OPTLOCK;
    __set_PRIMASK(pm);
    return ok && (FLASH->OPTCR & FLASH_OPTCR_BOR_LEV) == 0u;
}

/* ---- param_store adapteri: sektor 1 (A) və 2 (B) ---- */

static bool st_erase(void *user, unsigned s)
{
    (void)user;
    return flash_erase_sector(1u + s);
}

static bool st_program(void *user, unsigned s, uint32_t word_off, const uint32_t *src, uint32_t n)
{
    (void)user;
    const uint32_t base = (s == 0u) ? (uint32_t)(uintptr_t)&__param_a : (uint32_t)(uintptr_t)&__param_b;
    return flash_program(base + 4u * word_off, src, n);
}

void flash_store_init(ps_flash_t *fl)
{
    fl->user    = 0;
    fl->base[0] = (const uint32_t *)&__param_a;
    fl->base[1] = (const uint32_t *)&__param_b;
    fl->words   = 16384u / 4u;
    fl->erase   = st_erase;
    fl->program = st_program;
}
