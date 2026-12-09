/* gpio — pin konfiqurasiyası üçün kiçik köməkçi (registr səviyyəsi). */
#ifndef GPIO_H
#define GPIO_H

#include <stdint.h>

#include "stm32f4xx.h"

enum { GPIO_IN = 0u, GPIO_OUT = 1u, GPIO_AF = 2u, GPIO_AN = 3u };
enum { GPIO_PP = 0u, GPIO_OD = 1u };
enum { GPIO_NOPULL = 0u, GPIO_PU = 1u, GPIO_PD = 2u };
enum { GPIO_LOW = 0u, GPIO_MED = 1u, GPIO_FAST = 2u, GPIO_HIGH = 3u };

static inline void gpio_cfg(GPIO_TypeDef *g, uint32_t pin, uint32_t mode, uint32_t otype, uint32_t pull,
                            uint32_t speed, uint32_t af)
{
    const uint32_t p2 = pin * 2u;
    g->MODER   = (g->MODER & ~(3u << p2)) | (mode << p2);
    g->OTYPER  = (g->OTYPER & ~(1u << pin)) | (otype << pin);
    g->OSPEEDR = (g->OSPEEDR & ~(3u << p2)) | (speed << p2);
    g->PUPDR   = (g->PUPDR & ~(3u << p2)) | (pull << p2);
    const uint32_t r = pin >> 3, s = (pin & 7u) * 4u;
    g->AFR[r] = (g->AFR[r] & ~(0xFu << s)) | (af << s);
}

/* çıxışı əvvəlcə istənən səviyyəyə qoy, sonra rejimi aç (açılış anında sıçrayış olmasın) */
static inline void gpio_out(GPIO_TypeDef *g, uint32_t pin, uint32_t level, uint32_t otype)
{
    g->BSRR = level ? (1u << pin) : (1u << (pin + 16u));
    gpio_cfg(g, pin, GPIO_OUT, otype, GPIO_NOPULL, GPIO_MED, 0u);
}

#endif
