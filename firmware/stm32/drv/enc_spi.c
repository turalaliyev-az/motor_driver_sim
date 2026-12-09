#include "enc_spi.h"

#include "board.h"
#include "gpio.h"
#include "sys.h"

/* AS5047P: CSn düşməsindən SCK-ya ≥ 350 ns, çərçivələr arası CSn yüksək ≥ 350 ns */
#define T_CS_CYCLES 64u /* 381 ns @ 168 MHz */

static as5047_t g_as;

void enc_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
    (void)RCC->APB1ENR;
    gpio_out(ENC_CS_PORT, ENC_CS_PIN, 1u, GPIO_PP);
    gpio_cfg(GPIOB, 13u, GPIO_AF, GPIO_PP, GPIO_NOPULL, GPIO_FAST, 5u); /* SCK                         */
    gpio_cfg(GPIOB, 14u, GPIO_AF, GPIO_PP, GPIO_PU, GPIO_FAST, 5u);     /* MISO: sensor yoxdursa 0xFFFF */
    gpio_cfg(GPIOB, 15u, GPIO_AF, GPIO_PP, GPIO_NOPULL, GPIO_FAST, 5u); /* MOSI                        */

    /* master, CPOL = 0, CPHA = 1 (mode 1), 16 bit, f_APB1/8 = 5.25 MHz (AS5047P maks. 10 MHz), proqram NSS */
    ENC_SPI->CR1 = SPI_CR1_MSTR | SPI_CR1_CPHA | SPI_CR1_DFF | (2u << SPI_CR1_BR_Pos) | SPI_CR1_SSM | SPI_CR1_SSI;
    ENC_SPI->CR2 = 0u;
    ENC_SPI->CR1 |= SPI_CR1_SPE;
    as5047_init(&g_as, 100u);
}

static bool xfer16(uint16_t tx, uint16_t *rx)
{
    PIN_CLR(ENC_CS_PORT, ENC_CS_PIN);
    sys_delay_cycles(T_CS_CYCLES);
    (void)ENC_SPI->DR; /* köhnə RXNE-ni təmizlə */
    ENC_SPI->DR = tx;
    uint32_t g  = 0u;
    while ((ENC_SPI->SR & SPI_SR_RXNE) == 0u && ++g < 2000u) {
    }
    const bool ok = (ENC_SPI->SR & SPI_SR_RXNE) != 0u;
    *rx           = (uint16_t)ENC_SPI->DR;
    for (g = 0u; (ENC_SPI->SR & SPI_SR_BSY) != 0u && g < 2000u; g++) {
    }
    PIN_SET(ENC_CS_PORT, ENC_CS_PIN);
    sys_delay_cycles(T_CS_CYCLES);
    return ok;
}

bool enc_read(uint16_t *angle)
{
    uint16_t       tx[AS5047_MAX_FRAMES], rx[AS5047_MAX_FRAMES] = {0u, 0u, 0u};
    const unsigned n  = as5047_frames(&g_as, tx);
    bool           ok = true;
    for (unsigned k = 0u; k < n; k++) {
        ok = xfer16(tx[k], &rx[k]) && ok;
    }
    return as5047_result(&g_as, rx, ok, angle);
}

const as5047_t *enc_state(void)
{
    return &g_as;
}
