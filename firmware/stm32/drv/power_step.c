#include "power_step.h"

#include "board.h"
#include "gpio.h"
#include "periph_calc.h"
#include "sys.h"
#include "tmc2209.h"

#ifdef BOARD_STEP

void power_step_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM8EN | RCC_APB2ENR_ADC1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN | RCC_APB1ENR_USART2EN;
    (void)RCC->APB2ENR;

    gpio_out(STEP_PORT, EN_PIN, 1u, GPIO_PP);  /* sürücü söndürülü        */
    gpio_out(STEP_PORT, DIR_PIN, 0u, GPIO_PP);
    gpio_out(STEP_PORT, MS1_PIN, 0u, GPIO_PP); /* UART ünvanı 0           */
    gpio_out(STEP_PORT, MS2_PIN, 0u, GPIO_PP);
    gpio_cfg(STEP_PORT, DIAG_PIN, GPIO_IN, GPIO_PP, GPIO_PD, GPIO_LOW, 0u);

    /* ---- TIM8: STEP = CH1, PWM mode 2 + one-pulse + RCR (paket: n impuls, sonra özü dayanır) ---- */
    DBGMCU->APB2FZ |= DBGMCU_APB2_FZ_DBG_TIM8_STOP;
    TIM8->CR1   = TIM_CR1_OPM | TIM_CR1_URS;
    TIM8->PSC   = 0u;
    TIM8->ARR   = 1000u;
    TIM8->CCR1  = 1001u; /* hələ impuls yoxdur */
    TIM8->CCMR1 = (7u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM8->CCER  = TIM_CCER_CC1E;
    TIM8->BDTR  = TIM_BDTR_MOE; /* qabaqcıl taymer: çıxış üçün MOE lazımdır */
    TIM8->EGR   = TIM_EGR_UG;
    gpio_cfg(STEP_PORT, STEP_PIN, GPIO_AF, GPIO_PP, GPIO_PD, GPIO_HIGH, 3u);

    /* ---- ADC1: injected [Vbus, NTC], proqram triggeri ---- */
    gpio_cfg(GPIOA, 1u, GPIO_AN, GPIO_PP, GPIO_NOPULL, GPIO_LOW, 0u);
    gpio_cfg(GPIOA, 3u, GPIO_AN, GPIO_PP, GPIO_NOPULL, GPIO_LOW, 0u);
    ADC->CCR    = (1u << ADC_CCR_ADCPRE_Pos);
    ADC1->CR1   = ADC_CR1_SCAN;
    ADC1->SMPR2 = (4u << adc_smpr_shift(ADC_CH_VBUS)) | (4u << adc_smpr_shift(ADC_CH_NTC)); /* 84 tsikl */
    const uint8_t seq[2] = {ADC_CH_VBUS, ADC_CH_NTC};
    ADC1->JSQR  = adc_jsqr(seq, 2u);
    ADC1->CR2   = ADC_CR2_ADON;
    for (volatile uint32_t d = 0u; d < 1000u; d++) {
    }

    /* ---- USART2: TMC2209 PDN_UART, yarım-dupleks, açıq drenaj + pull-up ---- */
    gpio_cfg(GPIOA, 2u, GPIO_AF, GPIO_OD, GPIO_PU, GPIO_MED, 7u);
    TMC_USART->BRR = usart_brr(APB1_HZ, TMC_BAUD);
    TMC_USART->CR3 = USART_CR3_HDSEL;
    TMC_USART->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;

    /* ---- TIM6: 20 kHz idarəetmə kəsilməsi ---- */
    TIM6->PSC  = 0u;
    TIM6->ARR  = (TIM_APB1_HZ / CTRL_HZ) - 1u;
    TIM6->DIER = TIM_DIER_UIE;
    TIM6->EGR  = TIM_EGR_UG;
    TIM6->SR   = 0u;
    NVIC_SetPriority(TIM6_DAC_IRQn, 1u);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
}

bool step_busy(void)
{
    return (TIM8->CR1 & TIM_CR1_CEN) != 0u;
}

void step_launch(const step_burst_t *b)
{
    TIM8->ARR  = b->arr;
    TIM8->CCR1 = b->ccr;
    TIM8->RCR  = b->rcr;
    TIM8->EGR  = TIM_EGR_UG; /* preload-ları və RCR-i yüklə, sayğac 0 */
    TIM8->CR1 |= TIM_CR1_CEN; /* RCR+1 perioddan sonra OPM sayğacı dayandırır */
}

void step_dir(bool positive)
{
    if (positive) {
        PIN_SET(STEP_PORT, DIR_PIN);
    } else {
        PIN_CLR(STEP_PORT, DIR_PIN);
    }
}

void step_driver_enable(bool on)
{
    if (on) {
        PIN_CLR(STEP_PORT, EN_PIN);
    } else {
        PIN_SET(STEP_PORT, EN_PIN);
    }
}

bool step_diag(void)
{
    return PIN_GET(STEP_PORT, DIAG_PIN) != 0u;
}

void adc_step_start(void)
{
    ADC1->SR = ~ADC_SR_JEOC;
    ADC1->CR2 |= ADC_CR2_JSWSTART;
}
uint16_t adc_step_vbus(void) { return (uint16_t)ADC1->JDR1; }
uint16_t adc_step_ntc(void) { return (uint16_t)ADC1->JDR2; }

/* ---- TMC2209 UART ---- */

static bool uart_tx(const uint8_t *d, unsigned n)
{
    for (unsigned k = 0u; k < n; k++) {
        uint32_t g = 0u;
        while ((TMC_USART->SR & USART_SR_TXE) == 0u) {
            if (++g > 200000u) {
                return false;
            }
        }
        TMC_USART->DR = d[k];
    }
    for (uint32_t g = 0u; (TMC_USART->SR & USART_SR_TC) == 0u; g++) {
        if (g > 200000u) {
            return false;
        }
    }
    return true;
}

/* bayt gözlə: ~1.5 ms (115200-də bir bayt 87 µs, cavab gecikməsi 8 bit) */
static bool uart_rx(uint8_t *b)
{
    const uint32_t t0 = sys_cycles();
    while ((TMC_USART->SR & USART_SR_RXNE) == 0u) {
        if ((uint32_t)(sys_cycles() - t0) > 252000u) {
            return false;
        }
    }
    *b = (uint8_t)TMC_USART->DR;
    return true;
}

static void uart_flush(void)
{
    while ((TMC_USART->SR & (USART_SR_RXNE | USART_SR_ORE)) != 0u) {
        (void)TMC_USART->SR;
        (void)TMC_USART->DR;
    }
}

bool tmc_uart_write(uint8_t reg, uint32_t val)
{
    uint8_t f[8], echo;
    tmc_write_frame(f, TMC_ADDR, reg, val);
    uart_flush();
    if (!uart_tx(f, 8u)) {
        return false;
    }
    /* yarım-dupleksdə öz baytlarımızı geri alırıq: xəttin sağlam olduğunu da göstərir */
    for (unsigned k = 0u; k < 8u; k++) {
        if (!uart_rx(&echo) || echo != f[k]) {
            return false;
        }
    }
    return true;
}

bool tmc_uart_read(uint8_t reg, uint32_t *val)
{
    uint8_t q[4], r[8], echo;
    tmc_read_req(q, TMC_ADDR, reg);
    uart_flush();
    if (!uart_tx(q, 4u)) {
        return false;
    }
    for (unsigned k = 0u; k < 4u; k++) {
        if (!uart_rx(&echo) || echo != q[k]) {
            return false;
        }
    }
    for (unsigned k = 0u; k < 8u; k++) {
        if (!uart_rx(&r[k])) {
            return false;
        }
    }
    return tmc_parse_reply(r, reg, val);
}

#endif /* BOARD_STEP */
