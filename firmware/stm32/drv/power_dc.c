#include "power_dc.h"

#include "board.h"
#include "gpio.h"
#include "periph_calc.h"

#ifdef BOARD_DC

static volatile bool brk_latched;

void power_dc_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOEEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_ADC1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    (void)RCC->APB2ENR;

    /* ---- TIM1: H-körpü ---- */
    DBGMCU->APB2FZ |= DBGMCU_APB2_FZ_DBG_TIM1_STOP; /* breakpoint-də çıxışlar söndürülür */
    TIM1->CR1  = TIM_CR1_CMS_0 | TIM_CR1_ARPE;       /* mərkəzə uyğun 1                    */
    TIM1->PSC  = 0u;
    TIM1->ARR  = CTRL_ARR;
    TIM1->RCR  = 1u;
    TIM1->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE | (6u << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM1->CCR1 = (CTRL_ARR + 1u) / 2u;
    TIM1->CCR2 = (CTRL_ARR + 1u) / 2u;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE; /* hamısı aktiv yüksək */
    TIM1->CR2  = (2u << TIM_CR2_MMS_Pos); /* TRGO = update; OISx = 0 (söndürüləndə hamısı aşağı) */
    /* dead-time 500 ns, OSSI/OSSR: söndürülmüş halda çıxışlar aktiv "bağlı" səviyyədə, BKIN aktiv aşağı.
     * LOCK 1: DTG, BKE, BKP, AOE, OISx resetə qədər dəyişdirilə bilməz (səhv proqram qorumanı açmasın) */
    TIM1->BDTR = (DEADTIME_DTG & 0xFFu) | TIM_BDTR_OSSI | TIM_BDTR_OSSR | TIM_BDTR_BKE | (1u << TIM_BDTR_LOCK_Pos);
    TIM1->EGR  = TIM_EGR_UG; /* PSC/ARR/RCR/CCR yüklənir */
    TIM1->SR   = 0u;
    TIM1->DIER = TIM_DIER_BIE;

    /* pinlər çıxış funksiyasına taymer konfiqurasiya olunandan SONRA keçir */
    gpio_cfg(PWM_PORT, 8u, GPIO_AF, GPIO_PP, GPIO_PD, GPIO_HIGH, 1u);  /* CH1N */
    gpio_cfg(PWM_PORT, 9u, GPIO_AF, GPIO_PP, GPIO_PD, GPIO_HIGH, 1u);  /* CH1  */
    gpio_cfg(PWM_PORT, 10u, GPIO_AF, GPIO_PP, GPIO_PD, GPIO_HIGH, 1u); /* CH2N */
    gpio_cfg(PWM_PORT, 11u, GPIO_AF, GPIO_PP, GPIO_PD, GPIO_HIGH, 1u); /* CH2  */
    gpio_cfg(PWM_PORT, BKIN_PIN, GPIO_AF, GPIO_PP, GPIO_PU, GPIO_LOW, 1u);

    NVIC_SetPriority(TIM1_BRK_TIM9_IRQn, 0u);
    NVIC_EnableIRQ(TIM1_BRK_TIM9_IRQn);

    /* ---- TIM3: motor encoderi, kvadratur ×4, filtr f_CK/8 N=8 (~95 ns) ---- */
    gpio_cfg(GPIOA, 6u, GPIO_AF, GPIO_PP, GPIO_PU, GPIO_LOW, 2u);
    gpio_cfg(GPIOA, 7u, GPIO_AF, GPIO_PP, GPIO_PU, GPIO_LOW, 2u);
    TIM3->SMCR  = (3u << TIM_SMCR_SMS_Pos);
    TIM3->CCMR1 = (1u << TIM_CCMR1_CC1S_Pos) | (1u << TIM_CCMR1_CC2S_Pos) | (3u << TIM_CCMR1_IC1F_Pos) |
                  (3u << TIM_CCMR1_IC2F_Pos);
    TIM3->CCER = 0u;
    TIM3->ARR  = 0xFFFFu;
    TIM3->CR1  = TIM_CR1_CEN;

    /* ---- ADC1: injected [I, Vbus, NTC], trigger TIM1_TRGO (JEXTSEL = 0001), yüksələn kənar ---- */
    gpio_cfg(GPIOA, 0u, GPIO_AN, GPIO_PP, GPIO_NOPULL, GPIO_LOW, 0u);
    gpio_cfg(GPIOA, 1u, GPIO_AN, GPIO_PP, GPIO_NOPULL, GPIO_LOW, 0u);
    gpio_cfg(GPIOA, 3u, GPIO_AN, GPIO_PP, GPIO_NOPULL, GPIO_LOW, 0u);
    ADC->CCR    = (1u << ADC_CCR_ADCPRE_Pos); /* APB2/4 = 21 MHz */
    ADC1->CR1   = ADC_CR1_SCAN | ADC_CR1_JEOCIE;
    /* nümunə: I 15 tsikl (aşağı empedans: INA240), Vbus/NTC 28 tsikl (pində 100 nF) -> ~5 µs cəmi */
    ADC1->SMPR2 = (1u << adc_smpr_shift(ADC_CH_I)) | (2u << adc_smpr_shift(ADC_CH_VBUS)) |
                  (2u << adc_smpr_shift(ADC_CH_NTC));
    const uint8_t seq[3] = {ADC_CH_I, ADC_CH_VBUS, ADC_CH_NTC};
    ADC1->JSQR  = adc_jsqr(seq, 3u);
    ADC1->CR2   = (1u << ADC_CR2_JEXTEN_Pos) | (1u << ADC_CR2_JEXTSEL_Pos) | ADC_CR2_ADON;
    for (volatile uint32_t d = 0u; d < 1000u; d++) { /* tSTAB ≥ 3 µs */
    }
    ADC1->SR = 0u;
    NVIC_SetPriority(ADC_IRQn, 1u);
    NVIC_EnableIRQ(ADC_IRQn);

    TIM1->CR1 |= TIM_CR1_CEN; /* triggerlər başlayır, körpü hələ söndürülüdür (MOE = 0) */
}

void bridge_set(float duty)
{
    const float half = 0.5f * (float)(CTRL_ARR + 1u);
    float       a    = half * (1.0f + duty);
    float       b    = half * (1.0f - duty);
    const float top  = (float)(CTRL_ARR + 1u);
    a                = a < 0.0f ? 0.0f : (a > top ? top : a);
    b                = b < 0.0f ? 0.0f : (b > top ? top : b);
    TIM1->CCR1       = (uint32_t)a; /* preload: növbəti update-də (zirvədə) qüvvəyə minir */
    TIM1->CCR2       = (uint32_t)b;
    if (!brk_latched && (TIM1->BDTR & TIM_BDTR_MOE) == 0u) {
        TIM1->BDTR |= TIM_BDTR_MOE; /* BKIN aktivdirsə aparat MOE-ni qəbul etmir */
    }
}

void bridge_off(void)
{
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    TIM1->CCR1 = (CTRL_ARR + 1u) / 2u;
    TIM1->CCR2 = (CTRL_ARR + 1u) / 2u;
}

void TIM1_BRK_TIM9_IRQHandler(void)
{
    if ((TIM1->SR & TIM_SR_BIF) != 0u) {
        TIM1->SR    = ~TIM_SR_BIF;
        brk_latched = true; /* MOE aparatla artıq sıfırdır */
    }
}

bool bridge_brk_latched(void) { return brk_latched; }
bool bridge_brk_active(void) { return PIN_GET(PWM_PORT, BKIN_PIN) == 0u; }

void bridge_brk_clear(void)
{
    if (!bridge_brk_active()) {
        brk_latched = false;
    }
}

#endif /* BOARD_DC */
