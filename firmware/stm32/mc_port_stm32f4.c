/*
 * mc_port_stm32f4.c — motor_ctrl nüvəsini STM32F407 periferiyalarına bağlayır (HAL).
 *
 * DİQQƏT: bu fayl real lövhədə sınaqdan keçirilməyib. Pin adlarını, ADC
 * kanallarını və miqyas sabitlərini öz sxeminizə uyğunlaşdırın. İlk dəfə
 * işə salanda qida mənbəyində cərəyan limiti qoyun və motoru yüksüz sınayın.
 *
 * ---------------------------------------------------------------------------
 * CubeMX ayarları (SYSCLK 168 MHz, APB2 taymer saatı 168 MHz):
 *
 *  TIM1  PWM Generation CH1 + CH1N, CH2 + CH2N  (2 yarım-körpü = H-körpü)
 *        Counter Mode = Center Aligned 1, Prescaler = 0, ARR = 4199  -> 20 kHz
 *        Repetition Counter = 1 (update hər PWM dövründə bir dəfə)
 *        Dead Time ≈ 500 ns (DTG = 84), Idle state = Reset (söndürüləndə hamısı LOW)
 *        Trigger Output (TRGO) = Update Event
 *  ADC1  Injected Conversion: Rank1 = cərəyan sensoru, Rank2 = Vbus bölücüsü
 *        External Trigger = Timer 1 Trigger Out event, JEOC kəsilməsi açıq,
 *        NVIC: ADC IRQ prioriteti 0 (ən yüksək)
 *  TIM3  Combined Channels = Encoder Mode TI1 and TI2, ARR = 0xFFFF (motor encoderi A/B)
 *  SPI1  Full-Duplex Master, Data Size 16 bit, CPOL = Low, CPHA = 2 Edge (AS5047P: mode 1),
 *        Baud ≤ 10 MHz, NSS = Software
 *  GPIO  AS5047_CS (Output, başlanğıcda High), DEBUG (Output: ISR müddətini osiloskopla ölçmək üçün)
 *
 * Cərəyan sensoru motor xəttində (məs. INA240 + shunt) olmalıdır. Mərkəzə
 * uyğunlaşdırılmış PWM-də ölçmə sayğacın ucunda aparılır və bu, cərəyan
 * dalğalanmasının orta qiymətini verir.
 * ---------------------------------------------------------------------------
 */
#include "main.h" /* CubeMX: HAL + pin adları */
#include "motor_ctrl.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;
extern ADC_HandleTypeDef hadc1;
extern SPI_HandleTypeDef hspi1;

/* --- Lövhəyə aid sabitlər: öz sxeminizə görə dəyişin --- */
#define ADC_VREF        3.3f
#define ADC_FULL_SCALE  4095.0f
#define I_SENSE_V_PER_A 0.1f  /* məs. INA240A2 (50 V/V) × 2 mΩ shunt              */
#define VBUS_DIVIDER    11.0f /* məs. 100 kΩ / 10 kΩ                              */
#define ENC_FAIL_LIMIT  3u    /* ardıcıl bu qədər SPI xətasından sonra fault      */

/* Əsas proqramdan (main loop, CAN) mc_* çağırışlarını ISR ilə toqquşmadan etmək üçün. */
#define MC_CRITICAL(stmt)                \
    do {                                 \
        uint32_t pm_ = __get_PRIMASK();  \
        __disable_irq();                 \
        stmt;                            \
        __set_PRIMASK(pm_);              \
    } while (0)

mc_t            g_mc;
static float    g_i_offset; /* cərəyan sensorunun sıfır nöqtəsi, ADC count */
static uint32_t g_enc_fail;

/* ------------------------------------------------------------------------- */

static void bridge_off(void)
{
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1); /* bütün tranzistorlar söndürülür */
}

/* duty ∈ [-1, 1].  Bipolyar idarə: V_orta = (D1 - D2) · Vbus = duty · Vbus */
static void bridge_set(float duty)
{
    const float half = 0.5f * (float)__HAL_TIM_GET_AUTORELOAD(&htim1);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)(half * (1.0f + duty)));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)(half * (1.0f - duty)));
    __HAL_TIM_MOE_ENABLE(&htim1);
}

/*
 * AS5047P-dən bucaq oxu (registr səviyyəsində, ISR üçün sürətli).
 * 0xFFFF = ANGLECOM oxuma komandası (paritet daxil). Cavab həmişə bir əvvəlki
 * kadrın nəticəsidir; hər dəfə eyni komanda getdiyi üçün nəticə bucaqdır (1 ms gecikmə ilə).
 */
static bool as5047_read(uint16_t *angle)
{
    SPI_TypeDef *spi = hspi1.Instance;
    uint32_t     guard;

    HAL_GPIO_WritePin(AS5047_CS_GPIO_Port, AS5047_CS_Pin, GPIO_PIN_RESET);
    (void)spi->DR; /* köhnə məlumatı təmizlə */
    spi->DR = 0xFFFFu;
    for (guard = 2000u; (spi->SR & SPI_SR_RXNE) == 0u && guard != 0u; guard--) {
    }
    const uint16_t rx = (uint16_t)spi->DR;
    while ((spi->SR & SPI_SR_BSY) != 0u) {
    }
    HAL_GPIO_WritePin(AS5047_CS_GPIO_Port, AS5047_CS_Pin, GPIO_PIN_SET);

    if (guard == 0u) {
        return false; /* SPI cavab vermədi */
    }
    if (__builtin_parity(rx) != 0) {
        return false; /* cüt paritet pozulub */
    }
    if ((rx & 0x4000u) != 0u) {
        return false; /* sensorun xəta bayrağı */
    }
    *angle = (uint16_t)(rx & 0x3FFFu);
    return true;
}

/* ------------------------------------------------------------------------- */

/* 20 kHz: TIM1 TRGO -> ADC injected çevrilmə bitdi. Bütün idarəetmə buradadır. */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1) {
        return;
    }
    HAL_GPIO_WritePin(DEBUG_GPIO_Port, DEBUG_Pin, GPIO_PIN_SET);

    const float k_adc  = ADC_VREF / ADC_FULL_SCALE;
    const float adc_i  = (float)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);
    const float adc_v  = (float)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_2);
    const float i_meas = (adc_i - g_i_offset) * k_adc / I_SENSE_V_PER_A;
    const float vbus   = adc_v * k_adc * VBUS_DIVIDER;

    if (mc_pos_tick_next(&g_mc)) { /* 1 kHz: çıxış encoderi */
        uint16_t angle = 0u;
        if (as5047_read(&angle)) {
            g_enc_fail = 0u;
            mc_output_encoder_update(&g_mc, angle, true);
        } else if (++g_enc_fail >= ENC_FAIL_LIMIT) {
            mc_output_encoder_update(&g_mc, 0u, false);
        }
    }

    const uint16_t enc  = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    const float    duty = mc_isr(&g_mc, enc, i_meas, vbus);

    if (g_mc.mode == MC_MODE_DISABLED) {
        bridge_off();
    } else {
        bridge_set(duty);
    }

    HAL_GPIO_WritePin(DEBUG_GPIO_Port, DEBUG_Pin, GPIO_PIN_RESET);
}

/* ------------------------------------------------------------------------- */

/* main()-də, MX_*_Init() çağırışlarından sonra bir dəfə çağırın. */
void mc_port_init(void)
{
    mc_config_t cfg;
    mc_default_config(&cfg);

    /* ===== Öz motorunuzun parametrləri ===== */
    cfg.R          = 2.0f;    /* Ω   — multimetr ilə ölçün (motor dayanıqda) */
    cfg.L          = 1.0e-3f; /* H   — LCR metr və ya datasheet               */
    cfg.Kt         = 0.05f;   /* Nm/A                                         */
    cfg.J_motor    = 1.0e-5f;
    cfg.J_load     = 0.01f;
    cfg.gear_ratio = 100.0f;
    cfg.motor_cpr  = 2000; /* 500 xətt × 4 */
    cfg.out_cpr    = 16384; /* AS5047P 14-bit */
    cfg.out_zero   = 0;    /* oynaq 0°-də olanda AS5047P-nin göstərdiyi dəyər */
    cfg.i_max      = 3.0f;
    cfg.feedback   = MC_FB_DUAL;
    mc_init(&g_mc, &cfg);

    /* Periferiyalar */
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    __HAL_SPI_ENABLE(&hspi1);

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, __HAL_TIM_GET_AUTORELOAD(&htim1) / 2u);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, __HAL_TIM_GET_AUTORELOAD(&htim1) / 2u);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    bridge_off(); /* taymer işləyir (ADC triggeri üçün), körpü isə söndürülüdür */

    /* Cərəyan sensorunun sıfırını kalibrlə: körpü söndürülü, 1024 ölçmə (~50 ms) */
    float acc = 0.0f;
    HAL_ADCEx_InjectedStart(&hadc1);
    for (uint32_t k = 0u; k < 1024u; k++) {
        (void)HAL_ADCEx_InjectedPollForConversion(&hadc1, 2u);
        acc += (float)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
    }
    HAL_ADCEx_InjectedStop(&hadc1);
    g_i_offset = acc / 1024.0f;

    /* Çıxış encoderinin ilk oxunuşu: mc_enable() hizalama üçün buna ehtiyac duyur */
    uint16_t angle = 0u;
    if (as5047_read(&angle) && as5047_read(&angle)) { /* 1-ci cavab köhnə kadrdır */
        mc_output_encoder_update(&g_mc, angle, true);
    }

    HAL_ADCEx_InjectedStart_IT(&hadc1); /* idarəetmə kəsilməsi işə düşür */
}

/* Nümunə: main loop-dan istifadə (sonra bunu CAN komandaları əvəz edəcək). */
void mc_port_example(void)
{
    MC_CRITICAL(mc_enable(&g_mc, MC_MODE_POSITION));
    HAL_Delay(100);
    MC_CRITICAL(mc_set_position(&g_mc, 0.5f)); /* rad ≈ 28.6° */
}
