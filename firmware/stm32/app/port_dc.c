/*
 * port_dc.c — fırçalı DC lövhəsi: motor_ctrl nüvəsini TIM1/ADC1/TIM3/SPI2-yə bağlayır.
 *
 * İdarəetmə ISR-i = ADC1 JEOC (TIM1 zirvəsində başlayan [I, Vbus, NTC] çevrilməsinin sonu), 20 kHz:
 *   ölçmələr -> (1 kHz: çıxış encoderi, CAN RX -> can_node -> node_sys, tormoz) -> mc_isr -> körpü
 *
 * Açılışda cərəyan sensorunun sıfırı körpü söndürülü halda 2048 ölçmə ilə (~100 ms) kalibrlənir; o
 * bitənə qədər node "hazır deyil" (ENABLE rədd olunur). Sıfır nominaldan ±200 count-dan çox fərqlənsə
 * sensor xətalı sayılır (CP_SYS_ISENSE_FAIL -> DRIVER xətası). Söndürülü halda sıfır yavaşca izlənir
 * (τ ≈ 1 s, termik sürüşmə).
 */
#include <math.h>

#include "axis_dc.h"
#include "board.h"
#include "enc_spi.h"
#include "gpio.h"
#include "motor_ctrl.h"
#include "node.h"
#include "ntc.h"
#include "power_dc.h"
#include "sys.h"

#ifdef BOARD_DC

#define K_ADC         (ADC_VREF / ADC_FULL)
#define K_I           (K_ADC / I_SENSE_V_PER_A)
#define K_VBUS        (K_ADC * VBUS_DIVIDER)
#define ENC_FAIL_MAX  3u
#define CYC_PER_ISR   (SYSCLK_HZ / CTRL_HZ)
#define GATE_RESET_MS 2u

static mc_t      g_mc;
static cn_axis_t g_ax;

static float    i_off = I_OFFSET_NOMINAL;
static float    cal_acc;
static uint32_t cal_n;
static bool     cal_done, isense_ok;
static float    ntc_f; /* NTC xam dəyəri, süzgəcdən keçmiş */
static bool     ntc_init;
static uint8_t  enc_fail;
static uint32_t off_ms;  /* söndürülü olduğu müddət, ms */
static uint8_t  gate_reset;
static uint32_t isr_max, isr_over;

static const ntc_cfg_t NTC = {NTC_RPU, NTC_R0, NTC_T0, NTC_BETA, 4095u};

void port_gpio_safe(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_GPIOEEN;
    (void)RCC->AHB1ENR;
    gpio_out(BRAKE_PORT, BRAKE_PIN, 0u, GPIO_PP);     /* tormoz bağlı      */
    gpio_out(GATE_EN_PORT, GATE_EN_PIN, 0u, GPIO_PP); /* gate driver off   */
    for (uint32_t p = 8u; p <= 11u; p++) {            /* PWM: hələ giriş + pull-down */
        gpio_cfg(PWM_PORT, p, GPIO_IN, GPIO_PP, GPIO_PD, GPIO_LOW, 0u);
    }
    gpio_out(LED_PORT, LED_PIN, 0u, GPIO_PP);
    gpio_out(DBG_PORT, DBG_PIN, 0u, GPIO_PP);
}

void port_emergency_off(void)
{
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    PIN_CLR(GATE_EN_PORT, GATE_EN_PIN);
    PIN_CLR(BRAKE_PORT, BRAKE_PIN);
}

void port_core_init(void)
{
    mc_config_t c;
    mc_default_config(&c);
    c.f_isr_hz = (float)CTRL_HZ;
    c.vbus_min = BOARD_VBUS_MIN;
    c.vbus_max = BOARD_VBUS_MAX;
    c.feedback = MC_FB_DUAL;
    /* motorun parametrləri (R, L, Kt, J, reduksiya, CPR ...) CAN ilə yazılır və flash-da saxlanılır */
    mc_init(&g_mc, &c);
    axis_dc_bind(&g_ax, &g_mc);
}

const cn_axis_t *port_inner_axis(void) { return &g_ax; }
uint8_t          port_dev_type(void) { return CP_DEV_DC; }

void port_ext_fault(void *user, uint32_t bits)
{
    (void)user;
    mc_external_fault(&g_mc, bits);
}

void port_clear_hw(void *user)
{
    (void)user;
    if (bridge_brk_active()) {
        gate_reset = GATE_RESET_MS + 1u; /* gate driver-in kilidlənmiş xətası: EN-i 2 ms endir */
    }
    bridge_brk_clear();
}

void port_start(void)
{
    PIN_SET(GATE_EN_PORT, GATE_EN_PIN);
    power_dc_init(); /* bundan sonra ADC_IRQHandler 20 kHz işləyir */
}

void port_background(uint32_t ms)
{
    (void)ms;
}

/* ‰ | ISR-in növbəti triggerə çatmadığı halların sayı << 16 */
uint32_t port_isr_load(void)
{
    const uint32_t o = isr_over > 0x7FFFu ? 0x7FFFu : isr_over;
    return ((isr_max * 1000u) / CYC_PER_ISR) | (o << 16);
}
uint32_t port_isr_overrun(void) { return isr_over; }

uint32_t port_enc_errors(void)
{
    const as5047_t *a = enc_state();
    return a->n_parity + a->n_ef + a->n_mag + a->n_spi;
}

static void tick_1ms(uint16_t raw_i)
{
    /* çıxış encoderi: ardıcıl 3 uğursuz oxunuşdan sonra etibarsız (nüvə DUAL-da OUT_ENCODER xətası verir) */
    uint16_t ang;
    if (enc_read(&ang)) {
        enc_fail = 0u;
        mc_output_encoder_update(&g_mc, ang, true);
    } else if (++enc_fail >= ENC_FAIL_MAX) {
        enc_fail = ENC_FAIL_MAX;
        mc_output_encoder_update(&g_mc, 0u, false);
    }

    /* söndürülü halda cərəyan sıfırının yavaş izlənməsi (körpü bağlı, cərəyan axa bilməz) */
    const bool off = (g_mc.mode == MC_MODE_DISABLED);
    off_ms         = off ? (off_ms < 1000000u ? off_ms + 1u : off_ms) : 0u;
    if (cal_done && off_ms > 100u && fabsf((float)raw_i - i_off) < 50.0f) {
        i_off += 0.001f * ((float)raw_i - i_off);
    }

    nsys_meas_t m;
    m.vbus         = g_mc.vbus;
    m.temp_present = true;
    m.temp_ok      = ntc_temp(&NTC, (uint16_t)ntc_f, &m.temp_c);
    m.driver_fault = bridge_brk_latched() || bridge_brk_active();
    m.hw_ready     = cal_done && isense_ok;
    node_tick_1ms(&m);

    if (node_brake_release()) {
        PIN_SET(BRAKE_PORT, BRAKE_PIN);
    } else {
        PIN_CLR(BRAKE_PORT, BRAKE_PIN);
    }
    if (gate_reset > 0u) {
        gate_reset--;
        if (gate_reset > 0u) {
            PIN_CLR(GATE_EN_PORT, GATE_EN_PIN);
        } else {
            PIN_SET(GATE_EN_PORT, GATE_EN_PIN);
        }
    }
}

void ADC_IRQHandler(void)
{
    adc_jeoc_clear();
    const uint32_t t0 = sys_cycles();
    PIN_SET(DBG_PORT, DBG_PIN);

    const uint16_t raw_i = adc_i_raw();
    const float    vbus  = (float)adc_vbus_raw() * K_VBUS;
    if (!ntc_init) {
        ntc_f    = (float)adc_ntc_raw(); /* ilk tikdə "0 count = qısa qapanma" görünməsin */
        ntc_init = true;
    }
    ntc_f += 0.002f * ((float)adc_ntc_raw() - ntc_f); /* τ ≈ 25 ms */

    float i = 0.0f;
    if (!cal_done) {
        cal_acc += (float)raw_i;
        if (++cal_n >= I_CAL_SAMPLES) {
            i_off     = cal_acc / (float)cal_n;
            isense_ok = fabsf(i_off - I_OFFSET_NOMINAL) < I_OFFSET_TOL;
            cal_done  = true;
            node_set_flag(CP_SYS_ISENSE_FAIL, !isense_ok);
        }
    } else {
        i = ((float)raw_i - i_off) * K_I;
    }

    if (mc_pos_tick_next(&g_mc)) {
        tick_1ms(raw_i);
    }

    const float duty = mc_isr(&g_mc, enc_motor_raw(), i, vbus);
    if (g_mc.mode == MC_MODE_DISABLED || !cal_done) {
        bridge_off();
    } else {
        bridge_set(duty);
    }

    g_hb++;
    PIN_CLR(DBG_PORT, DBG_PIN);
    const uint32_t dt = sys_cycles() - t0;
    if (dt > isr_max) {
        isr_max = dt;
    }
    if (adc_jeoc_pending()) {
        isr_over++; /* növbəti çevrilmə artıq bitib: ISR 50 µs-ə sığmır */
    }
}

#endif /* BOARD_DC */
