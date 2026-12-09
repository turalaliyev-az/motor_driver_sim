/*
 * port_step.c — step lövhəsi: stepper_ctrl nüvəsini TIM6/TIM8/TMC2209-a bağlayır.
 *
 * İdarəetmə ISR-i = TIM6 update, 20 kHz:
 *   (1 kHz: çıxış encoderi, Vbus/NTC, CAN -> can_node -> node_sys) -> sc_isr -> hədəf mikroaddım
 *   -> "çıxarılmış" sayğacla fərq -> bu 50 µs-də TIM8 ilə n STEP impulsu (paket ≤ 30 µs-də bitir: pəncərənin
 *   60%-i, ISR-in gecikməsi ilə belə növbəti paketlə üst-üstə düşmür).
 *
 * TMC2209 UART ilə konfiqurasiya olunur (əsas döngü): GCONF, CHOPCONF (mikroaddım), IHOLD_IRUN (cərəyan).
 * Hər yazı IFCNT sayğacı ilə təsdiqlənir. Sürücü hər 20 ms sorğulanır: GSTAT.reset (VM qidası kəsilib-gəlib,
 * registrlər itib) -> yenidən konfiqurasiya, aktiv halda olubsa DRIVER xətası (açıq döngüdə mövqe itib);
 * DRV_STATUS-da ot/s2g/s2vs -> DRIVER xətası; 3 ardıcıl cavabsızlıq -> CP_SYS_DRV_COMM.
 * Söndürülü halda impuls sayğacı hədəfə bərabər saxlanılır: aktivləşəndə sıçrayış olmur.
 */
#include <math.h>

#include "axis_stepper.h"
#include "board.h"
#include "enc_spi.h"
#include "gpio.h"
#include "node.h"
#include "ntc.h"
#include "power_step.h"
#include "stepper_ctrl.h"
#include "sys.h"
#include "tmc2209.h"

#ifdef BOARD_STEP

#define K_VBUS       (ADC_VREF / ADC_FULL * VBUS_DIVIDER)
#define ENC_FAIL_MAX 3u
#define CYC_PER_ISR  (SYSCLK_HZ / CTRL_HZ)
/* TIM8: 8400 tik = 50 µs. Paket ISR-in ortasında (≤ ~20 µs gecikmə ilə) başlayır, ona görə planlayıcıya
 * pəncərənin 60%-i verilir (o özü bunun 90%-ni istifadə edir): paket növbəti ISR-dən əvvəl bitir.
 * Maksimum: ~94 impuls / 50 µs = 1.9 M mikroaddım/s. */
#define WINDOW_TICKS ((TIM_APB2_HZ / CTRL_HZ) * 3u / 5u)
#define POLL_MS      20u

static sc_t      g_sc;
static cn_axis_t g_ax;

static int32_t  emitted;   /* sürücüyə göndərilmiş mikroaddımların cəmi */
static bool     dir_pos = true;
static uint8_t  enc_fail;
static float    ntc_f, vbus_f;
static bool     adc_init;
static uint32_t isr_max, isr_over, burst_over;

/* ISR <-> əsas döngü */
static volatile bool    cfg_dirty = true; /* sürücü yenidən konfiqurasiya olunmalıdır */
static volatile bool    drv_ok;           /* son konfiqurasiya təsdiqləndi           */
static volatile bool    drv_err;          /* DRV_STATUS / GSTAT xətası (latch)        */
static volatile bool    drv_comm_bad;
static volatile bool    clear_req;
static volatile int32_t applied_usteps;
static volatile float   applied_irun;

static const ntc_cfg_t NTC = {NTC_RPU, NTC_R0, NTC_T0, NTC_BETA, 4095u};

void port_gpio_safe(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIODEN;
    (void)RCC->AHB1ENR;
    gpio_out(STEP_PORT, EN_PIN, 1u, GPIO_PP); /* sürücü söndürülü */
    gpio_cfg(STEP_PORT, STEP_PIN, GPIO_IN, GPIO_PP, GPIO_PD, GPIO_LOW, 0u);
    gpio_out(LED_PORT, LED_PIN, 0u, GPIO_PP);
    gpio_out(DBG_PORT, DBG_PIN, 0u, GPIO_PP);
}

void port_emergency_off(void)
{
    PIN_SET(STEP_PORT, EN_PIN);
    TIM8->CR1 &= ~TIM_CR1_CEN;
}

void port_core_init(void)
{
    sc_config_t c;
    sc_default_config(&c);
    c.f_isr_hz = (float)CTRL_HZ;
    c.feedback = SC_FB_OPEN; /* çıxış encoderi varsa CP_PAR_FEEDBACK = 2 */
    sc_init(&g_sc, &c);
    axis_stepper_bind(&g_ax, &g_sc);
}

const cn_axis_t *port_inner_axis(void) { return &g_ax; }
uint8_t          port_dev_type(void) { return CP_DEV_STEPPER; }

void port_ext_fault(void *user, uint32_t bits)
{
    (void)user;
    sc_external_fault(&g_sc, bits);
}

void port_clear_hw(void *user)
{
    (void)user;
    clear_req = true; /* əsas döngü GSTAT-ı təmizləyir, sonra latch düşür */
}

void port_start(void)
{
    power_step_init(); /* bundan sonra TIM6_DAC_IRQHandler 20 kHz işləyir */
}

uint32_t port_isr_load(void)
{
    const uint32_t o = (isr_over + burst_over) > 0x7FFFu ? 0x7FFFu : (isr_over + burst_over);
    return ((isr_max * 1000u) / CYC_PER_ISR) | (o << 16);
}
uint32_t port_isr_overrun(void) { return isr_over + burst_over; }

uint32_t port_enc_errors(void)
{
    const as5047_t *a = enc_state();
    return a->n_parity + a->n_ef + a->n_mag + a->n_spi;
}

/* ---- əsas döngü: TMC2209 ---- */

static bool tmc_configure(int32_t usteps, float irun)
{
    const uint8_t mres = tmc_mres(usteps);
    uint8_t       cs;
    bool          vsense;
    uint32_t      cnt0, cnt1, g;
    if (mres == 0xFFu) {
        return false;
    }
    (void)tmc_current(irun, TMC_RSENSE, &cs, &vsense);
    if (!tmc_uart_read(TMC_IFCNT, &cnt0)) {
        return false;
    }
    /* IHOLD = IRUN: dayanmada moment azalmasın (oynaqda qravitasiya var) */
    if (!tmc_uart_write(TMC_GCONF, TMC_GCONF_VALUE) || !tmc_uart_write(TMC_CHOPCONF, tmc_chopconf(mres, vsense)) ||
        !tmc_uart_write(TMC_IHOLD_IRUN, tmc_ihold_irun(cs, cs, 6u)) || !tmc_uart_write(TMC_GSTAT, 0x7u)) {
        return false;
    }
    if (!tmc_uart_read(TMC_IFCNT, &cnt1) || ((cnt1 - cnt0) & 0xFFu) != 4u) {
        return false; /* yazıların hamısı qəbul edilməyib (CRC/ünvan) */
    }
    return tmc_uart_read(TMC_GCONF, &g) && (g & 0x3FFu) == TMC_GCONF_VALUE;
}

void port_background(uint32_t ms)
{
    static uint32_t next_poll;
    static uint8_t  fails;

    if (cfg_dirty && !g_sc.enabled) {
        const int32_t us = g_sc.cfg.microsteps;
        const float   ir = g_sc.cfg.i_run;
        const bool    ok = tmc_configure(us, ir);
        drv_ok           = ok;
        if (ok) {
            applied_usteps = us;
            applied_irun   = ir;
            cfg_dirty      = false;
            fails          = 0u;
            drv_comm_bad   = false;
        } else if (fails < 255u) {
            fails++;
        }
        if (fails >= 3u) {
            drv_comm_bad = true;
        }
        next_poll = ms + POLL_MS;
        return;
    }
    if ((int32_t)(ms - next_poll) < 0) {
        return;
    }
    next_poll = ms + POLL_MS;

    uint32_t gstat, drv;
    if (!tmc_uart_read(TMC_GSTAT, &gstat) || !tmc_uart_read(TMC_DRV_STATUS, &drv)) {
        if (++fails >= 3u) {
            drv_comm_bad = true;
            drv_ok       = false;
            cfg_dirty    = true; /* əlaqə gələndə yenidən konfiqurasiya */
        }
        return;
    }
    fails        = 0u;
    drv_comm_bad = false;
    if ((gstat & 0x1u) != 0u) { /* reset: VM kəsilib, registrlər default-a qayıdıb */
        if (g_sc.enabled) {
            drv_err = true;
        }
        drv_ok    = false;
        cfg_dirty = true;
        return;
    }
    if ((gstat & 0x6u) != 0u || (drv & TMC_DRV_ERR_MASK) != 0u) {
        drv_err = true; /* drv_err / uv_cp, ot, s2g, s2vs */
    }
    if (clear_req) {
        clear_req = false;
        if ((drv & TMC_DRV_ERR_MASK) == 0u && tmc_uart_write(TMC_GSTAT, 0x7u)) {
            drv_err = false;
        }
    }
}

/* ---- idarəetmə ISR-i ---- */

static void tick_1ms(void)
{
    uint16_t ang;
    if (enc_read(&ang)) {
        enc_fail = 0u;
        sc_output_encoder_update(&g_sc, ang, true);
    } else if (++enc_fail >= ENC_FAIL_MAX) {
        enc_fail = ENC_FAIL_MAX;
        sc_output_encoder_update(&g_sc, 0u, false);
    }

    /* Vbus/NTC: əvvəlki tikdə başladılan çevrilmənin nəticəsi, sonra yenisi */
    const float v = (float)adc_step_vbus() * K_VBUS;
    const float t = (float)adc_step_ntc();
    if (!adc_init) {
        vbus_f   = v;
        ntc_f    = t;
        adc_init = true;
    }
    vbus_f += 0.5f * (v - vbus_f);
    ntc_f += 0.04f * (t - ntc_f); /* τ ≈ 25 ms */
    adc_step_start();

    /* parametr dəyişibsə (söndürülü halda) sürücü yenidən yazılmalıdır */
    if (g_sc.cfg.microsteps != applied_usteps || g_sc.cfg.i_run != applied_irun) {
        cfg_dirty = true;
    }
    node_set_flag(CP_SYS_DRV_COMM, drv_comm_bad);

    nsys_meas_t m;
    m.vbus         = vbus_f;
    m.temp_present = true;
    m.temp_ok      = ntc_temp(&NTC, (uint16_t)ntc_f, &m.temp_c);
    m.driver_fault = step_diag() || drv_err;
    m.hw_ready     = drv_ok && !cfg_dirty && adc_init;
    node_tick_1ms(&m);
}

void TIM6_DAC_IRQHandler(void)
{
    TIM6->SR = ~TIM_SR_UIF;
    const uint32_t t0 = sys_cycles();
    PIN_SET(DBG_PORT, DBG_PIN);

    if (sc_pos_tick_next(&g_sc)) {
        tick_1ms();
    }

    const int32_t target = sc_isr(&g_sc);
    if (!g_sc.enabled) {
        step_driver_enable(false);
        if (!step_busy()) {
            emitted = target;
        }
    } else {
        step_driver_enable(true);
        if (step_busy()) {
            burst_over++; /* əvvəlki paket bitməyib: qalıq növbəti pəncərəyə qalır */
        } else {
            const int32_t delta = target - emitted;
            if (delta != 0) {
                const bool pos = delta > 0;
                if (pos != dir_pos) {
                    step_dir(pos); /* ilk STEP kənarı ≥ 143 ns sonra: TMC2209 tDSU = 20 ns */
                    dir_pos = pos;
                }
                step_burst_t   b;
                const uint32_t mag = (uint32_t)(pos ? delta : -delta);
                const uint16_t n   = step_plan(mag, WINDOW_TICKS, STEP_MIN_PERIOD, STEP_MIN_HIGH, &b);
                if (n > 0u) {
                    step_launch(&b);
                    emitted += pos ? (int32_t)n : -(int32_t)n;
                }
            }
        }
    }

    g_hb++;
    PIN_CLR(DBG_PORT, DBG_PIN);
    const uint32_t dt = sys_cycles() - t0;
    if (dt > isr_max) {
        isr_max = dt;
    }
    if ((TIM6->SR & TIM_SR_UIF) != 0u) {
        isr_over++;
    }
}

#endif /* BOARD_STEP */
