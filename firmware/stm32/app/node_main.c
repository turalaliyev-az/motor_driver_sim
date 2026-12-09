/*
 * node_main.c — node firmware-inin ümumi hissəsi (DC və step lövhələri üçün eyni).
 *
 * Açılış ardıcıllığı (hər addımın səbəbi şərhdədir):
 *   1. güc çıxışları təhlükəsiz vəziyyətə (tormoz bağlı, gate driver / TMC söndürülü)
 *   2. saat 168 MHz (HSE yoxdursa HSI: CAN dəqiqliyi çatmır -> ENABLE bloklanır)
 *   3. reset səbəbi + qəza qeydi, IWDG (10 ms), BOR səviyyə 3, fault istisnaları, /0 tutma
 *   4. nüvə default konfiqurasiya ilə; flash-dakı parametrlər üstünə yazılır; ehtiyat sektor silinir
 *   5. CAN: loopback özünü yoxlama, sonra normal rejim (filtrlər node ID-yə görə)
 *   6. periferiyalar + idarəetmə ISR-i; əsas döngü
 */
#include <stddef.h>

#include "board.h"
#include "can_bx.h"
#include "enc_spi.h"
#include "flash_f4.h"
#include "node.h"
#include "param_store.h"
#include "sys.h"

volatile uint32_t g_hb;

static cn_node_t       g_cn;
static nsys_t          g_ns;
static ps_t            g_ps;
static ps_flash_t      g_fl;
static volatile uint32_t g_ms;
static volatile uint32_t g_stack_free;

static void cn_send(void *user, const cp_frame_t *f)
{
    (void)user;
    (void)can_send(f);
}

void node_tick_1ms(const nsys_meas_t *m)
{
    cp_frame_t f;
    /* bir tikdə ən çox 32 çərçivə: 1 Mbit/s-də 1 ms-ə ~9-dan çox sığmır, sərhəd yalnız qoruma üçündür */
    for (unsigned k = 0u; k < 32u && can_recv(&f); k++) {
        cn_rx(&g_cn, &f);
    }
    cn_tick_1ms(&g_cn);
    nsys_tick_1ms(&g_ns, m);
    g_ms++;
}

bool node_brake_release(void)
{
    return nsys_brake_release(&g_ns);
}

void node_set_flag(uint32_t flag, bool on)
{
    nsys_set_flag(&g_ns, flag, on);
}

static bool read_param(void *user, uint8_t id, int32_t *v)
{
    (void)user;
    can_stats_t cs;
    switch (id) {
    case CP_PAR_ISR_LOAD:   *v = (int32_t)port_isr_load(); return true;
    case CP_PAR_CAN_ERR:    *v = (int32_t)can_err_word(); return true;
    case CP_PAR_RX_DROP:
        can_get_stats(&cs);
        *v = (int32_t)(cs.rx_drop + cs.fifo_ovr + cs.tx_drop);
        return true;
    case CP_PAR_STACK_FREE: *v = (int32_t)g_stack_free; return true;
    case CP_PAR_ENC_ERR:    *v = (int32_t)port_enc_errors(); return true;
    default:                return false;
    }
}

int main(void)
{
    port_gpio_safe();
    const bool hse = sys_clock_init();
    sys_dwt_init();

    uint32_t       crash_pc = 0u;
    const uint32_t rst      = sys_reset_cause(&crash_pc);
    sys_iwdg_start();
    (void)flash_ensure_bor3();

    /* ayrı fault işləyiciləri (HardFault-a yığılmasın), sıfıra bölmə və düzlənməmiş giriş xəta olsun */
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;
    SCB->CCR |= SCB_CCR_DIV_0_TRP_Msk;
    NVIC_SetPriorityGrouping(0u); /* 4 bit preemption prioriteti */

    /* ---- nüvə + node_sys + parametrlər ---- */
    port_core_init();
#ifdef BOARD_DC
    const nsys_config_t nc = {
        .dev_type = CP_DEV_DC, .node_id_default = NODE_ID_DEFAULT, .has_brake = true,
        .brake_release_ms = BRAKE_RELEASE_MS, .brake_engage_ms = BRAKE_ENGAGE_MS,
        .temp_max = BOARD_TEMP_MAX, .temp_hyst = 10.0f,
        .vbus_min = 0.0f, .vbus_max = 0.0f, /* DC: nüvə özü 20 kHz-də yoxlayır */
        .persist = NSYS_PERSIST_DC, .n_persist = 0u, .fw_version = FW_VERSION,
    };
#else
    const nsys_config_t nc = {
        .dev_type = CP_DEV_STEPPER, .node_id_default = NODE_ID_DEFAULT, .has_brake = false,
        .brake_release_ms = 0u, .brake_engage_ms = 0u,
        .temp_max = BOARD_TEMP_MAX, .temp_hyst = 10.0f,
        .vbus_min = BOARD_VBUS_MIN, .vbus_max = BOARD_VBUS_MAX,
        .persist = NSYS_PERSIST_STEP, .n_persist = 0u, .fw_version = FW_VERSION,
    };
#endif
    nsys_config_t cfg = nc;
#ifdef BOARD_DC
    cfg.n_persist = NSYS_N_PERSIST_DC;
#else
    cfg.n_persist = NSYS_N_PERSIST_STEP;
#endif
    const nsys_port_t np = {NULL, port_ext_fault, port_clear_hw, read_param};
    nsys_init(&g_ns, &cfg, &np, port_inner_axis());

    flash_store_init(&g_fl);
    (void)ps_open(&g_ps, &g_fl);
    uint32_t        n_words = 0u;
    const uint32_t *rec     = ps_data(&g_ps, &n_words);
    (void)nsys_load(&g_ns, rec, n_words);
    sys_iwdg_kick();
    if (!ps_prepare_spare(&g_ps)) { /* lazım olsa ~0.25 s silmə, IWDG RAM döngüsündə yenilənir */
        nsys_set_flag(&g_ns, CP_SYS_STORE_ERR, true);
    }
    nsys_set_boot_info(&g_ns, rst, crash_pc);
    nsys_set_flag(&g_ns, CP_SYS_HSE_FAIL, !hse);

    /* ---- CAN ---- */
    sys_iwdg_kick();
    nsys_set_flag(&g_ns, CP_SYS_CAN_SELFTEST, !can_selftest(APB1_HZ, CAN_BITRATE));
    sys_iwdg_kick();
    const uint8_t  id     = nsys_node_id(&g_ns);
    const uint16_t ids[4] = {CP_ID(CP_FUNC_ESTOP, 0u), CP_ID(CP_FUNC_STREAM, cp_stream_group(id)),
                             CP_ID(CP_FUNC_CMD, id), CP_ID(CP_FUNC_PREQ, id)};
    (void)can_init(APB1_HZ, CAN_BITRATE, ids); /* bus yoxdursa da davam: qoşulanda özü sinxronlaşır */
    cn_init(&g_cn, id, nsys_axis(&g_ns), cn_send, NULL);
    nsys_attach(&g_ns, &g_cn);
    sys_iwdg_kick();

    /* ---- periferiyalar və idarəetmə ---- */
    enc_init();
    port_start();

    uint32_t last_hb = g_hb, next_stack = 0u, next_led = 0u;
    bool     led     = false;
    for (;;) {
        /* IWDG yalnız idarəetmə ISR-i işləyirsə yenilənir: ISR və ya əsas döngü donsa ~10 ms-də reset */
        const uint32_t hb = g_hb;
        if (hb != last_hb) {
            last_hb = hb;
            sys_iwdg_kick();
        }

        const uint32_t *pl;
        uint32_t        pn;
        if (nsys_save_take(&g_ns, &pl, &pn)) {
            nsys_save_done(&g_ns, ps_save(&g_ps, pl, pn));
        }
        if (nsys_reboot_due(&g_ns)) {
            port_emergency_off();
            NVIC_SystemReset();
        }

        const uint32_t ms = g_ms;
        port_background(ms);

        if ((int32_t)(ms - next_stack) >= 0) {
            g_stack_free = sys_stack_free();
            next_stack   = ms + 1000u;
        }
        /* LED: söndürülü 1 Hz, aktiv daim yanır, xəta 5 Hz, hazır deyil 0.5 Hz */
        if ((int32_t)(ms - next_led) >= 0) {
            const cn_axis_t *a = nsys_axis(&g_ns);
            uint32_t         period;
            if (a->fault(a->ctx) != 0u) {
                period = 100u;
            } else if (a->is_enabled(a->ctx)) {
                period = 0u;
            } else if ((g_ns.sys_flags & CP_SYS_NOT_READY) != 0u || !g_ns.meas.hw_ready) {
                period = 1000u;
            } else {
                period = 500u;
            }
            led = (period == 0u) ? true : !led;
            if (led) {
                PIN_SET(LED_PORT, LED_PIN);
            } else {
                PIN_CLR(LED_PORT, LED_PIN);
            }
            next_led = ms + (period == 0u ? 50u : period);
        }
        __WFI();
    }
}
