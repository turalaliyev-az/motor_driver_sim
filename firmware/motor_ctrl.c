/*
 * motor_ctrl.c — bax: motor_ctrl.h
 *
 */
#include "motor_ctrl.h"
#include "traj.h"

#include <math.h>
#include <string.h>

#define MC_TWO_PI 6.28318530718f
#define MC_DEG    0.01745329252f

static inline float clampf(float x, float lim)
{
    return (x > lim) ? lim : ((x < -lim) ? -lim : x);
}

/* Fərqi [-cpr/2, cpr/2) aralığına sal (encoder sıfırdan keçəndə). */
static inline int32_t wrap_half(int32_t d, int32_t cpr)
{
    if (d >= cpr / 2) {
        d -= cpr;
    } else if (d < -(cpr / 2)) {
        d += cpr;
    }
    return d;
}

static void mc_fault(mc_t *m, uint32_t f)
{
    mci_stop(m, (f & MC_FAULT_OVERCURRENT) != 0u ? (uint8_t)MCI_E_CURRENT : (uint8_t)MCI_E_ABORT);
    m->fault |= f;
    m->mode   = MC_MODE_DISABLED;
    m->duty   = 0.0f;
    m->v_out  = 0.0f;
    m->i_ref  = 0.0f;
    m->ci     = 0.0f;
    m->vi     = 0.0f;
}

/* ------------------------------------------------------------------------- */

void mc_default_config(mc_config_t *c)
{
    memset(c, 0, sizeof *c);
    c->f_isr_hz = 20000.0f;
    c->vel_div  = 4u;  /* 5 kHz */
    c->pos_div  = 20u; /* 1 kHz */

    c->R          = 2.0f;
    c->L          = 1.0e-3f;
    c->Kt         = 0.05f;
    c->J_motor    = 1.0e-5f;
    c->J_load     = 0.01f;
    c->gear_ratio = 100.0f;
    c->motor_cpr  = 2000;
    c->out_cpr    = 16384;
    c->out_zero   = 0;
    c->motor_dir  = 1;
    c->out_dir    = 1;

    c->i_max             = 3.0f;
    c->i_trip            = 6.0f;
    c->duty_max          = 0.95f;
    c->vbus_min          = 8.0f;
    c->vbus_max          = 0.0f; /* söndürülüb: lövhə konfiqurasiyası verir */
    c->vel_max           = 90.0f * MC_DEG;
    c->acc_max           = 360.0f * MC_DEG;
    c->acc_stop          = 720.0f * MC_DEG;
    c->pos_min           = -180.0f * MC_DEG;
    c->pos_max           = 180.0f * MC_DEG;
    c->following_err_max = 5.0f * MC_DEG;
    c->corr_max          = 5.0f * MC_DEG;

    c->bw_current_hz  = 1000.0f;
    c->bw_velocity_hz = 50.0f;
    c->bw_observer_hz = 300.0f;
    c->bw_position_hz = 10.0f;
    c->bw_corr_hz     = 2.0f;

    c->backlash = 0.0f; /* söndürülüb: node konfiqurasiyası və ya CP_PAR_BACKLASH ilə */
    c->bl_learn = 0.7f;

    c->feedback = MC_FB_DUAL;
}

void mc_init(mc_t *m, const mc_config_t *cfg)
{
    memset(m, 0, sizeof *m);
    m->cfg = *cfg;

    mc_config_t *c = &m->cfg;
    if (c->vel_div == 0u) {
        c->vel_div = 1u;
    }
    if (c->pos_div < c->vel_div || (c->pos_div % c->vel_div) != 0u) {
        c->pos_div = c->vel_div * ((c->pos_div / c->vel_div) + 1u);
    }
    if (c->vbus_min < 1.0f) {
        c->vbus_min = 1.0f; /* mc_isr() vbus-a bölür */
    }

    m->ts_isr        = 1.0f / c->f_isr_hz;
    m->ts_vel        = m->ts_isr * (float)c->vel_div;
    m->ts_pos        = m->ts_isr * (float)c->pos_div;
    m->rad_per_cnt_m = MC_TWO_PI / (float)c->motor_cpr;
    m->rad_per_cnt_o = MC_TWO_PI / (float)c->out_cpr;
    m->mode          = MC_MODE_DISABLED;

    mc_compute_gains(m);
    mc_backlash_setup(m);
}

bool mc_reconfigure(mc_t *m)
{
    if (m->mode != MC_MODE_DISABLED) {
        return false;
    }
    mc_config_t    c     = m->cfg;
    const uint32_t fault = m->fault;
    /* identifikasiyanın ayarları və nəticəsi itməsin (tətbiq etmək parametr yazısıdır). Bütöv mci_t ~1 KB-dır
     * (işçi buferlər): onu stekə kopyalamaq ən pis stek yolunu ikiqat artırırdı */
    const mci_config_t icfg  = m->id.cfg;
    const mci_result_t ires  = m->id.res;
    const uint8_t      ist   = m->id.state;
    const uint8_t      ierr  = m->id.err;
    const uint8_t      iprog = m->id.progress;
    if (m->bl.b0 > 0.0f) {
        c.backlash = m->bl.b_est; /* öyrənilmiş təxmin itməsin */
    }
    mc_init(m, &c);
    m->fault       = fault;
    m->id.cfg      = icfg;
    m->id.res      = ires;
    m->id.state    = ist;
    m->id.err      = ierr;
    m->id.progress = iprog;
    return true;
}

void mc_backlash_setup(mc_t *m)
{
    const mc_config_t *c = &m->cfg;
    bl_init(&m->bl, c->backlash, c->bl_learn);
    /* Yük göstəricisi = ölçülən motor cərəyanı. Sürtünmənin başlanğıc təxmini i_max-ın 5%-i (sonra öyrənilir),
     * səs-küy həddi 2%. "Saxla" yalnız daimi yük 1.5·f̂ + 15%·i_max-dan böyük olanda: səhv saxlama ağır yükdə
     * yellənmə yaradır, səhv çevirməni isə yoxlama ucuz düzəldir. Ətalət payı: (J_yük + J_m·N²)/(Kt·N). */
    const float n = c->gear_ratio;
    bl_set_load(&m->bl, 0.05f * c->i_max, 0.02f * c->i_max, 0.15f * c->i_max,
                (c->J_load + c->J_motor * n * n) / (c->Kt * n));
    /* yoxlama həddi: boşluğun 10%-i, amma çıxış encoderinin 4 LSB-sindən az deyil (səs-küy) */
    m->bl.probe_thr = fmaxf(0.1f * m->bl.b0, 4.0f * m->rad_per_cnt_o);
}

/*
 * Gainlər istənilən bandwidth-dən və motor parametrlərindən hesablanır.
 * "Universal" sürücünün əsası budur: yeni motor üçün yalnız R, L, Kt, J,
 * reduksiya və CPR dəyişir, gainlər avtomatik uyğunlaşır.
 */
void mc_compute_gains(mc_t *m)
{
    const mc_config_t *c = &m->cfg;

    const float wc = MC_TWO_PI * c->bw_current_hz;
    m->kp_i        = c->L * wc;
    m->ki_i        = c->R * wc;

    const float n2    = c->gear_ratio * c->gear_ratio;
    const float j_eff = c->J_motor + c->J_load / n2;
    const float wv    = MC_TWO_PI * c->bw_velocity_hz;
    m->kp_v           = j_eff * wv / c->Kt;
    m->ki_v           = m->kp_v * wv / 4.0f;

    const float wo = MC_TWO_PI * c->bw_observer_hz;
    m->kp_o        = 2.0f * wo;
    m->ki_o        = wo * wo;

    m->kp_p   = MC_TWO_PI * c->bw_position_hz;
    m->k_corr = MC_TWO_PI * c->bw_corr_hz;
}

/* ------------------------------------------------------------------------- */

float mc_get_position(const mc_t *m)
{
    if (m->cfg.feedback != MC_FB_MOTOR && m->out_valid) {
        return m->pos_out;
    }
    return m->pos_motor;
}

void mc_enable(mc_t *m, mc_mode_t mode)
{
    if (m->fault != 0u || mode == MC_MODE_DISABLED || mode == MC_MODE_IDENT || m->mode == MC_MODE_IDENT) {
        return;
    }
    if (m->cfg.feedback != MC_FB_MOTOR && !m->out_valid) {
        mc_fault(m, MC_FAULT_OUT_ENCODER);
        return;
    }

    /* Motor encoderini çıxış encoderinə hizala: çıxış encoderi "homing" rolunu oynayır. */
    m->m_ref_count = m->m_count;
    m->m_ref_pos   = m->out_valid ? m->pos_out : 0.0f;
    m->pos_motor   = m->m_ref_pos;

    m->ci      = 0.0f;
    m->vi      = 0.0f;
    m->corr    = 0.0f;
    bl_reset(&m->bl);
    m->i_ref   = 0.0f;
    m->vel_ref = 0.0f;
    m->sp_pos  = mc_get_position(m);
    m->sp_vel  = 0.0f;
    m->target  = m->sp_pos;
    m->vel_cmd   = 0.0f;
    m->cur_cmd   = 0.0f;
    m->streaming = false;
    m->stopping  = false;
    m->mode      = mode;
}

void mc_disable(mc_t *m)
{
    mci_stop(m, MCI_E_ABORT);
    m->streaming = false;
    m->stopping  = false;
    m->mode  = MC_MODE_DISABLED;
    m->duty  = 0.0f;
    m->v_out = 0.0f;
    m->i_ref = 0.0f;
    m->ci    = 0.0f;
    m->vi    = 0.0f;
}

void mc_external_fault(mc_t *m, uint32_t bits)
{
    if (bits != 0u) {
        mc_fault(m, bits);
    }
}

void mc_clear_faults(mc_t *m)
{
    if (m->mode == MC_MODE_DISABLED) {
        m->fault = 0u;
    }
}

void mc_set_position(mc_t *m, float pos_rad)
{
    if (pos_rad < m->cfg.pos_min) {
        pos_rad = m->cfg.pos_min;
    }
    if (pos_rad > m->cfg.pos_max) {
        pos_rad = m->cfg.pos_max;
    }
    m->streaming = false;
    m->stopping  = false;
    m->target    = pos_rad;
}

void mc_set_stream(mc_t *m, float pos_rad, float vel_rad_s)
{
    if (pos_rad <= m->cfg.pos_min) {
        pos_rad   = m->cfg.pos_min;
        vel_rad_s = 0.0f;
    } else if (pos_rad >= m->cfg.pos_max) {
        pos_rad   = m->cfg.pos_max;
        vel_rad_s = 0.0f;
    }
    m->st_pos    = pos_rad;
    m->st_vel    = vel_rad_s;
    m->streaming = true;
    m->stopping  = false;
}

void mc_quick_stop(mc_t *m)
{
    float t = traj_stop_point(m->sp_pos, m->sp_vel, m->cfg.acc_stop);
    if (t < m->cfg.pos_min) {
        t = m->cfg.pos_min;
    }
    if (t > m->cfg.pos_max) {
        t = m->cfg.pos_max;
    }
    m->streaming = false;
    m->stopping  = true;
    m->target    = t;
}

void mc_set_velocity(mc_t *m, float vel_rad_s)
{
    m->vel_cmd = clampf(vel_rad_s, m->cfg.vel_max);
}

void mc_set_current(mc_t *m, float amps)
{
    m->cur_cmd = clampf(amps, m->cfg.i_max);
}

/* ------------------------------------------------------------------------- */

void mc_output_encoder_update(mc_t *m, uint16_t raw, bool valid)
{
    const mc_config_t *c = &m->cfg;
    if (!valid) {
        m->out_valid = false;
        return;
    }

    const int32_t r = (int32_t)raw % c->out_cpr;
    if (!m->o_init) {
        /* İlk oxunuş: sıfıra görə [-180°, 180°) aralığına yerləşdir. */
        m->o_count = c->out_zero + wrap_half(r - c->out_zero, c->out_cpr);
        m->o_init  = true;
    } else {
        /* Sonrakılar: çox-dövrlü izləmə (360°-dən keçəndə sıçrayış olmasın). */
        m->o_count += wrap_half(r - (int32_t)m->o_last_raw, c->out_cpr);
    }
    m->o_last_raw = (uint16_t)r;
    m->pos_out    = (float)((m->o_count - c->out_zero) * c->out_dir) * m->rad_per_cnt_o;
    m->out_valid  = true;
}

bool mc_pos_tick_next(const mc_t *m)
{
    return m->tick == 0u;
}

static void position_loop(mc_t *m)
{
    const mc_config_t *c = &m->cfg;

    if (m->streaming) {
        m->sp_pos = m->st_pos;
        m->sp_vel = m->st_vel;
        m->target = m->st_pos;
    } else {
        const float acc = m->stopping ? c->acc_stop : c->acc_max;
        if (traj_step(&m->sp_pos, &m->sp_vel, m->target, c->vel_max, acc, m->ts_pos)) {
            m->stopping = false;
        }
    }

    if (c->feedback != MC_FB_MOTOR && !m->out_valid) {
        mc_fault(m, MC_FAULT_OUT_ENCODER);
        return;
    }

    float e;
    switch (c->feedback) {
    case MC_FB_OUTPUT:
        e = m->sp_pos - m->pos_out;
        break;
    case MC_FB_DUAL:
        /* Çıxış xətası yavaş inteqrallanır və motor hədəfinə əlavə olunur.
         * Beləcə boşluq və reduktor xətası aradan qalxır, amma sərt döngü
         * boşluğun içində qalmır, ona görə də yellənmə yaranmır. */
        {
            /* Boşluq kompensasiyası ilə: LSB-dən kiçik xəta inteqrallanmır. Dayanmada yük sürtünmə ilə
             * ilişib qalır, encoderin LSB-dən kiçik meyli isə corr-u durmadan sürüşdürür və motor
             * boşluğun ortasına gedir: növbəti dönüşdə ofset kontakta zərbə ilə dəyər. */
            float eo = m->sp_pos - m->pos_out;
            if (m->bl.b0 > 0.0f) {
                const float db = 0.6f * m->rad_per_cnt_o;
                eo             = (eo > db) ? eo - db : ((eo < -db) ? eo + db : 0.0f);
            }
            m->corr += m->k_corr * eo * m->ts_pos;
        }
        if (fabsf(m->corr) > c->corr_max) {
            mc_fault(m, MC_FAULT_CORR_LIMIT);
            return;
        }
        {
            const float oe = m->pos_out - m->sp_pos;
            e = m->sp_pos + m->corr + bl_step(&m->bl, m->sp_pos, &m->corr, &oe, m->i_meas, m->ts_pos) - m->pos_motor;
        }
        break;
    case MC_FB_MOTOR:
    default:
        e = m->sp_pos + bl_step(&m->bl, m->sp_pos, NULL, NULL, m->i_meas, m->ts_pos) - m->pos_motor;
        break;
    }

    if (fabsf(m->sp_pos - mc_get_position(m)) > c->following_err_max) {
        mc_fault(m, MC_FAULT_FOLLOWING);
        return;
    }

    /* off-un keçid sürəti də feedforward-dur: motor boşluğu gecikmədən keçir */
    const float ff = m->sp_vel + (c->feedback == MC_FB_OUTPUT ? 0.0f : m->bl.off_vel);
    m->vel_ref     = c->gear_ratio * (m->kp_p * e + ff);
}

static void velocity_loop(mc_t *m)
{
    const mc_config_t *c = &m->cfg;

    if (m->mode == MC_MODE_VELOCITY) {
        m->sp_vel += clampf(m->vel_cmd - m->sp_vel, c->acc_max * m->ts_vel);
        m->vel_ref = c->gear_ratio * m->sp_vel;
    }

    /* Anti-windup (şərti inteqrallama): çıxış doyubsa və xəta onu daha da doydurursa, inteqrallama.
     * Onsuz ağır yük boşluqda zərbə vuranda (cərəyan i_max-da) vi da i_max-a yığılır, zərbədən sonra
     * motor hədəfini keçir və yükü geri atır: dayanmada boşluq daxilində öz-özünə yellənmə. */
    const float ew = m->vel_ref - m->vel_motor;
    const float u  = m->kp_v * ew + m->vi;
    if (!((u >= c->i_max && ew > 0.0f) || (u <= -c->i_max && ew < 0.0f))) {
        m->vi = clampf(m->vi + m->ki_v * ew * m->ts_vel, c->i_max);
    }
    m->i_ref = clampf(m->kp_v * ew + m->vi, c->i_max);
}

static void current_loop(mc_t *m)
{
    const mc_config_t *c = &m->cfg;

    const float ei     = m->i_ref - m->i_meas;
    const float ci_new = m->ci + m->ki_i * ei * m->ts_isr;
    const float u      = m->kp_i * ei + ci_new + c->Kt * m->vel_motor; /* + əks-EMF */
    const float u_max  = c->duty_max * m->vbus;

    if (fabsf(u) <= u_max) {
        m->ci = ci_new; /* anti-windup: doyma zamanı inteqrallama */
    }
    m->v_out = clampf(u, u_max);
    m->duty  = m->v_out / m->vbus;
}

float mc_isr(mc_t *m, uint16_t motor_enc_raw, float i_meas, float vbus)
{
    const mc_config_t *c = &m->cfg;

    const uint32_t phase    = m->tick;
    const bool     pos_tick = (phase == 0u);
    const bool     vel_tick = (phase % c->vel_div) == 0u;
    m->tick                 = (phase + 1u >= c->pos_div) ? 0u : phase + 1u;

    m->i_meas = i_meas;
    m->vbus   = vbus;

    /* 1. Motor encoderi: 16-bit taymer sayğacını 32-bit-ə genişləndir. */
    if (!m->m_init) {
        m->m_last_raw = motor_enc_raw;
        m->m_init     = true;
    }
    const int16_t delta = (int16_t)(uint16_t)(motor_enc_raw - m->m_last_raw);
    m->m_last_raw       = motor_enc_raw;
    m->m_count += (int32_t)delta * (int32_t)c->motor_dir;
    m->pos_motor = m->m_ref_pos +
                   (float)(m->m_count - m->m_ref_count) * m->rad_per_cnt_m / c->gear_ratio;

    /* 2. Sürət müşahidəçisi (PLL). Encoder addımlarından hamar sürət çıxarır.
     *    Mövqe "tam + kəsr" kimi saxlanılır ki, float dəqiqliyi zamanla itməsin. */
    const float eo = (float)(m->m_count - m->obs_base) - m->obs_pos;
    m->obs_vel += m->ki_o * eo * m->ts_isr;
    m->obs_pos += (m->obs_vel + m->kp_o * eo) * m->ts_isr;
    const int32_t whole = (int32_t)m->obs_pos;
    m->obs_base += whole;
    m->obs_pos -= (float)whole;
    m->vel_motor = m->obs_vel * m->rad_per_cnt_m;

    /* 3. Qorumalar */
    if (fabsf(i_meas) > c->i_trip) {
        mc_fault(m, MC_FAULT_OVERCURRENT);
    }
    if (vbus < c->vbus_min) {
        mc_fault(m, MC_FAULT_UNDERVOLTAGE);
    }
    if (c->vbus_max > 0.0f && vbus > c->vbus_max) {
        mc_fault(m, MC_FAULT_OVERVOLTAGE);
    }

    if (m->mode == MC_MODE_IDENT) {
        return mci_isr(m, pos_tick); /* döngülər yoxdur: gərginlik birbaşa */
    }

    /* 4. Döngülər: əvvəl xarici, sonra daxili (yeni istinad dərhal istifadə olunsun) */
    if (m->mode == MC_MODE_POSITION && pos_tick) {
        position_loop(m);
    }
    if ((m->mode == MC_MODE_POSITION || m->mode == MC_MODE_VELOCITY) && vel_tick) {
        velocity_loop(m);
    }
    if (m->mode == MC_MODE_CURRENT) {
        m->i_ref = clampf(m->cur_cmd, c->i_max);
    }
    if (m->mode == MC_MODE_DISABLED) {
        m->duty = 0.0f;
        return 0.0f;
    }

    current_loop(m);
    return m->duty;
}
