#include <math.h>
#include "foc.h"
#include "svpwm.h"

void foc_init(foc_t *f, const foc_config_t *cfg)
{
    f->cfg = *cfg;

    /* Current loops: PI zero cancels the winding pole R/L, which leaves a
     * first-order closed loop with bandwidth wc:  Kp = L wc,  Ki = R wc.   */
    float wc = FOC_TWO_PI * cfg->bw_current_hz;
    pi_init(&f->pi_d, cfg->ld * wc, cfg->rs * wc, cfg->ts, -1.0f, 1.0f);
    pi_init(&f->pi_q, cfg->lq * wc, cfg->rs * wc, cfg->ts, -1.0f, 1.0f);

    /* Speed loop: plant w/iq = Kt / (J s). Crossover at ws, PI zero at ws/5. */
    float kt  = 1.5f * cfg->pole_pairs * cfg->psi_f;
    float ws  = FOC_TWO_PI * cfg->bw_speed_hz;
    float kpw = cfg->j * ws / kt;
    pi_init(&f->pi_w, kpw, kpw * ws / 5.0f, cfg->ts * cfg->speed_div, -cfg->i_max, cfg->i_max);

    f->mode = FOC_MODE_OFF;
    f->id_ref = f->iq_ref = f->w_ref = f->w_target = 0.0f;
    f->theta_e = f->w_m = 0.0f;
    f->i.d = f->i.q = f->v.d = f->v.q = 0.0f;
    f->theta_m_prev = 0.0f;
    f->speed_cnt = 0;
    f->started = 0;
}

void foc_set_mode(foc_t *f, foc_mode_t mode)
{
    if (mode != f->mode) {
        pi_reset(&f->pi_d);
        pi_reset(&f->pi_q);
        pi_reset(&f->pi_w);
        f->w_ref = f->w_m;               /* ramp starts from the present speed */
    }
    f->mode = mode;
}

/* Speed from the encoder: angle difference over one speed-loop period, low-pass filtered. */
static void speed_update(foc_t *f, float theta_m)
{
    if (!f->started) {
        f->theta_m_prev = theta_m;
        f->started = 1;
        return;
    }
    float dth = theta_m - f->theta_m_prev;
    if (dth >  FOC_PI) dth -= FOC_TWO_PI;    /* angle wrapped */
    if (dth < -FOC_PI) dth += FOC_TWO_PI;
    f->theta_m_prev = theta_m;

    float tw  = f->cfg.ts * f->cfg.speed_div;
    float raw = dth / tw;
    f->w_m += 0.5f * (raw - f->w_m);         /* 1st-order filter, ~1.4 ms time constant at 1 kHz */
}

abc_t foc_step(foc_t *f, const foc_inputs_t *in)
{
    const foc_config_t *c = &f->cfg;
    const abc_t idle = { 0.5f, 0.5f, 0.5f };

    /* ---- speed loop (slow rate) ---- */
    if (++f->speed_cnt >= c->speed_div) {
        f->speed_cnt = 0;
        speed_update(f, in->theta_m);
        if (f->mode == FOC_MODE_SPEED) {
            /* ramp generator: the reference moves toward the set-point at accel_max */
            float tw = c->ts * c->speed_div;
            float step = c->accel_max * tw;
            float dw = clampf(f->w_target - f->w_ref, -step, step);
            f->w_ref += dw;
            /* acceleration feed-forward: the torque the ramp needs, J a / Kt,
             * so the PI only corrects errors instead of chasing the ramp */
            float kt = 1.5f * c->pole_pairs * c->psi_f;
            float iq_ff = c->j * (dw / tw) / kt;
            f->iq_ref = pi_step(&f->pi_w, f->w_ref - f->w_m, iq_ff);
            f->id_ref = 0.0f;                /* surface PMSM: max torque per amp at id = 0 */
        }
    }

    /* ---- current loop (PWM rate) ---- */
    f->theta_e = wrap_2pi(c->pole_pairs * in->theta_m);
    float s = sinf(f->theta_e), co = cosf(f->theta_e);
    f->i = park(clarke2(in->ia, in->ib), s, co);

    if (f->mode == FOC_MODE_OFF) {
        f->v.d = f->v.q = 0.0f;
        return idle;
    }

    float we = c->pole_pairs * f->w_m;
    float vmax = c->v_margin * SVPWM_VMAX(in->vdc);

    /* decoupling feed-forward: cancels the cross-coupling and back-EMF terms of the motor */
    float ff_d = -we * c->lq * f->i.q;
    float ff_q =  we * (c->ld * f->i.d + c->psi_f);

    /* d axis first (it sets the flux), q axis gets what is left of the voltage circle */
    pi_set_limits(&f->pi_d, -vmax, vmax);
    f->v.d = pi_step(&f->pi_d, f->id_ref - f->i.d, ff_d);
    float vq_max = sqrtf(vmax * vmax - f->v.d * f->v.d);
    pi_set_limits(&f->pi_q, -vq_max, vq_max);
    f->v.q = pi_step(&f->pi_q, f->iq_ref - f->i.q, ff_q);

    /* the voltage acts during the next period: rotate by the angle travelled until its middle */
    float th_v = f->theta_e + 1.5f * we * c->ts;
    float sv = sinf(th_v), cv = cosf(th_v);
    ab_t v_ab = inv_park(f->v, sv, cv);
    abc_t d = svpwm(v_ab, in->vdc);

    if (c->dt_comp > 0.0f) {
        /* Dead-time compensation: each leg loses sign(i) * td/T of duty, so add it
         * back. The sign comes from the reference current (where the current is
         * going to be), not the measurement, which is noisy near zero crossings. */
        dq_t iref = { f->id_ref, f->iq_ref };
        ab_t ir = inv_park(iref, sv, cv);
        float ia = ir.alpha;
        float ib = -0.5f * ir.alpha + 0.5f * FOC_SQRT3 * ir.beta;
        float ic = -ia - ib;
        d.a = clampf(d.a + c->dt_comp * tanhf(ia / 0.1f), 0.0f, 1.0f);
        d.b = clampf(d.b + c->dt_comp * tanhf(ib / 0.1f), 0.0f, 1.0f);
        d.c = clampf(d.c + c->dt_comp * tanhf(ic / 0.1f), 0.0f, 1.0f);
    }
    return d;
}
