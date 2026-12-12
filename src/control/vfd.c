#include <math.h>
#include "vfd.h"
#include "svpwm.h"

void vfd_default_config(vfd_config_t *c)
{
    /* Generic 4-pole, 230 V / 50 Hz motor; the bench overwrites the motor data
     * with the nameplate values, as a user would key them into a drive. */
    c->pole_pairs    = 2;
    c->ts            = 1e-4f;
    c->f_base        = 50.0f;
    c->v_base        = 230.0f * 0.81649658f;   /* line rms -> phase peak */
    c->f_max         = 100.0f;
    c->t_accel       = 1.0f;
    c->t_decel       = 1.0f;

    c->boost_v       = 0.0f;
    c->auto_boost    = 0;
    c->rs_est        = 3.0f;
    c->ir_gain       = 1.0f;
    c->i_filter_hz   = 200.0f;

    c->slip_comp     = 0;
    c->slip_rated_hz = 2.5f;
    c->t_rated       = 5.0f;
    c->i_rated       = 3.0f;
    c->cos_phi_rated = 0.75f;
    c->slip_max      = 2.0f;
    c->t_filter_hz   = 5.0f;

    c->i_limit_on    = 0;
    c->i_limit       = 6.2f;                   /* 1.5 x rated, peak */
    c->i_limit_kp    = 2.0f;
    c->i_limit_ki    = 100.0f;

    c->ov_stall_on   = 0;
    c->v_ov_stall    = 370.0f;
    c->ov_kp         = 0.2f;
    c->ov_ki         = 20.0f;

    c->search_v      = 0.2f;
    c->search_rate   = 200.0f;
    c->search_settle = 0.1f;
    c->search_lag    = 0.011f;
    c->remag_time    = 0.2f;
}

void vfd_init(vfd_t *v, const vfd_config_t *c)
{
    v->c = *c;
    v->f_set = v->f_ref = v->f_slip = v->f_out = 0.0f;
    v->theta = 0.0f;
    v->psi_rated = c->v_base / (FOC_TWO_PI * c->f_base);
    /* stator flux on the nameplate: |V - Rs I| / w at rated current and cos(phi) */
    {
        float ip = c->i_rated * 1.41421356f, sphi = sqrtf(1.0f - c->cos_phi_rated * c->cos_phi_rated);
        float er = c->v_base - c->rs_est * ip * c->cos_phi_rated, ei = c->rs_est * ip * sphi;
        v->psi_nameplate = sqrtf(er * er + ei * ei) / (FOC_TWO_PI * c->f_base);
    }
    v->psi_est = v->psi_rated;
    v->i_dq.d = v->i_dq.q = v->i_filt.d = v->i_filt.q = 0.0f;
    v->i_mag = v->t_est = 0.0f;
    v->v_dq.d = v->v_dq.q = 0.0f;
    v->v_ab.alpha = v->v_ab.beta = 0.0f;
    v->v_ab_applied = v->v_ab;
    v->psi_ab.alpha = v->psi_ab.beta = 0.0f;
    v->i_ab_prev.alpha = v->i_ab_prev.beta = 0.0f;
    v->t_fast = 0.0f;
    v->v_limit = 0.0f;
    v->limiting = 0;
    v->ov_limiting = 0;
    v->mode = VFD_RUN;
    v->t_mode = 0.0f;
    v->v_scale = 1.0f;
    v->f_last = 0.0f;
}

void vfd_off(vfd_t *v)
{
    v->f_last = v->f_out;
    v->i_filt.d = v->i_filt.q = 0.0f;
    v->psi_ab.alpha = v->psi_ab.beta = 0.0f;
    v->i_ab_prev.alpha = v->i_ab_prev.beta = 0.0f;
    v->v_ab.alpha = v->v_ab.beta = 0.0f;
    v->v_ab_applied = v->v_ab;
    v->v_dq.d = v->v_dq.q = 0.0f;
    v->t_fast = v->t_est = 0.0f;
    v->psi_est = v->psi_rated;
    v->f_slip = 0.0f;
    v->limiting = v->ov_limiting = 0;
}

void vfd_start(vfd_t *v, int search)
{
    v->t_mode = 0.0f;
    if (search && fabsf(v->f_last) > 1.0f) {
        v->mode = VFD_SEARCH;
        v->f_out = v->f_ref = v->f_last;
        v->srch_i = 0.0f;
        v->srch_min = 1e9f;
        v->srch_f = v->f_last;
        v->v_scale = v->c.search_v;
    } else {
        v->mode = VFD_RUN;
        v->f_out = v->f_ref = 0.0f;
        v->v_scale = 1.0f;
    }
}

void vfd_set_frequency(vfd_t *v, float f_hz)
{
    v->f_set = clampf(f_hz, -v->c.f_max, v->c.f_max);
}

static float lpf_alpha(float fc, float ts)
{
    return 1.0f - expf(-FOC_TWO_PI * fc * ts);
}

static float signf(float x) { return x > 0.0f ? 1.0f : (x < 0.0f ? -1.0f : 0.0f); }

abc_t vfd_step(vfd_t *v, float ia, float ib, float vdc)
{
    const vfd_config_t *c = &v->c;

    /* ---- measurement, in the frame of the angle that was applied ---- */
    float s = sinf(v->theta), co = cosf(v->theta);
    v->i_dq = park(clarke2(ia, ib), s, co);
    v->i_mag = sqrtf(v->i_dq.d * v->i_dq.d + v->i_dq.q * v->i_dq.q);
    float a = lpf_alpha(c->i_filter_hz, c->ts);
    v->i_filt.d += a * (v->i_dq.d - v->i_filt.d);
    v->i_filt.q += a * (v->i_dq.q - v->i_filt.q);

    /* ---- stator flux and torque (voltage model) ----
     * psi_s = integral(v - Rs i) in alpha/beta. A pure integrator drifts on
     * any offset, so it leaks with a 1 Hz corner and the known gain and phase
     * of that leak are put back: psi = psi_lpf (1 - j wc / w). The voltage is
     * the one applied during the period that just ended, the current the
     * average over it.                                                   */
    ab_t i_ab = clarke2(ia, ib);
    float wc = FOC_TWO_PI * 1.0f;
    v->psi_ab.alpha += c->ts * (v->v_ab_applied.alpha - c->rs_est * 0.5f * (i_ab.alpha + v->i_ab_prev.alpha)
                                - wc * v->psi_ab.alpha);
    v->psi_ab.beta  += c->ts * (v->v_ab_applied.beta  - c->rs_est * 0.5f * (i_ab.beta  + v->i_ab_prev.beta)
                                - wc * v->psi_ab.beta);
    v->i_ab_prev = i_ab;
    v->v_ab_applied = v->v_ab;           /* computed last period, applied during this one */
    ab_t psi = v->psi_ab;
    float w = FOC_TWO_PI * v->f_out;
    if (fabsf(v->f_out) >= 1.0f) {
        float k = wc / w;
        psi.alpha = v->psi_ab.alpha + k * v->psi_ab.beta;
        psi.beta  = v->psi_ab.beta  - k * v->psi_ab.alpha;
    }
    v->t_fast = 1.5f * c->pole_pairs * (psi.alpha * i_ab.beta - psi.beta * i_ab.alpha);
    float psi_now = sqrtf(psi.alpha * psi.alpha + psi.beta * psi.beta);
    /* below 1.5 Hz the leaky integrator is no longer a good flux estimate: hold */
    if (fabsf(v->f_out) >= 1.5f) {
        v->psi_est += lpf_alpha(c->t_filter_hz, c->ts) * (psi_now - v->psi_est);
        v->t_est += lpf_alpha(c->t_filter_hz, c->ts) * (v->t_fast - v->t_est);
    }

    v->t_mode += c->ts;

    /* ---- speed search (flying start) ---- (see vfd.h) */
    if (v->mode == VFD_SEARCH) {
        float sref = (v->f_ref >= 0.0f) ? 1.0f : -1.0f;
        /* air-gap power, with the voltage on q: v_q i_q - Rs |i|^2 */
        float pag = v->v_dq.q * v->i_filt.q
                  - c->rs_est * (v->i_filt.d * v->i_filt.d + v->i_filt.q * v->i_filt.q);
        v->srch_i += lpf_alpha(100.0f, c->ts) * (pag * sref - v->srch_i);
        int found = v->t_mode > c->search_settle && v->srch_i < 0.0f;
        if (found || fabsf(v->f_ref) < 0.5f) {
            /* the detection lags the scan by search_lag: add back what the
             * scan covered meanwhile */
            if (found) v->f_ref += sref * c->search_rate * c->search_lag;
            v->mode = VFD_RUN;
            v->t_mode = 0.0f;
        } else if (v->t_mode > c->search_settle) {
            v->f_ref -= sref * c->search_rate * c->ts;
        }
        v->f_out = v->f_ref;
    }
    if (v->mode == VFD_RUN && v->v_scale < 1.0f) {
        v->v_scale += (1.0f - c->search_v) / c->remag_time * c->ts;
        if (v->v_scale > 1.0f) v->v_scale = 1.0f;
    }

    /* ---- current limit (stall prevention) and OV stall ----
     * Above the current limit the ramp itself is moved toward the rotor
     * speed, at a rate proportional to the excess current (integral action,
     * no separate integrator to wind up), plus a proportional pull on the
     * output. Toward the rotor means down while motoring, up while braking,
     * read from the sign of the instantaneous torque estimate.
     * The OV stall does the same on the bus voltage while braking: the
     * deceleration slows down so the motor sends back only as much energy
     * as the motor and inverter losses can take. */
    float over = v->i_mag - c->i_limit;
    float dir = (v->t_fast * v->f_out >= 0.0f) ? 1.0f : -1.0f;   /* +1 motoring, -1 braking */
    float sref = (v->f_ref >= 0.0f) ? 1.0f : -1.0f;
    float over_v = vdc - c->v_ov_stall;
    v->limiting = c->i_limit_on && over > 0.0f && v->mode == VFD_RUN;
    v->ov_limiting = c->ov_stall_on && over_v > 0.0f && dir < 0.0f && v->mode == VFD_RUN;
    float pull = 0.0f;
    if (v->limiting || v->ov_limiting) {
        if (v->limiting) {
            v->f_ref -= dir * sref * c->i_limit_ki * over * c->ts;
            pull += dir * sref * c->i_limit_kp * over;
        }
        if (v->ov_limiting) {
            v->f_ref += sref * c->ov_ki * over_v * c->ts;
            pull -= sref * c->ov_kp * over_v;
        }
        if (v->f_ref * sref < 0.0f) v->f_ref = 0.0f;
        if (fabsf(v->f_ref) > c->f_max) v->f_ref = sref * c->f_max;
    } else if (v->mode == VFD_RUN) {
        /* ---- ramp ---- */
        float up = c->f_base / c->t_accel * c->ts, dn = c->f_base / c->t_decel * c->ts;
        float df = v->f_set - v->f_ref;
        int accel = (v->f_ref >= 0.0f) ? (df > 0.0f) : (df < 0.0f);   /* away from zero */
        float step = accel ? up : dn;
        v->f_ref += clampf(df, -step, step);
    }

    /* ---- slip compensation (held while limiting: it would add current) ---- */
    if (!c->slip_comp || v->f_ref == 0.0f || v->mode != VFD_RUN) {
        v->f_slip = 0.0f;
    } else if (!v->limiting && !v->ov_limiting) {
        /* slip frequency ~ T / psi^2; the nameplate slip was measured at psi_nameplate */
        float sm = c->slip_max * c->slip_rated_hz;
        float k = v->psi_nameplate / v->psi_est;
        v->f_slip = clampf(c->slip_rated_hz * v->t_est / c->t_rated * k * k, -sm, sm);
    }

    v->f_out = clampf(v->f_ref + v->f_slip - pull, -c->f_max, c->f_max);
    /* slip compensation and the pulls never reverse the output */
    if (v->f_out * v->f_ref < 0.0f) v->f_out = 0.0f;

    /* ---- voltage ---- */
    float fa = fabsf(v->f_out);
    w = FOC_TWO_PI * v->f_out;
    if (c->auto_boost && v->mode == VFD_RUN) {
        float emf = clampf(w * v->psi_rated, -c->v_base, c->v_base);
        /* Keep |v - Rs i| = w psi_rated with the voltage on the q axis:
         * (v_q - Rs i_q)^2 + (Rs i_d)^2 = emf^2. The reactive drop Rs i_d is at
         * 90 degrees to the voltage; it costs only the square-root share. */
        float rd = c->ir_gain * c->rs_est * v->i_filt.d;
        float e2 = emf * emf - rd * rd;
        v->v_dq.d = 0.0f;
        v->v_dq.q = c->ir_gain * c->rs_est * v->i_filt.q + sqrtf(e2 > 0.0f ? e2 : 0.0f) * signf(v->f_out);
    } else {
        float vm = (fa < c->f_base) ? c->v_base * fa / c->f_base
                                    + c->boost_v * (1.0f - fa / c->f_base)
                                    : c->v_base;
        v->v_dq.d = 0.0f;
        v->v_dq.q = vm * signf(v->f_out);
        if (v->f_out == 0.0f) v->v_dq.q = c->boost_v * signf(v->f_ref);
    }
    v->v_dq.d *= v->v_scale;
    v->v_dq.q *= v->v_scale;
    v->v_limit = SVPWM_VMAX(vdc);
    float vmag = sqrtf(v->v_dq.d * v->v_dq.d + v->v_dq.q * v->v_dq.q);
    if (vmag > v->v_limit) {
        float k = v->v_limit / vmag;
        v->v_dq.d *= k;
        v->v_dq.q *= k;
    }

    /* ---- angle ----
     * theta was the angle at this period's sample instant; the voltage computed
     * now is applied during the next period, whose middle is 1.5 periods ahead. */
    v->theta = wrap_2pi(v->theta + w * c->ts);
    float th_ap = v->theta + 0.5f * w * c->ts;
    v->v_ab = inv_park(v->v_dq, sinf(th_ap), cosf(th_ap));
    return svpwm(v->v_ab, vdc);
}
