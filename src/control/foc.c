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

    obs_init(&f->obs, cfg->rs, cfg->ld, cfg->psi_f, cfg->pole_pairs * cfg->w_max, cfg->ts, cfg->pll_bw_hz);
    f->sl = SL_ALIGN;
    f->theta_ol = f->w_ol = f->align_t = f->merge_t = f->merge_id0 = f->lock_t = f->w_lock = 0.0f;
    f->emf = f->if_hold_t = f->stall_t = 0.0f;
    f->fault = 0;
    f->v_hist[0].alpha = f->v_hist[0].beta = f->v_hist[1].alpha = f->v_hist[1].beta = 0.0f;
}

void foc_set_mode(foc_t *f, foc_mode_t mode)
{
    if (mode != f->mode) {
        pi_reset(&f->pi_d);
        pi_reset(&f->pi_q);
        pi_reset(&f->pi_w);
        f->w_ref = f->w_m;               /* ramp starts from the present speed */
        if (mode != FOC_MODE_SPEED) { f->sl = SL_ALIGN; f->align_t = f->lock_t = 0.0f; }  /* a sensorless start begins with alignment, then I/f */
    }
    f->mode = mode;
}

/* Sensorless angle source, run every PWM period in speed mode.
 * Align: the current is ramped up at a fixed angle so the rotor, wherever it was,
 * turns onto it and settles before anything rotates.
 * I/f: a current of fixed amplitude is rotated at a ramped frequency; the rotor
 * follows it like a synchronous motor on a stiff supply, lagging by the load angle.
 * Merge: once the observer has a back-EMF to lock on, the control angle switches
 * to the observer angle and the speed loop takes over, starting from the torque
 * current the motor was making; the left-over d current decays over merge_time. */
static float sensorless_angle(foc_t *f)
{
    const foc_config_t *c = &f->cfg;
    float th_obs = obs_angle(&f->obs);
    float dir = f->w_target < 0.0f ? -1.0f : 1.0f;      /* everything below works on magnitudes */
    float w_cmd = fabsf(f->w_target);

    if (f->sl == SL_ALIGN) {
        /* The rotor angle is unknown at standstill. The current is ramped up at a
         * fixed angle and the rotor turns until its d axis lies on it. A rotor that
         * happens to sit exactly opposite feels no torque (unstable balance), so
         * the vector is held at two angles 90 deg apart: whatever the first one
         * missed, the second one catches; the vector slides between them rather than
         * jumping, to keep the swing small. The I/f start then begins from 0. */
        f->align_t += c->ts;
        float half = 0.5f * c->align_time;
        float s = f->align_t / (0.5f * half);                 /* ramp over the first quarter */
        /* first half at -90 deg, then a 90 deg slide to 0 over the third quarter */
        float slide = (f->align_t - half) / (0.5f * half);
        slide = slide < 0.0f ? 0.0f : (slide > 1.0f ? 1.0f : slide);
        f->theta_ol = wrap_2pi(-dir * 0.5f * FOC_PI * (1.0f - slide));
        f->id_ref = 0.0f;
        f->iq_ref = dir * c->if_current * (s < 1.0f ? s : 1.0f);
        if (f->align_t >= c->align_time) f->sl = SL_IF;
        return f->theta_ol;
    }

    if (f->sl == SL_IF) {
        float target = dir * (w_cmd < c->w_handover ? w_cmd : c->w_handover);
        float step = c->if_accel * c->ts;
        f->w_ol += clampf(target - f->w_ol, -step, step);
        f->theta_ol = wrap_2pi(f->theta_ol + c->pole_pairs * f->w_ol * c->ts);
        f->id_ref = 0.0f;
        f->iq_ref = dir * c->if_current;
    }

    switch (f->sl) {
    case SL_IF: {
        float we_ol = c->pole_pairs * f->w_ol;
        /* (0.999: the ramp approaches w_handover from below in float steps) */
        int fast_enough = w_cmd >= 0.999f * c->w_handover && fabsf(f->w_ol) >= 0.999f * c->w_handover;
        /* locked: the observer speed, through a 20 ms filter, agrees with the I/f
         * frequency within 10 %, without a break, for lock_time. The raw PLL speed
         * is too noisy and a single agreeing sample is not proof: merging onto a
         * wrong angle reverses the motor. */
        int agrees = fabsf(f->w_lock - we_ol) < 0.1f * fabsf(we_ol);
        /* ... and the back-EMF is as large as a turning rotor makes it. A stalled
         * rotor gives almost none, but the PLL, which only sees its direction, can
         * still follow the rotating current vector and report the I/f speed. */
        int has_emf = f->emf > 0.5f * c->psi_f * fabsf(we_ol);
        f->lock_t = (fast_enough && agrees && has_emf) ? f->lock_t + c->ts : 0.0f;
        /* no lock within 1 s at the handover speed: the rotor is not following */
        f->if_hold_t = fast_enough ? f->if_hold_t + c->ts : 0.0f;
        if (f->if_hold_t >= 1.0f) {
            f->sl = SL_STOP;
            f->fault = 1;
            return f->theta_ol;
        }
        if (f->lock_t >= c->lock_time) {
            /* Switch to the observer angle in one step, keeping the torque: the
             * measured current, seen in the observer frame, gives the q current the
             * motor is making now; the speed loop starts from it (integrator) and
             * from the observed speed. Only the d current, which makes no torque in
             * a surface PMSM, is left over; it is ramped out during the merge. */
            float so = sinf(th_obs), co = cosf(th_obs);
            dq_t i_obs = park(f->i_ab, so, co);
            f->sl = SL_MERGE;
            f->merge_t = 0.0f;
            f->merge_id0 = i_obs.d;
            f->pi_w.integ = i_obs.q;
            f->iq_ref = i_obs.q;
            f->w_m = f->obs.w_filt / c->pole_pairs;
            f->w_ref = f->w_m;
            f->id_ref = i_obs.d;
            return th_obs;
        }
        return f->theta_ol;
    }
    case SL_MERGE: {
        /* observer angle, speed loop running; only the left-over d current decays */
        f->merge_t += c->ts;
        float s = f->merge_t / c->merge_time;
        if (s >= 1.0f) {
            f->sl = SL_CLOSED;
            f->id_ref = 0.0f;
        } else {
            f->id_ref = f->merge_id0 * (1.0f - s);
        }
        return th_obs;
    }
    case SL_CLOSED: {
        /* stall: the observer reports speed but the back-EMF is under a quarter of
         * what that speed makes, for 50 ms (e.g. a load above the torque limit) */
        float wo = fabsf(f->obs.w_filt);
        int stall = wo > c->pole_pairs * 0.5f * c->w_handover && f->emf < 0.25f * c->psi_f * wo;
        f->stall_t = stall ? f->stall_t + c->ts : 0.0f;
        if (f->stall_t >= 0.05f) {
            f->sl = SL_STOP;
            f->fault = 1;
        }
        return th_obs;
    }
    default:
        return th_obs;
    }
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

    /* ---- observer: needs the currents now and the voltage of the period that just ended ---- */
    if (c->sensorless || c->obs_shadow) {
        f->obs.dir = f->w_target < 0.0f ? -1.0f : 1.0f;
        obs_update(&f->obs, in->ia, in->ib, f->v_hist[1].alpha, f->v_hist[1].beta);
        f->w_lock += (c->ts / 0.02f) * (f->obs.w - f->w_lock);
        f->emf += (c->ts / 0.02f) * (sqrtf(f->obs.za * f->obs.za + f->obs.zb * f->obs.zb) - f->emf);
    }

    /* Sensorless lower limit: below half the handover speed the back-EMF is too small
     * to trust (README, step 4). A lower set-point brings the motor down to that speed,
     * then the PWM is switched off and it coasts; a set-point back above it restarts
     * from alignment, which also holds a rotor that is still turning. */
    float w_min = 0.5f * c->w_handover;
    float dir = f->w_target < 0.0f ? -1.0f : 1.0f;
    int below = fabsf(f->w_target) < w_min;
    /* the same set-point at rest, or while I/f is still slow, means: do not start */
    if (c->sensorless && f->mode == FOC_MODE_SPEED && below &&
        (f->sl == SL_ALIGN || (f->sl == SL_IF && fabsf(f->w_ol) <= w_min)))
        f->sl = SL_STOP;
    if (below) f->fault = 0;                 /* a stop command acknowledges a fault */
    if (c->sensorless && f->mode == FOC_MODE_SPEED && f->sl == SL_STOP && !below && !f->fault) {
        f->sl = SL_ALIGN;
        f->align_t = f->lock_t = f->w_ol = f->theta_ol = f->if_hold_t = f->stall_t = 0.0f;
        pi_reset(&f->pi_d);
        pi_reset(&f->pi_q);
        pi_reset(&f->pi_w);
    }

    /* ---- speed loop (slow rate) ---- */
    if (++f->speed_cnt >= c->speed_div) {
        f->speed_cnt = 0;
        if (c->sensorless) f->w_m = f->obs.w_filt / c->pole_pairs;
        else speed_update(f, in->theta_m);
        if (f->mode == FOC_MODE_SPEED && (!c->sensorless || f->sl == SL_MERGE || f->sl == SL_CLOSED)) {
            /* ramp generator: the reference moves toward the set-point at accel_max */
            float tw = c->ts * c->speed_div;
            float step = c->accel_max * tw;
            float target = (c->sensorless && below) ? dir * w_min : f->w_target;
            float dw = clampf(target - f->w_ref, -step, step);
            f->w_ref += dw;
            /* acceleration feed-forward: the torque the ramp needs, J a / Kt,
             * so the PI only corrects errors instead of chasing the ramp */
            float kt = 1.5f * c->pole_pairs * c->psi_f;
            float iq_ff = c->j * (dw / tw) / kt;
            f->iq_ref = pi_step(&f->pi_w, f->w_ref - f->w_m, iq_ff);
            f->id_ref = 0.0f;                /* surface PMSM: max torque per amp at id = 0 */
            if (c->sensorless && f->sl == SL_CLOSED && below && fabsf(f->w_ref) <= 1.001f * w_min)
                f->sl = SL_STOP;
        }
    }

    /* ---- current loop (PWM rate) ---- */
    int open_loop = c->sensorless && f->mode == FOC_MODE_SPEED && f->sl < SL_MERGE;
    f->i_ab = clarke2(in->ia, in->ib);
    if (!c->sensorless)                    f->theta_e = wrap_2pi(c->pole_pairs * in->theta_m);
    else if (f->mode == FOC_MODE_SPEED)    f->theta_e = sensorless_angle(f);
    else                                   f->theta_e = obs_angle(&f->obs);
    float s = sinf(f->theta_e), co = cosf(f->theta_e);
    f->i = park(f->i_ab, s, co);

    if (f->mode == FOC_MODE_OFF || (c->sensorless && f->mode == FOC_MODE_SPEED && f->sl == SL_STOP)) {
        f->v.d = f->v.q = 0.0f;
        f->v_hist[1] = f->v_hist[0];
        f->v_hist[0].alpha = f->v_hist[0].beta = 0.0f;
        return idle;
    }

    /* electrical speed for decoupling and delay compensation: the I/f frequency while
     * open-loop (the rotor follows it on average), otherwise the measured/estimated one */
    float we = open_loop ? c->pole_pairs * f->w_ol : c->pole_pairs * f->w_m;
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
    f->v_hist[1] = f->v_hist[0];         /* the observer needs the voltage actually applied */
    f->v_hist[0] = v_ab;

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
