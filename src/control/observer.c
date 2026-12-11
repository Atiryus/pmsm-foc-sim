#include <math.h>
#include "observer.h"
#include "foc_math.h"

void obs_init(observer_t *o, float rs, float ls, float psi_f, float w_max, float ts, float pll_bw_hz)
{
    o->rs = rs;
    o->ls = ls;
    o->ts = ts;
    /* switching gain above the largest back-EMF, linear gain at 60 % of the
     * discrete stability limit L / Ts */
    o->k   = 1.3f * psi_f * w_max;
    o->phi = o->k / (0.6f * ls / ts);
    float wn = FOC_TWO_PI * pll_bw_hz;
    o->pll_kp = 2.0f * 0.7f * wn;            /* damping 0.7 */
    o->pll_ki = wn * wn;
    o->lag_comp = 1.0f;
    o->dir = 1.0f;

    o->ia_hat = o->ib_hat = 0.0f;
    o->za = o->zb = 0.0f;
    o->theta = o->w = o->pll_integ = o->w_filt = 0.0f;
}

static float sat(float x)
{
    return x > 1.0f ? 1.0f : (x < -1.0f ? -1.0f : x);
}

void obs_update(observer_t *o, float ia, float ib, float va, float vb)
{
    /* currents in alpha/beta (amplitude-invariant, two-shunt) */
    float i_al = ia, i_be = (ia + 2.0f * ib) * FOC_INV_SQRT3;

    /* predict i^ at this sample with the voltage of the last period, then correct */
    float g = o->ts / o->ls;
    o->ia_hat += g * (va - o->rs * o->ia_hat - o->za);
    o->ib_hat += g * (vb - o->rs * o->ib_hat - o->zb);
    o->za = o->k * sat((o->ia_hat - i_al) / o->phi);
    o->zb = o->k * sat((o->ib_hat - i_be) / o->phi);

    /* PLL on the normalised back-EMF */
    float mag = sqrtf(o->za * o->za + o->zb * o->zb);
    if (mag > 1e-3f) {
        float s = sinf(o->theta), c = cosf(o->theta);
        float err = (-o->za * c - o->zb * s) / mag;
        err *= o->dir;                        /* back-EMF flips with the direction */
        o->pll_integ += o->pll_ki * o->ts * err;
        o->w = o->pll_kp * err + o->pll_integ;
    }
    o->theta = wrap_2pi(o->theta + o->w * o->ts);
    o->w_filt += 0.05f * (o->w - o->w_filt);  /* ~2 ms filter for the speed loop */
}

float obs_angle(const observer_t *o)
{
    /* Two timing corrections:
     *  - the observer's filter lag atan(w L / (R + K)) is added back;
     *  - z comes from an Euler step over the last period, so it describes the
     *    back-EMF half a period ago, and the PLL has already advanced theta by a
     *    whole period: theta is half a period ahead of "now", taken back here. */
    float K = o->k / o->phi;
    float lag = o->lag_comp > 0.0f ? atanf(o->w * o->ls / (o->rs + K)) - 0.5f * o->w * o->ts : 0.0f;
    return wrap_2pi(o->theta + lag);
}
