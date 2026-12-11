#include "current_sense.h"

void cs_init(current_sense_t *cs, int bits, float range, int n_calib)
{
    cs->bits = bits;
    if (bits > 0) {
        float half = (float)(1 << (bits - 1));
        cs->lsb = range / half;
        cs->zero[0] = cs->zero[1] = half;      /* nominal mid-scale until calibrated */
    } else {
        cs->lsb = 1.0f;
        cs->zero[0] = cs->zero[1] = 0.0f;
    }
    cs->acc[0] = cs->acc[1] = 0.0f;
    cs->n = 0;
    cs->n_target = n_calib;
    cs->calibrated = 0;
}

int cs_calibrate(current_sense_t *cs, float raw_a, float raw_b)
{
    if (cs->calibrated) return 1;
    cs->acc[0] += raw_a;
    cs->acc[1] += raw_b;
    if (++cs->n >= cs->n_target) {
        cs->zero[0] = cs->acc[0] / (float)cs->n;
        cs->zero[1] = cs->acc[1] / (float)cs->n;
        cs->calibrated = 1;
    }
    return cs->calibrated;
}

void cs_convert(const current_sense_t *cs, float raw_a, float raw_b, float *ia, float *ib)
{
    *ia = (raw_a - cs->zero[0]) * cs->lsb;
    *ib = (raw_b - cs->zero[1]) * cs->lsb;
}
