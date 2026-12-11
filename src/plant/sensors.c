#include <math.h>
#include "sensors.h"

#define TWO_PI 6.283185307179586

void sensors_ideal(sensors_t *s)
{
    s->bits = 0;
    s->range = 12.0;
    s->offset[0] = s->offset[1] = 0.0;
    s->gain[0] = s->gain[1] = 1.0;
    s->noise = 0.0;
    s->enc_counts = 0;
    s->rng = 0x9E3779B97F4A7C15ULL;
}

void sensors_typical(sensors_t *s)
{
    sensors_ideal(s);
    s->bits = 12;
    s->offset[0] = 0.12;
    s->offset[1] = -0.08;
    s->gain[0] = 1.02;
    s->gain[1] = 0.99;
    s->noise = 0.015;
    s->enc_counts = 10000;
}

/* xorshift64* -> uniform (0, 1), Box-Muller -> standard normal */
static double uniform(uint64_t *x)
{
    *x ^= *x >> 12; *x ^= *x << 25; *x ^= *x >> 27;
    return ((*x * 0x2545F4914F6CDD1DULL) >> 11) * (1.0 / 9007199254740992.0) + 1e-300;
}

static double gauss(uint64_t *x)
{
    return sqrt(-2.0 * log(uniform(x))) * cos(TWO_PI * uniform(x));
}

void sensors_read(sensors_t *s, const double i_abc[3], double thm, sensor_reading_t *r)
{
    for (int ph = 0; ph < 2; ph++) {
        double v = s->gain[ph] * i_abc[ph] + s->offset[ph];
        if (s->noise > 0.0) v += s->noise * gauss(&s->rng);
        r->analog[ph] = v;
        if (s->bits > 0) {
            int32_t half = 1 << (s->bits - 1);
            double lsb = s->range / half;
            long c = lround(half + v / lsb);
            if (c < 0) c = 0;
            if (c > 2 * half - 1) c = 2 * half - 1;   /* ADC saturates at the rails */
            r->adc[ph] = (int32_t)c;
        } else {
            r->adc[ph] = 0;
        }
    }
    r->thm = thm;
    r->enc = s->enc_counts > 0
           ? (uint32_t)floor(thm / TWO_PI * s->enc_counts) % (uint32_t)s->enc_counts
           : 0;
}
