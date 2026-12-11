#include "pi.h"

void pi_init(pi_t *c, float kp, float ki, float ts, float out_min, float out_max)
{
    c->kp = kp;
    c->ki = ki;
    c->ts = ts;
    c->out_min = out_min;
    c->out_max = out_max;
    c->integ = 0.0f;
}

void pi_reset(pi_t *c)
{
    c->integ = 0.0f;
}

void pi_set_limits(pi_t *c, float out_min, float out_max)
{
    c->out_min = out_min;
    c->out_max = out_max;
}

float pi_step(pi_t *c, float err, float ff)
{
    float u = c->kp * err + c->integ + ff;

    if (u > c->out_max) {
        if (err < 0.0f) c->integ += c->ki * c->ts * err;   /* only unwind */
        u = c->out_max;
    } else if (u < c->out_min) {
        if (err > 0.0f) c->integ += c->ki * c->ts * err;
        u = c->out_min;
    } else {
        c->integ += c->ki * c->ts * err;
    }
    return u;
}
