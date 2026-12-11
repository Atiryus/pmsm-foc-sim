#include <math.h>
#include "inverter.h"

void inverter_init(inverter_t *inv, double vdc)
{
    inv->vdc = vdc;
    inv->deadtime = 0.0;
    inv->tpwm = 1e-4;
    inv->i0 = 0.05;
}

static double clamp01(double d)
{
    return d < 0.0 ? 0.0 : (d > 1.0 ? 1.0 : d);
}

void inverter_apply(const inverter_t *inv, const double duty[3], const double i_abc[3], double v_abc[3])
{
    double leg[3];
    double k = inv->deadtime / inv->tpwm;
    for (int ph = 0; ph < 3; ph++) {
        double d = duty[ph];
        if (k > 0.0 && i_abc) d -= k * tanh(i_abc[ph] / inv->i0);
        leg[ph] = clamp01(d) * inv->vdc;
    }
    double vcm = (leg[0] + leg[1] + leg[2]) / 3.0;
    for (int ph = 0; ph < 3; ph++) v_abc[ph] = leg[ph] - vcm;
}
