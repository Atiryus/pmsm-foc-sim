#include "dcbus.h"
#include "motor_params.h"   /* DC_BUS_VOLTAGE */

void dcbus_init(dcbus_t *b)
{
    b->v = DC_BUS_VOLTAGE;
    b->c = 680e-6;          /* typical for 0.75 kW single-phase input        */
    b->v_src = DC_BUS_VOLTAGE;
    b->r_src = 1.0;
    b->r_brake = 150.0;     /* ~1 kW at 390 V, a usual size for 0.75 kW      */
    b->mains_on = 1;
    b->brake_on = 0;
    b->e_src = b->e_brake = b->e_inv = 0.0;
}

void dcbus_step(dcbus_t *b, double i_inv, double dt)
{
    /* the source and brake terms are stiff next to dt = 10 us only if r C < dt;
     * here r_src C = 0.68 ms, so explicit Euler is accurate enough */
    double i_rect = 0.0;
    if (b->mains_on && b->v < b->v_src) i_rect = (b->v_src - b->v) / b->r_src;
    double i_br = b->brake_on ? b->v / b->r_brake : 0.0;
    b->e_src += b->v * i_rect * dt;      /* delivered at the bus terminals */
    b->e_brake += b->v * i_br * dt;
    b->e_inv += b->v * i_inv * dt;
    b->v += (i_rect - i_inv - i_br) / b->c * dt;
    if (b->v < 0.0) b->v = 0.0;
}

double dcbus_energy(const dcbus_t *b)
{
    return 0.5 * b->c * b->v * b->v;
}

double dcbus_inverter_current(const double duty[3], const double i_abc[3])
{
    double s = 0.0;
    for (int k = 0; k < 3; k++) {
        double d = duty[k] < 0.0 ? 0.0 : (duty[k] > 1.0 ? 1.0 : duty[k]);
        s += d * i_abc[k];
    }
    return s;
}
