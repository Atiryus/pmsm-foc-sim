#include <math.h>
#include "im_bench.h"
#include "induction_params.h"
#include "motor_params.h"     /* DC_BUS_VOLTAGE */

#define TWO_PI 6.283185307179586

void im_bench_default_config(vfd_config_t *c)
{
    vfd_default_config(c);
    /* nameplate data, as keyed into the drive */
    c->pole_pairs    = IM_POLE_PAIRS;
    c->ts            = (float)(1.0 / IMB_F_PWM);
    c->f_base        = IM_RATED_FREQ;
    c->v_base        = IM_RATED_VOLTAGE * 0.81649658f;
    c->t_rated       = IM_RATED_TORQUE;
    c->i_rated       = IM_RATED_CURRENT;
    c->cos_phi_rated = IM_RATED_COS_PHI;
    c->slip_rated_hz = (1.0f - IM_RATED_SPEED / (60.0f * IM_RATED_FREQ / IM_POLE_PAIRS)) * IM_RATED_FREQ;
    /* stator resistance from the drive's auto-tune (a DC test): exact here */
    c->rs_est        = IM_RS;
    c->i_limit       = 1.5f * IM_RATED_CURRENT * 1.41421356f;
}

void im_bench_init(im_bench_t *b, const vfd_config_t *c)
{
    im_params_t p;
    im_default_params(&p);
    im_init(&b->m, &p);
    inverter_init(&b->inv, DC_BUS_VOLTAGE);
    b->inv.tpwm = 1.0 / IMB_F_PWM;
    vfd_init(&b->vfd, c);
    b->duty_now.a = b->duty_now.b = b->duty_now.c = 0.5f;
    b->t = 0.0;
    b->use_bus = 0;
    dcbus_init(&b->bus);
    b->use_protect = 0;
    b->speed_search = 0;
    b->gates = 1;
}

void im_bench_enable_protection(im_bench_t *b, const prot_config_t *pc)
{
    b->use_bus = 1;
    b->use_protect = 1;
    protect_init(&b->prot, pc);
    b->prot.c.ts = (float)(1.0 / IMB_F_PWM);
    protect_run(&b->prot, 1);
    b->gates = 0;
    b->m.open = 1;
}

void im_bench_period(im_bench_t *b)
{
    double i[3];
    im_phase_currents(&b->m, i);
    double vdc = b->use_bus ? b->bus.v : b->inv.vdc;

    if (b->use_protect) {
        float imag = (float)hypot(i[0], (i[0] + 2.0 * i[1]) / sqrt(3.0));
        int was_on = b->gates;
        b->gates = protect_step(&b->prot, imag, (float)vdc);
        b->bus.brake_on = b->prot.brake;
        if (was_on && !b->gates) vfd_off(&b->vfd);
        if (b->prot.restart) vfd_start(&b->vfd, b->speed_search && b->prot.trips > 0);
        b->m.open = !b->gates;
    }

    abc_t next = { 0.5f, 0.5f, 0.5f };
    if (b->gates) next = vfd_step(&b->vfd, (float)i[0], (float)i[1], (float)vdc);

    double duty[3] = { b->duty_now.a, b->duty_now.b, b->duty_now.c }, v[3];
    const double dt = 1.0 / IMB_F_PWM / IMB_SUBSTEPS;
    for (int s = 0; s < IMB_SUBSTEPS; s++) {
        double is[3];
        im_phase_currents(&b->m, is);
        if (b->use_bus) b->inv.vdc = b->bus.v;
        inverter_apply(&b->inv, duty, is, v);
        im_step(&b->m, v, dt);
        if (b->use_bus) {
            double i_inv = b->m.open ? 0.0 : dcbus_inverter_current(duty, is);
            dcbus_step(&b->bus, i_inv, dt);
        }
    }
    /* a period that starts with the gates off applies nothing even if they
     * come back on: the new duties start next period */
    b->duty_now = b->gates ? next : (abc_t){ 0.5f, 0.5f, 0.5f };
    b->t += 1.0 / IMB_F_PWM;
}

double im_bench_rpm(const im_bench_t *b)
{
    return b->m.x.wm * 60.0 / TWO_PI;
}
