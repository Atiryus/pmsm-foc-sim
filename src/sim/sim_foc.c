/* Scenario: sensored FOC speed control with the same profile as sim_vf.
 *
 * Usage: sim_foc [target_rpm]   (default 1500)
 *
 * Speed reference ramps to the target in 1 s (same as the V/f run), a 0.6 N m
 * load is applied at 1.5 s. The motor that falls out of step under V/f at
 * 1500 rpm stays locked to its reference here, because the controller
 * measures the rotor angle and places the current where it makes torque.
 *
 * Output: CSV on stdout, one row per millisecond.                          */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "bench.h"

#define PI 3.141592653589793
#define RAMP_TIME    1.0
#define LOAD_TIME    1.5
#define LOAD_TORQUE  0.6
#define T_END        2.5

int main(int argc, char **argv)
{
    double target_rpm = (argc > 1) ? atof(argv[1]) : 1500.0;
    double w_target = target_rpm / 60.0 * 2 * PI;

    foc_config_t cfg;
    bench_default_config(&cfg);
    cfg.accel_max = (float)(w_target / RAMP_TIME);     /* same ramp as the V/f run */

    bench_t b;
    bench_init(&b, &cfg);
    foc_set_mode(&b.foc, FOC_MODE_SPEED);
    b.foc.w_target = (float)w_target;

    printf("t,speed_rpm,speed_ref_rpm,ia,ib,ic,id,iq,id_ref,iq_ref,vd,vq,torque,load\n");
    long n = (long)(T_END * BENCH_F_PWM);
    int log_every = (int)(BENCH_F_PWM / 1000.0);
    for (long k = 0; k < n; k++) {
        b.m.t_load = (b.t >= LOAD_TIME) ? LOAD_TORQUE : 0.0;
        if (k % log_every == 0) {
            double i[3];
            pmsm_phase_currents(&b.m, i);
            printf("%.4f,%.2f,%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.4f,%.3f\n",
                   b.t, b.m.x.wm * 60 / (2 * PI), b.foc.w_ref * 60 / (2 * PI),
                   i[0], i[1], i[2], b.m.x.id, b.m.x.iq, b.foc.id_ref, b.foc.iq_ref,
                   b.foc.v.d, b.foc.v.q, pmsm_torque(&b.m), b.m.t_load);
        }
        bench_period(&b);
    }
    return 0;
}
