/* Scenarios for step 6: the V/f drive with its DC link and protections.
 *
 * Usage: sim_protect scenario variant
 *
 *   decel  none | ovstall | brake
 *          50 Hz, 4x the inertia (a flywheel-type load), then stop in 1 s.
 *   dip    search | nosearch
 *          40 Hz with 0.5 N m, the mains drops out for 0.3 s at 1.0 s.
 *   jam    nolimit | limit
 *          25 Hz with 2 N m, the load jams to 20 N m at 1.0 s.
 *   ol     -
 *          25 Hz with 1.5 x rated torque, until the I^2 t protection trips.
 *
 * Output: CSV on stdout, one row per millisecond (every 10 ms for "ol").   */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "im_bench.h"
#include "induction_params.h"

int main(int argc, char **argv)
{
    if (argc < 3) {
        fprintf(stderr, "usage: sim_protect decel|dip|jam|ol variant\n");
        return 1;
    }
    const char *sc = argv[1], *var = argv[2];

    vfd_config_t c;
    im_bench_default_config(&c);
    c.auto_boost = 1;
    c.slip_comp = 1;
    c.i_limit_on = 1;
    prot_config_t pc;
    protect_default_config(&pc);

    double t_end = 3.0, f1 = 50.0, load = 0.0;
    int every_ms = 1;
    if (!strcmp(sc, "decel")) {
        t_end = 12.0; c.t_accel = 2.0f; c.t_decel = 1.0f;
        c.ov_stall_on = !strcmp(var, "ovstall");
        pc.brake_on = !strcmp(var, "brake");
    } else if (!strcmp(sc, "dip")) {
        f1 = 40.0; load = 0.5; t_end = 3.0;
    } else if (!strcmp(sc, "jam")) {
        f1 = 25.0; load = 2.0; t_end = 2.0;
        c.i_limit_on = !strcmp(var, "limit");
    } else if (!strcmp(sc, "ol")) {
        f1 = 25.0; t_end = 120.0; every_ms = 10;
    } else {
        fprintf(stderr, "unknown scenario %s\n", sc);
        return 1;
    }

    im_bench_t b;
    im_bench_init(&b, &c);
    if (!strcmp(sc, "decel")) b.m.p.j *= 4.0;
    im_bench_enable_protection(&b, &pc);
    b.speed_search = !strcmp(var, "search");
    vfd_set_frequency(&b.vfd, (float)f1);

    printf("t,f_out,speed_rpm,i_peak,vdc,state,fault,brake,theta,mains,load,search\n");
    long n = (long)(t_end * IMB_F_PWM + 0.5), every = (long)(every_ms * 1e-3 * IMB_F_PWM);
    int last_trips = 0;
    for (long k = 0; k < n; k++) {
        double t = b.t;
        if (!strcmp(sc, "decel") && t >= 2.5) vfd_set_frequency(&b.vfd, 0.0f);
        if (!strcmp(sc, "dip")) b.bus.mains_on = !(t >= 1.0 && t < 1.3);
        if (!strcmp(sc, "jam")) load = t >= 1.0 ? 20.0 : 2.0;
        if (!strcmp(sc, "ol")) load = t >= 1.0 ? 1.5 * IM_RATED_TORQUE : 0.0;
        b.m.t_load = load;
        im_bench_period(&b);
        if (b.prot.trips != last_trips) {
            last_trips = b.prot.trips;
            fprintf(stderr, "t = %.4f s: trip %s (%d)\n", b.t, fault_name(b.prot.fault), last_trips);
        }
        if (k % every == 0) {
            double i[3];
            im_phase_currents(&b.m, i);
            double imag = hypot(i[0], (i[0] + 2.0 * i[1]) / sqrt(3.0));
            printf("%.4f,%.3f,%.2f,%.4f,%.2f,%d,%d,%d,%.4f,%d,%.2f,%d\n",
                   b.t, b.gates ? b.vfd.f_out : 0.0, im_bench_rpm(&b), imag, b.bus.v,
                   b.prot.state, b.prot.fault, b.bus.brake_on, b.prot.theta,
                   b.bus.mains_on, b.m.t_load, b.gates && b.vfd.mode == VFD_SEARCH);
        }
    }
    fprintf(stderr, "end: state %d, fault %s, trips %d, brake energy %.1f J\n",
            b.prot.state, fault_name(b.prot.fault), b.prot.trips, b.bus.e_brake);
    return 0;
}
