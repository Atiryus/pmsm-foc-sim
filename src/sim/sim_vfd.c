/* Scenario: the induction motor on the classic V/f drive.
 *
 * Usage: sim_vfd f_set t_accel load t_load features [t_end]
 *   f_set     output frequency set-point [Hz]
 *   t_accel   ramp time 0 -> 50 Hz [s]
 *   load      load torque [N m], applied at t_load [s] (0 = from the start)
 *   features  any of: plain | boostNN (manual boost NN V) | auto | slip | limit,
 *             joined with '+', e.g. auto+slip+limit
 *   t_end     length of the run [s], default 3
 *
 * Output: CSV on stdout, one row per millisecond.                          */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "im_bench.h"

int main(int argc, char **argv)
{
    if (argc < 6) {
        fprintf(stderr, "usage: sim_vfd f_set t_accel load t_load features [t_end]\n");
        return 1;
    }
    double f_set = atof(argv[1]), load = atof(argv[3]), t_load = atof(argv[4]);
    const char *feat = argv[5];
    double t_end = argc > 6 ? atof(argv[6]) : 3.0;

    vfd_config_t c;
    im_bench_default_config(&c);
    c.t_accel = c.t_decel = (float)atof(argv[2]);
    const char *b = strstr(feat, "boost");
    if (b) c.boost_v = (float)atof(b + 5);
    c.auto_boost = strstr(feat, "auto") != NULL;
    c.slip_comp  = strstr(feat, "slip") != NULL;
    c.i_limit_on = strstr(feat, "limit") != NULL;

    im_bench_t bench;
    im_bench_init(&bench, &c);
    vfd_set_frequency(&bench.vfd, (float)f_set);

    printf("t,f_out,f_ref,speed_rpm,ref_rpm,i_peak,torque,torque_est,load,v_peak,limiting\n");
    long n = (long)(t_end * IMB_F_PWM + 0.5), every = (long)(1e-3 * IMB_F_PWM);
    for (long k = 0; k < n; k++) {
        bench.m.t_load = (bench.t >= t_load) ? load : 0.0;
        im_bench_period(&bench);
        if (k % every == 0) {
            const vfd_t *v = &bench.vfd;
            printf("%.4f,%.3f,%.3f,%.2f,%.2f,%.4f,%.4f,%.4f,%.2f,%.2f,%d\n",
                   bench.t, v->f_out, v->f_ref, im_bench_rpm(&bench),
                   v->f_ref * 60.0 / c.pole_pairs, v->i_mag, im_torque(&bench.m),
                   v->t_est, bench.m.t_load, fabs(v->v_dq.q), v->limiting);
        }
    }
    return 0;
}
