/* Scenario: how accurate is the sensorless angle, and where does it fail?
 *
 * The encoder controls the motor (sensored FOC) while the observer runs in
 * the background on the same measurements (obs_shadow), so its angle can be
 * compared with the true one at a steady speed, under 0.3 N m.
 *
 * Conditions (one effect at a time, like sim_sensing):
 *   ideal          exact sensors, no dead-time
 *   sensors        step-3 sensors (offset/gain after calibration, ADC, noise)
 *   dead-time      1 us dead-time, no compensation, exact sensors
 *   dt + comp      1 us dead-time with compensation
 *   hot motor      winding resistance +30 % (observer keeps 2.0 ohm)
 *   L -20 %        inductance 20 % low, as when the iron saturates (observer keeps 8 mH)
 *   all            sensors + dead-time + compensation + hot motor + L -20 %
 *
 * Output: CSV with rpm, condition, mean and rms angle error [deg], speed error [rpm]. */
#include <math.h>
#include <stdio.h>
#include "bench.h"
#include "motor_params.h"

#define PI 3.141592653589793

static const char *NAMES[] = { "ideal", "sensors", "dead-time", "dt + comp", "hot motor", "L -20 %", "all" };
#define N_COND 7

static void run(int cond, double rpm, double *mean, double *rms, double *werr)
{
    foc_config_t cfg;
    bench_default_config(&cfg);
    cfg.obs_shadow = 1;
    int all = cond == 6;
    int use_sensors = cond == 1 || all;
    int use_dt      = cond == 2 || cond == 3 || all;
    if (cond == 3 || all) cfg.dt_comp = (float)(1e-6 * BENCH_F_PWM);
    bench_t b;
    bench_init(&b, &cfg);
    if (use_dt) b.inv.deadtime = 1e-6;
    if (use_sensors) {
        sensors_t s;
        sensors_typical(&s);
        bench_set_sensing(&b, &s, 1);
    }
    if (cond == 4 || all) b.m.p.rs *= 1.3;
    if (cond == 5 || all) { b.m.p.ld *= 0.8; b.m.p.lq *= 0.8; }
    foc_set_mode(&b.foc, FOC_MODE_SPEED);
    b.foc.w_target = (float)(rpm / 60 * 2 * PI);
    b.m.t_load = 0.3;
    for (int k = 0; k < 15000; k++) bench_period(&b);
    double sum = 0, sq = 0, ws = 0;
    int n = 10000;
    for (int k = 0; k < n; k++) {
        bench_period(&b);
        double e = obs_angle(&b.foc.obs) - pmsm_theta_e(&b.m);
        while (e >  PI) e -= 2 * PI;
        while (e < -PI) e += 2 * PI;
        e *= 180 / PI;
        sum += e; sq += e * e;
        ws += b.foc.obs.w_filt / MOTOR_POLE_PAIRS - b.m.x.wm;
    }
    *mean = sum / n; *rms = sqrt(sq / n); *werr = ws / n * 60 / (2 * PI);
}

int main(void)
{
    const double rpms[] = { 30, 50, 75, 100, 150, 200, 300, 500, 750, 1000, 1500, 2000, 3000 };
    printf("rpm,condition,mean_err_deg,rms_err_deg,speed_err_rpm\n");
    for (int c = 0; c < N_COND; c++)
        for (unsigned r = 0; r < sizeof rpms / sizeof rpms[0]; r++) {
            double m, x, w;
            run(c, rpms[r], &m, &x, &w);
            printf("%.0f,%s,%.3f,%.3f,%.2f\n", rpms[r], NAMES[c], m, x, w);
        }
    return 0;
}
