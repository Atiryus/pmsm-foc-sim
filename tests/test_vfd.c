/* Checks the V/f drive on the induction motor: what each feature promises. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "im_bench.h"
#include "induction_params.h"

#define PI 3.141592653589793

static int failures;

static void check(const char *name, double got, double want, double tol_abs)
{
    int ok = fabs(got - want) <= tol_abs;
    if (!ok) failures++;
    printf("  [%s] %-52s got %10.4g  want %10.4g +- %.3g\n",
           ok ? "PASS" : "FAIL", name, got, want, tol_abs);
}

static void check_below(const char *name, double got, double limit)
{
    int ok = got <= limit;
    if (!ok) failures++;
    printf("  [%s] %-52s got %10.4g  limit %8.4g\n", ok ? "PASS" : "FAIL", name, got, limit);
}

typedef struct {
    double rpm, i_peak, i_max, torque, torque_est, psi_s;
} result_t;

/* Runs f_set with the given features; load applied at t_load; averages the
 * last 0.2 s. i_max is the largest current vector over the whole run. */
static double g_t_decel;   /* > 0: deceleration time, else same as t_accel */

static result_t run(double f_set, double t_accel, double load, double t_load, double t_end,
                    const char *feat, double f_after, double t_after)
{
    vfd_config_t c;
    im_bench_default_config(&c);
    c.t_accel = c.t_decel = (float)t_accel;
    if (g_t_decel > 0) c.t_decel = (float)g_t_decel;
    c.auto_boost = strstr(feat, "auto") != NULL;
    c.slip_comp  = strstr(feat, "slip") != NULL;
    c.i_limit_on = strstr(feat, "limit") != NULL;
    const char *b = strstr(feat, "boost");
    if (b) c.boost_v = 12.0f;

    im_bench_t bench;
    im_bench_init(&bench, &c);
    vfd_set_frequency(&bench.vfd, (float)f_set);
    result_t r;
    memset(&r, 0, sizeof r);
    long n = 0;
    while (bench.t < t_end) {
        if (t_after > 0 && bench.t >= t_after) vfd_set_frequency(&bench.vfd, (float)f_after);
        bench.m.t_load = bench.t >= t_load ? load : 0.0;
        im_bench_period(&bench);
        r.i_max = fmax(r.i_max, bench.vfd.i_mag);
        if (bench.t > t_end - 0.2) {
            r.rpm += im_bench_rpm(&bench);
            r.i_peak += bench.vfd.i_mag;
            r.torque += im_torque(&bench.m);
            r.torque_est += bench.vfd.t_est;
            r.psi_s += hypot(bench.m.x.psa, bench.m.x.psb);
            n++;
        }
    }
    r.rpm /= n; r.i_peak /= n; r.torque /= n; r.torque_est /= n; r.psi_s /= n;
    return r;
}

static const double T_RATED = IM_RATED_TORQUE;

static void test_low_speed(void)
{
    printf("5 Hz (150 rpm) with rated load:\n");
    result_t plain = run(5, 1, T_RATED, 1.5, 3, "plain", 0, 0);
    result_t boost = run(5, 1, T_RATED, 1.5, 3, "boost", 0, 0);
    result_t full  = run(5, 1, T_RATED, 1.5, 3, "auto+slip", 0, 0);
    check("plain V/f: stalls", plain.rpm, 0.0, 0.5);
    check_below("manual 12 V boost: carries it, but sags (rpm)", boost.rpm, 120.0);
    check("automatic boost + slip compensation: holds 150 rpm", full.rpm, 150.0, 1.5);

    result_t boost0 = run(5, 1, 0, 9, 1.5, "boost", 0, 0);
    result_t auto0  = run(5, 1, 0, 9, 1.5, "auto", 0, 0);
    printf("  (no-load current: manual boost %.2f A, automatic %.2f A)\n", boost0.i_peak, auto0.i_peak);
    check_below("automatic boost: no-load current below manual boost's", auto0.i_peak, 0.75 * boost0.i_peak);
}

/* Automatic boost holds the stator flux at v_base / w_base at every frequency,
 * loaded or not, so the no-load current is the same everywhere. */
static void test_constant_flux(void)
{
    const double psi_rated = IM_RATED_VOLTAGE * sqrt(2.0 / 3.0) / (2 * PI * IM_RATED_FREQ);
    printf("Automatic boost, stator flux (rated %.3f Wb):\n", psi_rated);
    const double fs[] = { 2, 5, 10, 25, 40 };
    double i0 = 0;
    for (int k = 0; k < 5; k++) {
        result_t nl = run(fs[k], 1, 0, 9, 1.5, "auto", 0, 0);
        result_t fl = run(fs[k], 1, T_RATED, 1.0, 2.5, "auto", 0, 0);
        char name[80];
        snprintf(name, sizeof name, "%2.0f Hz, no load: |psi_s|", fs[k]);
        check(name, nl.psi_s, psi_rated, 0.01 * psi_rated);
        snprintf(name, sizeof name, "%2.0f Hz, rated load: |psi_s|", fs[k]);
        check(name, fl.psi_s, psi_rated, 0.01 * psi_rated);
        if (k == 0) i0 = nl.i_peak;
        snprintf(name, sizeof name, "%2.0f Hz, no-load current equals 2 Hz value", fs[k]);
        check(name, nl.i_peak, i0, 0.02 * i0);
    }
}

/* Slip compensation: the rotor turns at the set speed with rated load, in both
 * directions; the torque estimate behind it matches the motor. */
static void test_slip_compensation(void)
{
    printf("Slip compensation, rated load:\n");
    const double fs[] = { 2, 10, 25, 40, -25 };
    for (int k = 0; k < 5; k++) {
        double f = fs[k];
        result_t r = run(f, 1, T_RATED, 1.5, 3.5, "auto+slip", 0, 0);
        char name[80];
        snprintf(name, sizeof name, "%+3.0f Hz: speed [rpm]", f);
        check(name, r.rpm, f * 30.0, 1.0);
        snprintf(name, sizeof name, "%+3.0f Hz: torque estimate [N m]", f);
        check(name, r.torque_est, r.torque, 0.02 * fabs(r.torque));
    }
    result_t no = run(25, 1, T_RATED, 1.5, 3.5, "auto", 0, 0);
    printf("  (without it the speed at 25 Hz sags to %.1f rpm)\n", no.rpm);
    check_below("without slip compensation: sags by more than 50 rpm", no.rpm, 700.0);
}

/* Current limit: a ramp ten times too fast for the inertia. */
static void test_current_limit(void)
{
    vfd_config_t c; im_bench_default_config(&c);
    double lim = c.i_limit;
    printf("Current limit (%.2f A peak = 1.5 x rated):\n", lim);
    result_t no  = run(50, 0.1, 3.0, 0, 1.0, "auto+slip", 0, 0);
    result_t yes = run(50, 0.1, 3.0, 0, 1.0, "auto+slip+limit", 0, 0);
    printf("  (0.1 s ramp, 3 N m: peak %.2f A without, %.2f A with the limit)\n", no.i_max, yes.i_max);
    check_below("0.1 s ramp: peak at most 1.5 x limit", yes.i_max, 1.5 * lim);
    check_below("0.1 s ramp: peak cut by at least 40 %", yes.i_max, 0.6 * no.i_max);
    check("0.1 s ramp: still reaches 1500 rpm", yes.rpm, 1500.0, 1.5);
    result_t mid = run(50, 0.3, 3.0, 0, 1.5, "auto+slip+limit", 0, 0);
    check_below("0.3 s ramp: peak at most 1.25 x limit", mid.i_max, 1.25 * lim);
    result_t pl = run(50, 0.1, 3.0, 0, 1.0, "plain+limit", 0, 0);
    check_below("0.1 s ramp, plain V/f: peak at most 1.15 x limit", pl.i_max, 1.15 * lim);

    /* braking: 50 -> 10 Hz in 0.1 s at no load; the limit holds the frequency up */
    g_t_decel = 0.1;
    result_t dn  = run(50, 1.0, 0, 9, 2.5, "auto+slip", 10, 1.5);
    result_t dnl = run(50, 1.0, 0, 9, 2.5, "auto+slip+limit", 10, 1.5);
    g_t_decel = 0;
    printf("  (0.1 s deceleration 50 -> 10 Hz: peak %.2f A without, %.2f A with the limit)\n", dn.i_max, dnl.i_max);
    check_below("fast deceleration: peak at most 1.15 x limit", dnl.i_max, 1.15 * lim);
    check("fast deceleration: ends at 300 rpm", dnl.rpm, 300.0, 1.0);
}

int main(void)
{
    test_low_speed();
    test_constant_flux();
    test_slip_compensation();
    test_current_limit();
    printf(failures ? "\n%d FAILED\n" : "\nAll V/f drive tests passed.\n", failures);
    return failures ? 1 : 0;
}
