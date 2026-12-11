/* Checks the FOC building blocks and the closed loops against the plant. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "foc_math.h"
#include "svpwm.h"
#include "pi.h"
#include "bench.h"
#include "motor_params.h"

#define PI 3.141592653589793

static int failures;

static void check_range(const char *name, double got, double lo, double hi)
{
    int ok = got >= lo && got <= hi;
    if (!ok) failures++;
    printf("  [%s] %-50s %10.4g   (expected %g .. %g)\n", ok ? "PASS" : "FAIL", name, got, lo, hi);
}

static double rpm(double w) { return w * 60.0 / (2 * PI); }

/* 1) Transforms: a balanced three-phase set becomes a constant dq vector. */
static void test_transforms(void)
{
    printf("Transforms:\n");
    double worst_d = 0, worst_q = 0, worst_rt = 0;
    for (int k = 0; k < 360; k++) {
        float th = (float)(k * PI / 180.0);
        float amp = 3.0f, phi = 0.4f;   /* current leads the d axis by 0.4 rad */
        float ia = amp * cosf(th + phi);
        float ib = amp * cosf(th + phi - 2.0f * (float)PI / 3.0f);
        dq_t i = park(clarke2(ia, ib), sinf(th), cosf(th));
        worst_d = fmax(worst_d, fabs(i.d - amp * cosf(phi)));
        worst_q = fmax(worst_q, fabs(i.q - amp * sinf(phi)));
        ab_t back = inv_park(i, sinf(th), cosf(th));
        worst_rt = fmax(worst_rt, fabs(back.alpha - ia));
    }
    check_range("max |id - A cos(phi)| over a revolution [A]", worst_d, 0, 1e-5);
    check_range("max |iq - A sin(phi)| over a revolution [A]", worst_q, 0, 1e-5);
    check_range("inverse Park round trip error [A]", worst_rt, 0, 1e-5);
}

/* 2) SVPWM through the inverter model reproduces the requested voltage,
 *    up to the linear limit Vdc/sqrt(3) (15 % above sine PWM's Vdc/2).      */
static void test_svpwm(void)
{
    printf("SVPWM:\n");
    inverter_t inv; inverter_init(&inv, 310.0);
    double worst = 0, dmin = 1, dmax = 0;
    float vlim = SVPWM_VMAX(310.0f);
    for (int k = 0; k < 3600; k++) {
        float th = (float)(k * PI / 1800.0);
        for (int r = 1; r <= 10; r++) {
            float mag = vlim * r / 10.0f;
            ab_t v = { mag * cosf(th), mag * sinf(th) };
            abc_t d = svpwm(v, 310.0f);
            double dd[3] = { d.a, d.b, d.c }, out[3];
            inverter_apply(&inv, dd, NULL, out);
            double al = (2 * out[0] - out[1] - out[2]) / 3.0, be = (out[1] - out[2]) / sqrt(3.0);
            worst = fmax(worst, hypot(al - v.alpha, be - v.beta));
            for (int i = 0; i < 3; i++) { dmin = fmin(dmin, dd[i]); dmax = fmax(dmax, dd[i]); }
        }
    }
    check_range("voltage error up to Vdc/sqrt(3) [V]", worst, 0, 1e-3);
    check_range("min duty at full circle", dmin, -1e-6, 1e-4);
    check_range("max duty at full circle", dmax, 1 - 1e-4, 1 + 1e-6);
    check_range("linear limit / sine-PWM limit", vlim / 155.0, 1.15, 1.16);
}

/* 3) Anti-windup: after a long saturation the output leaves the limit at once
 *    when the error changes sign.                                           */
static void test_pi_antiwindup(void)
{
    printf("PI anti-windup:\n");
    pi_t c; pi_init(&c, 1.0f, 100.0f, 1e-4f, -10.0f, 10.0f);
    for (int k = 0; k < 100000; k++) pi_step(&c, 50.0f, 0.0f);   /* 10 s deep in saturation */
    float u = pi_step(&c, -1.0f, 0.0f);
    check_range("output one step after the error flips", u, -10.0, 10.0 - 0.5);
    check_range("integrator stayed bounded", c.integ, -10.0, 10.0);
}

/* 4) Current loop, rotor locked: first-order step response at the design bandwidth. */
static void test_current_step_locked(void)
{
    printf("Current loop, locked rotor, iq step 0 -> 3 A (design bandwidth 500 Hz):\n");
    foc_config_t cfg; bench_default_config(&cfg);
    bench_t b; bench_init(&b, &cfg);
    b.m.mech = PMSM_MECH_FIXED;
    b.m.x.thm = 0.7 / MOTOR_POLE_PAIRS;            /* arbitrary electrical angle 0.7 rad */
    foc_set_mode(&b.foc, FOC_MODE_CURRENT);
    b.foc.iq_ref = 3.0f;

    double t63 = -1, peak = 0, worst_id = 0;
    for (int k = 0; k < 200; k++) {                 /* 20 ms */
        bench_period(&b);
        if (t63 < 0 && b.m.x.iq >= 0.632 * 3.0) t63 = b.t;
        peak = fmax(peak, b.m.x.iq);
        worst_id = fmax(worst_id, fabs(b.m.x.id));
    }
    /* ideal first order: tau = 1/(2 pi 500) = 0.32 ms, plus ~1.5 periods of delay */
    check_range("time to 63 % [ms]", t63 * 1e3, 0.3, 0.6);
    check_range("overshoot [%]", (peak / 3.0 - 1) * 100, 0, 10);
    check_range("steady-state iq [A]", b.m.x.iq, 2.99, 3.01);
    check_range("max |id| (no cross-talk at standstill) [A]", worst_id, 0, 0.05);
}

/* 5) Current loop at 3000 rpm: the decoupling feed-forward keeps d and q independent. */
static void test_current_step_at_speed(void)
{
    printf("Current loop at 3000 rpm (back-EMF 88 V), iq step 0 -> 3 A:\n");
    foc_config_t cfg; bench_default_config(&cfg);
    bench_t b; bench_init(&b, &cfg);
    b.m.mech = PMSM_MECH_FIXED;
    b.m.x.wm = 3000.0 / 60.0 * 2 * PI;
    foc_set_mode(&b.foc, FOC_MODE_CURRENT);

    for (int k = 0; k < 300; k++) bench_period(&b);   /* settle with zero current first */
    b.foc.iq_ref = 3.0f;
    double t0 = b.t, t63 = -1, worst_id = 0;
    for (int k = 0; k < 300; k++) {
        bench_period(&b);
        if (t63 < 0 && b.m.x.iq >= 0.632 * 3.0) t63 = b.t - t0;
        worst_id = fmax(worst_id, fabs(b.m.x.id));
    }
    check_range("time to 63 % [ms]", t63 * 1e3, 0.3, 0.6);
    check_range("steady-state iq [A]", b.m.x.iq, 2.97, 3.03);
    /* w L = 10 ohm couples the axes. The feed-forward uses currents measured one
     * period earlier, so some transient cross-talk remains (about 1.0 A without
     * decoupling, about 0.4 A with it); it must stay small and die out. */
    check_range("max |id| during the step / step size", worst_id / 3.0, 0, 0.15);
    check_range("|id| 30 ms after the step [A]", fabs(b.m.x.id), 0, 0.01);
}

/* 6) Speed loop: start to 1500 rpm, then reject a 0.6 N m load step. */
static void test_speed_loop(void)
{
    printf("Speed loop, ramp 0 -> 1500 rpm, then 0.6 N m load step (design bandwidth 40 Hz):\n");
    foc_config_t cfg; bench_default_config(&cfg);
    bench_t b; bench_init(&b, &cfg);
    foc_set_mode(&b.foc, FOC_MODE_SPEED);
    const double w_set = 1500.0 / 60.0 * 2 * PI;
    b.foc.w_target = (float)w_set;

    double t_settle = -1, peak = 0;
    for (int k = 0; k < 5000; k++) {                       /* 0.5 s */
        bench_period(&b);
        peak = fmax(peak, b.m.x.wm);
        if (fabs(b.m.x.wm - w_set) > 0.01 * w_set) t_settle = -1;
        else if (t_settle < 0) t_settle = b.t;
    }
    /* the ramp takes 0.1 s to 1500 rpm */
    check_range("settled within 1 % after [ms]", t_settle * 1e3, 100, 200);
    check_range("overshoot [%]", (peak / w_set - 1) * 100, 0, 3);
    check_range("speed at 0.5 s [rpm]", rpm(b.m.x.wm), 1495, 1505);

    b.m.t_load = 0.6;
    double dip = 1e9, t_load = b.t, t_rec = -1;
    for (int k = 0; k < 5000; k++) {
        bench_period(&b);
        dip = fmin(dip, b.m.x.wm);
        if (fabs(b.m.x.wm - w_set) > 0.01 * w_set) t_rec = -1;
        else if (t_rec < 0) t_rec = b.t - t_load;
    }
    double kt = 1.5 * MOTOR_POLE_PAIRS * MOTOR_PSI_F;
    /* order of magnitude of the dip: the loop needs ~1/ws to answer, meanwhile
     * the load decelerates the inertia: dw ~ T_load / (J ws) */
    double dip_est = 0.6 / (MOTOR_J * 2 * PI * cfg.bw_speed_hz);
    printf("  (estimate T_load / (J ws) = %.0f rpm)\n", rpm(dip_est));
    check_range("speed dip after the load step [rpm]", rpm(w_set - dip), 0.5 * rpm(dip_est), 1.5 * rpm(dip_est));
    check_range("back within 1 % after [ms]", t_rec * 1e3, 0, 200);
    check_range("steady iq = (T_load + B w) / Kt [A]", b.m.x.iq,
                (0.6 + MOTOR_B * w_set) / kt * 0.99, (0.6 + MOTOR_B * w_set) / kt * 1.01);
}

int main(void)
{
    test_transforms();
    test_svpwm();
    test_pi_antiwindup();
    test_current_step_locked();
    test_current_step_at_speed();
    test_speed_loop();
    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
