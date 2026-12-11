/* Measurement imperfections: sensor and inverter models, the firmware's
 * counter-measures, and the torque harmonic each imperfection produces.
 *
 * Harmonic tests run in current mode with the speed held fixed (dynamometer),
 * so the speed loop does not reshape the ripple and the result can be
 * compared with a closed-form value.                                       */
#include <math.h>
#include <stdio.h>
#include "bench.h"
#include "motor_params.h"

#define PI 3.141592653589793

static int failures;

static void check_range(const char *name, double got, double lo, double hi)
{
    int ok = got >= lo && got <= hi;
    if (!ok) failures++;
    printf("  [%s] %-52s %10.4g   (expected %g .. %g)\n", ok ? "PASS" : "FAIL", name, got, lo, hi);
}

static const double KT = 1.5 * MOTOR_POLE_PAIRS * MOTOR_PSI_F;

/* 1) ADC conversion and encoder resolution */
static void test_conversion(void)
{
    printf("ADC and encoder:\n");
    sensors_t s; sensors_ideal(&s); s.bits = 12; s.enc_counts = 10000;
    current_sense_t cs; cs_init(&cs, 12, (float)s.range, 1); cs.calibrated = 1;
    double worst = 0, worst_th = 0;
    for (int k = 0; k <= 2000; k++) {
        double i[3] = { -11.0 + 22.0 * k / 2000, 0.37, 0 };
        double th = 2 * PI * k / 2001.0;
        sensor_reading_t r; sensors_read(&s, i, th, &r);
        float ia, ib; cs_convert(&cs, (float)r.adc[0], (float)r.adc[1], &ia, &ib);
        worst = fmax(worst, fabs(ia - i[0]));
        double thm = r.enc * 2 * PI / 10000;
        worst_th = fmax(worst_th, th - thm);
    }
    double lsb = 12.0 / 2048;
    check_range("max conversion error / LSB (12 bit, +/-12 A)", worst / lsb, 0, 0.5001);
    check_range("max encoder angle error / count", worst_th / (2 * PI / 10000), 0, 1.0);
}

/* 2) Offset calibration with the PWM off: zero point within a fraction of an LSB. */
static void test_calibration(void)
{
    printf("Start-up offset calibration (1024 samples, typical sensors):\n");
    foc_config_t cfg; bench_default_config(&cfg);
    bench_t b; bench_init(&b, &cfg);
    sensors_t s; sensors_typical(&s);
    bench_set_sensing(&b, &s, 1);
    double lsb = s.range / 2048;
    double true_zero_a = 2048 + s.offset[0] / lsb, true_zero_b = 2048 + s.offset[1] / lsb;
    check_range("calibration time [ms]", b.t * 1e3, 102, 103);
    check_range("residual offset, phase a [mA]", fabs(b.cs.zero[0] - true_zero_a) * lsb * 1e3, 0, 3);
    check_range("residual offset, phase b [mA]", fabs(b.cs.zero[1] - true_zero_b) * lsb * 1e3, 0, 3);
    check_range("offset before calibration, phase a [mA]", fabs(2048 - true_zero_a) * lsb * 1e3, 100, 140);
}

/* 3) Dead-time in the inverter model: each leg loses sign(i) * td/T * Vdc. */
static void test_deadtime_model(void)
{
    printf("Inverter dead-time (1 us at 10 kHz, 310 V):\n");
    inverter_t inv; inverter_init(&inv, 310.0); inv.deadtime = 1e-6; inv.tpwm = 1e-4;
    const double d[3] = { 0.6, 0.4, 0.5 }, i[3] = { 5.0, -2.5, -2.5 };
    double v[3]; inverter_apply(&inv, d, i, v);
    double expect = (0.6 - 0.4) * 310.0 - 2 * 0.01 * 310.0;   /* a loses 1 %, b gains 1 % */
    check_range("v_ab with dead-time [V]", v[0] - v[1], expect - 1e-6, expect + 1e-6);
    double i0[3] = { 0, 0, 0 };
    inverter_apply(&inv, d, i0, v);
    check_range("no effect at zero current: v_ab [V]", v[0] - v[1], 62.0 - 1e-9, 62.0 + 1e-9);
}

/* Run current mode at a fixed speed and return torque harmonics at 1, 2, 6 x fe. */
typedef struct { double h1, h2, h6, mean; } harm_t;

static double dft(const double *x, int n, double f)
{
    double re = 0, im = 0;
    for (int k = 0; k < n; k++) {
        re += x[k] * cos(2 * PI * f * k / BENCH_F_PWM);
        im -= x[k] * sin(2 * PI * f * k / BENCH_F_PWM);
    }
    return 2.0 * hypot(re, im) / n;
}

static harm_t harmonics(const sensors_t *s, int calibrate, double deadtime, int comp, double rpm, double iq)
{
    static double te[20000];
    foc_config_t cfg; bench_default_config(&cfg);
    cfg.dt_comp = comp ? (float)(deadtime * BENCH_F_PWM) : 0.0f;
    bench_t b; bench_init(&b, &cfg);
    b.inv.deadtime = deadtime;
    bench_set_sensing(&b, s, calibrate);
    b.m.mech = PMSM_MECH_FIXED;
    b.m.x.wm = rpm / 60 * 2 * PI;
    b.foc.w_m = (float)b.m.x.wm;                 /* speed estimate already settled */
    foc_set_mode(&b.foc, FOC_MODE_CURRENT);
    b.foc.iq_ref = (float)iq;
    for (int k = 0; k < 3000; k++) bench_period(&b);
    double fe = rpm / 60 * MOTOR_POLE_PAIRS;
    int n = (int)(round(1.0 * fe) / fe * BENCH_F_PWM);   /* whole electrical periods, ~1 s */
    if (n > 20000) n = 20000;
    harm_t h = { 0 };
    for (int k = 0; k < n; k++) { bench_period(&b); te[k] = pmsm_torque(&b.m); h.mean += te[k]; }
    h.mean /= n;
    h.h1 = dft(te, n, fe); h.h2 = dft(te, n, 2 * fe); h.h6 = dft(te, n, 6 * fe);
    return h;
}

/* The closed forms below assume the current loop follows its reference exactly,
 * which holds well below its 500 Hz bandwidth: at 300 rpm fe = 20 Hz, 2 fe = 40 Hz.
 * (At 1500 rpm the 100 / 200 Hz ripple is passed only by about 0.93 by the loop,
 * which the simulation shows; the formulas then overestimate by that factor.)   */

/* 4) Offset -> torque ripple at 1 fe of amplitude Kt * |offset vector|; calibration removes it. */
static void test_offset_ripple(void)
{
    printf("Offset +0.12 / -0.08 A at 300 rpm, iq = 1.5 A, speed held:\n");
    sensors_t s; sensors_ideal(&s); s.offset[0] = 0.12; s.offset[1] = -0.08;
    double oa = s.offset[0], ob = (s.offset[0] + 2 * s.offset[1]) / sqrt(3.0);
    double expect = KT * hypot(oa, ob);
    harm_t h = harmonics(&s, 0, 0, 0, 300, 1.5);
    printf("  (closed form: Kt * |offset vector| = %.4f N m)\n", expect);
    check_range("1 fe ripple / closed form", h.h1 / expect, 0.97, 1.03);
    check_range("2 fe and 6 fe stay small (rel. to 1 fe)", fmax(h.h2, h.h6) / h.h1, 0, 0.05);
    harm_t c = harmonics(&s, 1, 0, 0, 300, 1.5);
    check_range("1 fe ripple after calibration [N m]", c.h1, 0, 1e-4);
}

/* 5) Gain mismatch -> 2 fe ripple of amplitude Kt * n * iq, n = negative-sequence part of the gain matrix. */
static void test_gain_ripple(void)
{
    printf("Gain +2 %% / -1 %% at 300 rpm, iq = 1.5 A, speed held:\n");
    sensors_t s; sensors_ideal(&s); s.gain[0] = 1.02; s.gain[1] = 0.99;
    /* measured alpha-beta = M * true, M = [[ga, 0], [(ga-gb)/sqrt3, gb]];
     * its symmetric traceless part has magnitude n and turns into a 2 fe ripple */
    double ga = s.gain[0], gb = s.gain[1];
    double m11 = ga, m12 = 0, m21 = (ga - gb) / sqrt(3.0), m22 = gb;
    double g0 = 0.5 * (m11 + m22);
    double n = hypot(0.5 * (m11 - m22), 0.5 * (m12 + m21));
    double expect = KT * n / g0 * 1.5;
    harm_t h = harmonics(&s, 1, 0, 0, 300, 1.5);
    printf("  (closed form: Kt * n / g0 * iq = %.5f N m)\n", expect);
    check_range("2 fe ripple / closed form", h.h2 / expect, 0.95, 1.05);
    check_range("1 fe and 6 fe stay small (rel. to 2 fe)", fmax(h.h1, h.h6) / h.h2, 0, 0.05);
}

/* 6) Dead-time -> 6 fe ripple; compensation cuts it. */
static void test_deadtime_ripple(void)
{
    printf("Dead-time 1 us at 300 rpm, iq = 0.75 A, speed held:\n");
    sensors_t s; sensors_ideal(&s);
    harm_t h = harmonics(&s, 0, 1e-6, 0, 300, 0.75);
    harm_t c = harmonics(&s, 0, 1e-6, 1, 300, 0.75);
    check_range("6 fe ripple without compensation [N m]", h.h6, 1e-3, 1e-1);
    check_range("1 fe and 2 fe stay small (rel. to 6 fe)", fmax(h.h1, h.h2) / h.h6, 0, 0.05);
    check_range("6 fe reduction by compensation [x]", h.h6 / c.h6, 5, 1e9);
    check_range("mean torque kept [N m]", c.mean, KT * 0.75 * 0.99, KT * 0.75 * 1.01);
}

int main(void)
{
    test_conversion();
    test_calibration();
    test_deadtime_model();
    test_offset_ripple();
    test_gain_ripple();
    test_deadtime_ripple();
    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
