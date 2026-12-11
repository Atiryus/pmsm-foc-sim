/* Scenario: what each measurement imperfection does to the torque, and what
 * the firmware counter-measures recover.
 *
 * The motor runs at a fixed operating point (default 300 rpm, 0.3 N m) under
 * sensored FOC. Each case adds imperfections, settles, then records 0.5 s of
 * shaft torque and splits its ripple into harmonics of the electrical
 * frequency fe: an offset shows up at 1 fe, a gain mismatch at 2 fe and
 * dead-time at 6 fe.
 *
 * Usage: sim_sensing [rpm] [load]          -> summary table (CSV) on stdout
 *        sim_sensing trace <case> [rpm] [load] -> 1 ms torque/speed trace     */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bench.h"
#include "motor_params.h"

#define PI 3.141592653589793
#define DEADTIME 1e-6

typedef struct {
    const char *name;
    int offset, gain, adc_noise_enc, deadtime;   /* imperfections   */
    int calib, dt_comp;                          /* counter-measures */
} scenario_t;

static const scenario_t CASES[] = {
    { "ideal",                     0, 0, 0, 0, 0, 0 },
    { "offset",                    1, 0, 0, 0, 0, 0 },
    { "offset + calibration",      1, 0, 0, 0, 1, 0 },
    { "gain mismatch",             0, 1, 0, 0, 0, 0 },
    { "ADC + noise + encoder",     0, 0, 1, 0, 0, 0 },
    { "dead-time",                 0, 0, 0, 1, 0, 0 },
    { "dead-time + compensation",  0, 0, 0, 1, 0, 1 },
    { "all (no counter-measures)", 1, 1, 1, 1, 0, 0 },
    { "all + calibration + comp",  1, 1, 1, 1, 1, 1 },
};
#define N_CASES ((int)(sizeof CASES / sizeof CASES[0]))

typedef struct { double mean, pp, h1, h2, h6, rms_ripple, speed_pp; } result_t;

/* amplitude of the harmonic at frequency f in x[0..n) sampled at fs (single-bin DFT) */
static double harmonic(const double *x, int n, double fs, double f)
{
    double re = 0, im = 0;
    for (int k = 0; k < n; k++) { re += x[k] * cos(2 * PI * f * k / fs); im -= x[k] * sin(2 * PI * f * k / fs); }
    return 2.0 * hypot(re, im) / n;
}

static void setup(bench_t *b, const scenario_t *c, double rpm, double load)
{
    foc_config_t cfg;
    bench_default_config(&cfg);
    cfg.dt_comp = c->dt_comp ? (float)(DEADTIME * BENCH_F_PWM) : 0.0f;
    bench_init(b, &cfg);
    if (c->deadtime) b->inv.deadtime = DEADTIME;

    sensors_t s, typ;
    sensors_ideal(&s);
    sensors_typical(&typ);
    if (c->offset) { s.offset[0] = typ.offset[0]; s.offset[1] = typ.offset[1]; }
    if (c->gain)   { s.gain[0] = typ.gain[0];     s.gain[1] = typ.gain[1]; }
    if (c->adc_noise_enc) { s.bits = typ.bits; s.noise = typ.noise; s.enc_counts = typ.enc_counts; }
    bench_set_sensing(b, &s, c->calib);

    foc_set_mode(&b->foc, FOC_MODE_SPEED);
    b->foc.w_target = (float)(rpm / 60 * 2 * PI);
    b->m.t_load = load;
}

static result_t run(const scenario_t *c, double rpm, double load, FILE *trace)
{
    bench_t b;
    setup(&b, c, rpm, load);
    for (int k = 0; k < 10000; k++) bench_period(&b);           /* 1 s to settle */

    /* record an integer number of electrical periods close to 0.5 s */
    double fe = rpm / 60 * MOTOR_POLE_PAIRS;
    int n = (int)(round(0.5 * fe) / fe * BENCH_F_PWM);
    double *te = malloc(sizeof(double) * n), wmin = 1e9, wmax = -1e9;
    for (int k = 0; k < n; k++) {
        bench_period(&b);
        te[k] = pmsm_torque(&b.m);
        wmin = fmin(wmin, b.m.x.wm); wmax = fmax(wmax, b.m.x.wm);
        if (trace && k % 10 == 0)
            fprintf(trace, "%.4f,%.5f,%.3f,%.5f,%.5f\n", k / BENCH_F_PWM, te[k], b.m.x.wm * 60 / (2 * PI), b.m.x.id, b.m.x.iq);
    }
    result_t r = { 0 };
    double lo = 1e9, hi = -1e9;
    for (int k = 0; k < n; k++) { r.mean += te[k]; lo = fmin(lo, te[k]); hi = fmax(hi, te[k]); }
    r.mean /= n;
    for (int k = 0; k < n; k++) r.rms_ripple += (te[k] - r.mean) * (te[k] - r.mean);
    r.rms_ripple = sqrt(r.rms_ripple / n);
    r.pp = hi - lo;
    r.h1 = harmonic(te, n, BENCH_F_PWM, fe);
    r.h2 = harmonic(te, n, BENCH_F_PWM, 2 * fe);
    r.h6 = harmonic(te, n, BENCH_F_PWM, 6 * fe);
    r.speed_pp = (wmax - wmin) * 60 / (2 * PI);
    free(te);
    return r;
}

int main(int argc, char **argv)
{
    if (argc > 2 && strcmp(argv[1], "trace") == 0) {
        int c = atoi(argv[2]);
        double rpm = argc > 3 ? atof(argv[3]) : 300, load = argc > 4 ? atof(argv[4]) : 0.3;
        if (c < 0 || c >= N_CASES) return 1;
        printf("t,torque,speed_rpm,id,iq\n");
        run(&CASES[c], rpm, load, stdout);
        return 0;
    }
    double rpm = argc > 1 ? atof(argv[1]) : 300, load = argc > 2 ? atof(argv[2]) : 0.3;
    printf("case,mean_torque,ripple_rms,ripple_pp,h1_fe,h2_fe,h6_fe,speed_pp_rpm\n");
    for (int c = 0; c < N_CASES; c++) {
        result_t r = run(&CASES[c], rpm, load, NULL);
        printf("%s,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.3f\n",
               CASES[c].name, r.mean, r.rms_ripple, r.pp, r.h1, r.h2, r.h6, r.speed_pp);
    }
    return 0;
}
