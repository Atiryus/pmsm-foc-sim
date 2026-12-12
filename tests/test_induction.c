/* Checks the induction motor model against the per-phase equivalent circuit
 * and against conservation of energy. */
#include <math.h>
#include <stdio.h>
#include "induction.h"
#include "induction_params.h"

#define PI 3.141592653589793

static int failures;

static void check(const char *name, double got, double want, double rel_tol)
{
    double err = fabs(got - want) / (fabs(want) > 1e-12 ? fabs(want) : 1.0);
    int ok = err <= rel_tol;
    if (!ok) failures++;
    printf("  [%s] %-50s got %12.6g  want %12.6g  err %.1e\n",
           ok ? "PASS" : "FAIL", name, got, want, err);
}

static const double DT = 10e-6;
static const double V_RATED = IM_RATED_VOLTAGE * 0.816496580927726;  /* line rms -> phase peak: sqrt(2/3) */

/* Balanced sine supply, value at the middle of the step. */
static void supply(double v_pk, double f, double t, double v[3])
{
    for (int k = 0; k < 3; k++) v[k] = v_pk * cos(2 * PI * f * t - k * 2 * PI / 3);
}

/* Peak of the stator current vector and mean torque over the last electrical period. */
static void run_fixed_speed(double slip, double v_pk, double f, double *i_pk, double *te)
{
    im_params_t p; im_default_params(&p);
    im_t m; im_init(&m, &p);
    m.mech = IM_MECH_FIXED;
    m.x.wm = (1.0 - slip) * 2 * PI * f / p.pole_pairs;

    double t = 0, v[3], t_end = 1.5;          /* rotor time constant Lr/Rr ~ 90 ms: 16 of them */
    double tq = 0, ia = 0; long n = 0;
    while (t < t_end) {
        supply(v_pk, f, t + DT / 2, v);
        im_step(&m, v, DT);
        t += DT;
        if (t > t_end - 1.0 / f) {
            double a, b; im_currents_ab(&m, &a, &b, 0, 0);
            ia += hypot(a, b); tq += im_torque(&m); n++;
        }
    }
    *i_pk = ia / n; *te = tq / n;
}

static void test_steady_state(void)
{
    im_params_t p; im_default_params(&p);
    printf("Fixed speed on a 230 V / 50 Hz supply vs the equivalent circuit:\n");
    const double slips[] = { 0.05, 0.27, 1.0, -0.05 };
    const char *what[] = { "rated", "breakdown", "locked rotor", "generating" };
    for (int k = 0; k < 4; k++) {
        double i, te, i_ref, pf;
        double te_ref = im_steady_state(&p, V_RATED, 50.0, slips[k], &i_ref, &pf);
        run_fixed_speed(slips[k], V_RATED, 50.0, &i, &te);
        char name[80];
        snprintf(name, sizeof name, "torque, s = %+.2f (%s)", slips[k], what[k]);
        check(name, te, te_ref, 2e-3);
        snprintf(name, sizeof name, "current, s = %+.2f (%s)", slips[k], what[k]);
        check(name, i, i_ref, 2e-3);
    }
}

/* The nameplate in induction_params.h follows from the parameters. */
static void test_nameplate(void)
{
    im_params_t p; im_default_params(&p);
    printf("Nameplate from the equivalent circuit:\n");
    double s = 1.0 - IM_RATED_SPEED / 1500.0, i, pf;
    double te = im_steady_state(&p, V_RATED, 50.0, s, &i, &pf);
    check("rated torque [N m]", te, IM_RATED_TORQUE, 5e-3);
    check("rated current [A rms]", i / sqrt(2.0), IM_RATED_CURRENT, 5e-3);
    check("rated output [W]", te * IM_RATED_SPEED * 2 * PI / 60, 750.0, 1e-2);
    double tmax = 0;
    for (double x = 0.01; x < 1.0; x += 0.001) {
        double t = im_steady_state(&p, V_RATED, 50.0, x, 0, 0);
        if (t > tmax) tmax = t;
    }
    check("breakdown / rated torque", tmax / IM_RATED_TORQUE, 2.4, 1e-2);
}

/* Direct-on-line start with a load: settles where motor torque = load + friction,
 * at the slip the equivalent circuit gives. Also checks energy conservation:
 * electrical input = copper losses + friction + load work + stored energy. */
static void test_dol_start_energy(void)
{
    im_params_t p; im_default_params(&p);
    im_t m; im_init(&m, &p);
    m.t_load = 3.0;
    printf("Direct-on-line start, 3 N m load:\n");

    double t = 0, v[3], e_in = 0, e_cu = 0, e_mech = 0, i_max = 0;
    while (t < 2.0) {
        supply(V_RATED, 50.0, t + DT / 2, v);
        /* trapezoidal rule on the powers before and after the step */
        double isa, isb, ira, irb, w0 = m.x.wm;
        im_currents_ab(&m, &isa, &isb, &ira, &irb);
        double va = (2 * v[0] - v[1] - v[2]) / 3, vb = (v[1] - v[2]) / sqrt(3.0);
        double pin0 = 1.5 * (va * isa + vb * isb);
        double pcu0 = 1.5 * (p.rs * (isa * isa + isb * isb) + p.rr * (ira * ira + irb * irb));
        double pm0 = (p.b * w0 + m.t_load) * w0;
        im_step(&m, v, DT);
        im_currents_ab(&m, &isa, &isb, &ira, &irb);
        double pin1 = 1.5 * (va * isa + vb * isb);
        double pcu1 = 1.5 * (p.rs * (isa * isa + isb * isb) + p.rr * (ira * ira + irb * irb));
        double pm1 = (p.b * m.x.wm + m.t_load) * m.x.wm;
        e_in += 0.5 * DT * (pin0 + pin1);
        e_cu += 0.5 * DT * (pcu0 + pcu1);
        e_mech += 0.5 * DT * (pm0 + pm1);
        i_max = fmax(i_max, hypot(isa, isb));
        t += DT;
    }
    double e_store = im_magnetic_energy(&m) + im_kinetic_energy(&m);
    check("energy: in = losses + work + stored", e_in, e_cu + e_mech + e_store, 1e-3);

    /* operating point: find the slip where the circuit torque balances load + friction */
    double lo = 1e-4, hi = 0.25;
    for (int k = 0; k < 60; k++) {
        double s = 0.5 * (lo + hi), wm = (1 - s) * 2 * PI * 50 / p.pole_pairs;
        if (im_steady_state(&p, V_RATED, 50.0, s, 0, 0) > m.t_load + p.b * wm) hi = s; else lo = s;
    }
    double rpm_ref = (1 - 0.5 * (lo + hi)) * 1500.0;
    check("final speed [rpm]", m.x.wm * 60 / (2 * PI), rpm_ref, 1e-4);
    printf("  (inrush peak %.1f A, %.1f x rated peak)\n", i_max, i_max / (IM_RATED_CURRENT * sqrt(2.0)));
}

/* Rotor flux builds up with the rotor time constant Lr/Rr when a DC current is
 * forced into a locked rotor (the d axis of a field-oriented drive). With a DC
 * voltage the stator current is V/Rs in steady state and the flux Lm * V/Rs. */
static void test_rotor_time_constant(void)
{
    im_params_t p; im_default_params(&p);
    im_t m; im_init(&m, &p);
    m.mech = IM_MECH_FIXED;
    printf("DC magnetisation, locked rotor:\n");
    const double V = 6.0, v[3] = { V, -V / 2, -V / 2 };
    for (double t = 0; t < 3.0; t += DT) im_step(&m, v, DT);
    double isa; im_currents_ab(&m, &isa, 0, 0, 0);
    check("stator current = V / Rs", isa, V / p.rs, 1e-6);
    check("rotor flux = Lm V / Rs", im_rotor_flux(&m), p.lm * V / p.rs, 1e-6);
    check("no torque from DC at standstill", im_torque(&m), 0.0, 1e-9);
}

int main(void)
{
    test_steady_state();
    test_nameplate();
    test_dol_start_energy();
    test_rotor_time_constant();
    printf(failures ? "\n%d FAILED\n" : "\nAll induction-motor tests passed.\n", failures);
    return failures ? 1 : 0;
}
