/* Checks the motor and inverter models against closed-form solutions. */
#include <math.h>
#include <stdio.h>
#include "pmsm.h"
#include "inverter.h"

#define PI 3.141592653589793

static int failures;

static void check(const char *name, double got, double want, double rel_tol)
{
    double err = fabs(got - want) / (fabs(want) > 1e-12 ? fabs(want) : 1.0);
    int ok = err <= rel_tol;
    if (!ok) failures++;
    printf("  [%s] %-46s got %12.6g  want %12.6g  err %.1e\n",
           ok ? "PASS" : "FAIL", name, got, want, err);
}

static const double DT = 10e-6;   /* plant step [s] */

/* 1) Locked rotor, voltage on the d axis: first-order current rise V/R (1 - e^(-tR/L)). */
static void test_locked_rotor_step(void)
{
    pmsm_params_t p; pmsm_default_params(&p);
    pmsm_t m; pmsm_init(&m, &p);
    m.mech = PMSM_MECH_FIXED;              /* rotor held at theta = 0, so phase a is on d */

    const double V = 10.0;
    const double v[3] = { V, -V / 2, -V / 2 };
    const double tau = p.ld / p.rs;
    printf("Locked rotor step (tau = %.2f ms):\n", tau * 1e3);

    double t = 0.0;
    const double marks[] = { tau, 3 * tau, 10 * tau };
    for (int k = 0; k < 3; k++) {
        while (t < marks[k] - DT / 2) { pmsm_step(&m, v, DT); t += DT; }
        char name[64];
        snprintf(name, sizeof name, "id at t = %.0f tau", marks[k] / tau);
        check(name, m.x.id, V / p.rs * (1.0 - exp(-t / tau)), 1e-6);
    }
    check("iq stays zero", m.x.iq, 0.0, 1e-9);
    double i[3]; pmsm_phase_currents(&m, i);
    check("phase a current = id", i[0], m.x.id, 1e-9);
    check("ia + ib + ic = 0", i[0] + i[1] + i[2], 0.0, 1e-9);
}

/* 2) Shorted terminals at constant speed: steady short-circuit current and braking torque. */
static void test_short_circuit(void)
{
    pmsm_params_t p; pmsm_default_params(&p);
    pmsm_t m; pmsm_init(&m, &p);
    m.mech = PMSM_MECH_FIXED;
    m.x.wm = 1000.0 / 60.0 * 2 * PI;       /* 1000 rpm */

    const double v[3] = { 0, 0, 0 };
    for (double t = 0; t < 0.15; t += DT) pmsm_step(&m, v, DT);

    double we = p.pole_pairs * m.x.wm, R = p.rs, L = p.ld, psi = p.psi_f;
    double den = R * R + we * we * L * L;
    printf("Short circuit at 1000 rpm:\n");
    check("id = -we^2 L psi / (R^2 + we^2 L^2)", m.x.id, -we * we * L * psi / den, 1e-6);
    check("iq = -we R psi / (R^2 + we^2 L^2)", m.x.iq, -we * R * psi / den, 1e-6);
    double te = pmsm_torque(&m);
    double copper = 1.5 * R * (m.x.id * m.x.id + m.x.iq * m.x.iq);
    check("shaft power -Te*wm = copper loss", -te * m.x.wm, copper, 1e-6);
}

/* 3) Open terminals, free spin-down on viscous friction: w(t) = w0 e^(-tB/J). */
static void test_spin_down(void)
{
    pmsm_params_t p; pmsm_default_params(&p);
    pmsm_t m; pmsm_init(&m, &p);
    m.open_circuit = 1;
    m.x.wm = 300.0;

    const double v[3] = { 0, 0, 0 };
    double t = 0;
    while (t < 1.0 - DT / 2) { pmsm_step(&m, v, DT); t += DT; }
    printf("Open-circuit spin-down:\n");
    check("w(1 s) = w0 exp(-B t / J)", m.x.wm, 300.0 * exp(-p.b * t / p.j), 1e-8);
}

/* 4) Energy balance while accelerating from a rotating voltage:
 *    input energy = copper loss + friction loss + stored magnetic + kinetic energy. */
static void test_energy_balance(void)
{
    pmsm_params_t p; pmsm_default_params(&p);
    pmsm_t m; pmsm_init(&m, &p);
    inverter_t inv; inverter_init(&inv, 310.0);

    double e_in = 0, e_cu = 0, e_fr = 0;
    const double f = 20.0, Vamp = 40.0;    /* 20 Hz, 40 V peak phase voltage */
    for (double t = 0; t < 0.5; t += DT) {
        double v[3];
        for (int k = 0; k < 3; k++) v[k] = Vamp * cos(2 * PI * f * t - k * 2 * PI / 3);

        /* trapezoidal accumulation of powers over the step */
        double i0[3]; pmsm_phase_currents(&m, i0);
        double pin0 = v[0] * i0[0] + v[1] * i0[1] + v[2] * i0[2];
        double pcu0 = p.rs * (i0[0] * i0[0] + i0[1] * i0[1] + i0[2] * i0[2]);
        double pfr0 = p.b * m.x.wm * m.x.wm;
        pmsm_step(&m, v, DT);
        double i1[3]; pmsm_phase_currents(&m, i1);
        double pin1 = v[0] * i1[0] + v[1] * i1[1] + v[2] * i1[2];
        double pcu1 = p.rs * (i1[0] * i1[0] + i1[1] * i1[1] + i1[2] * i1[2]);
        double pfr1 = p.b * m.x.wm * m.x.wm;
        e_in += 0.5 * (pin0 + pin1) * DT;
        e_cu += 0.5 * (pcu0 + pcu1) * DT;
        e_fr += 0.5 * (pfr0 + pfr1) * DT;
    }
    double stored = pmsm_magnetic_energy(&m) + pmsm_kinetic_energy(&m);
    printf("Energy balance, 20 Hz open-loop drive for 0.5 s (speed %.0f rpm):\n",
           m.x.wm * 60 / (2 * PI));
    check("E_in = E_cu + E_friction + E_mag + E_kin", e_in, e_cu + e_fr + stored, 1e-4);
}

/* 5) Inverter: neutral-point removal and line voltages. */
static void test_inverter(void)
{
    inverter_t inv; inverter_init(&inv, 310.0);
    const double d[3] = { 0.9, 0.3, 0.45 };
    double v[3]; inverter_apply(&inv, d, NULL, v);
    printf("Inverter average model:\n");
    check("va + vb + vc = 0", v[0] + v[1] + v[2], 0.0, 1e-12);
    check("v_ab = (da - db) Vdc", v[0] - v[1], (0.9 - 0.3) * 310.0, 1e-12);
    const double dclip[3] = { 1.2, -0.1, 0.5 };
    inverter_apply(&inv, dclip, NULL, v);
    check("duty clamped to [0, 1]: v_ab = Vdc", v[0] - v[1], 310.0, 1e-12);
}

int main(void)
{
    test_locked_rotor_step();
    test_short_circuit();
    test_spin_down();
    test_energy_balance();
    test_inverter();
    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
