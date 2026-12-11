/* Scenario: open-loop V/f start of the PMSM, then a load step.
 *
 * Usage: sim_vf [target_rpm]   (default 1500)
 *
 * This is how a basic VFD drives a motor: frequency ramps up, voltage follows
 * frequency (plus a low-speed boost), and nothing is measured. It is the
 * baseline that field-oriented control is compared against in later steps.
 *
 * Timing mirrors firmware: the "control" part runs once per PWM period
 * (10 kHz) and the plant is integrated with 10 substeps inside it.
 *
 * Expected result: below about 1000 rpm the drive is stable and carries the
 * load step; above about 1100 rpm the rotor's mechanical mode is undamped
 * (a PMSM has no rotor cage), the speed oscillates at ~60 Hz with growing
 * amplitude and the motor falls out of step. This is why a PMSM needs
 * either a stabilising loop on top of V/f or field-oriented control.
 *
 * Output: CSV on stdout, one row per millisecond.                          */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "pmsm.h"
#include "inverter.h"
#include "motor_params.h"

#define PI 3.141592653589793

#define F_PWM        10000.0
#define T_PWM        (1.0 / F_PWM)
#define SUBSTEPS     10

/* V/f profile: 0.5 V/Hz (100 V peak at the 200 Hz rated electrical frequency) + 5 V boost */
#define VF_SLOPE     0.5
#define VF_BOOST     5.0
#define RAMP_TIME    1.0            /* s to reach F_TARGET */
#define LOAD_TIME    1.5            /* s, load step applied */
#define LOAD_TORQUE  0.6            /* N m */
#define T_END        2.5

int main(int argc, char **argv)
{
    double target_rpm = (argc > 1) ? atof(argv[1]) : 1500.0;
    pmsm_params_t p; pmsm_default_params(&p);
    pmsm_t m; pmsm_init(&m, &p);
    const double F_TARGET = target_rpm / 60.0 * p.pole_pairs;   /* electrical Hz */
    inverter_t inv; inverter_init(&inv, DC_BUS_VOLTAGE);

    double theta_cmd = 0.0;     /* commanded electrical angle, integrated from frequency */
    int log_every = (int)(1e-3 / T_PWM);

    printf("t,f_cmd_hz,speed_rpm,speed_cmd_rpm,ia,ib,ic,id,iq,torque,load,v_peak\n");

    long n = (long)(T_END / T_PWM);
    for (long k = 0; k < n; k++) {
        double t = k * T_PWM;

        /* --- "firmware": runs once per PWM period, no measurements used --- */
        double f = (t < RAMP_TIME) ? F_TARGET * t / RAMP_TIME : F_TARGET;
        double v_pk = VF_BOOST + VF_SLOPE * f;
        double v_max = DC_BUS_VOLTAGE / 2.0;          /* sine PWM limit */
        if (v_pk > v_max) v_pk = v_max;
        theta_cmd = fmod(theta_cmd + 2 * PI * f * T_PWM, 2 * PI);

        double duty[3];
        for (int ph = 0; ph < 3; ph++) {
            double v = v_pk * cos(theta_cmd - ph * 2 * PI / 3);
            duty[ph] = 0.5 + v / DC_BUS_VOLTAGE;
        }

        /* --- plant --- */
        m.t_load = (t >= LOAD_TIME) ? LOAD_TORQUE : 0.0;
        double v_abc[3];
        inverter_apply(&inv, duty, NULL, v_abc);
        for (int s = 0; s < SUBSTEPS; s++) pmsm_step(&m, v_abc, T_PWM / SUBSTEPS);

        if (k % log_every == 0) {
            double i[3]; pmsm_phase_currents(&m, i);
            printf("%.4f,%.3f,%.2f,%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.2f\n",
                   t, f, m.x.wm * 60 / (2 * PI), f / p.pole_pairs * 60,
                   i[0], i[1], i[2], m.x.id, m.x.iq, pmsm_torque(&m), m.t_load, v_pk);
        }
    }
    return 0;
}
