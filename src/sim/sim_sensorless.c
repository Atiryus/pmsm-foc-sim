/* Scenario: sensorless start from standstill, then a load step.
 *
 * Usage: sim_sensorless [target_rpm] [start_load] [step_load] [typical]
 *        defaults 1500 rpm, 0.2 N m, 0.6 N m (load = magnitude, always opposes
 *        rotation; a negative rpm runs the motor in reverse); "typical" adds the step-3 sensor
 *        imperfections and 1 us dead-time, with calibration and compensation.
 *
 * The rotor first lines up with a 2 A vector ramped up at a fixed angle (0.2 s),
 * then I/f starts (2 A rotated at a 1000 rpm/s ramp), the observer
 * locks on the back-EMF, at 300 rpm the control angle slides to the observer
 * angle over 50 ms and the speed loop takes over. The encoder is not used by
 * the controller; the true angle is only logged to measure the estimate.
 *
 * Output: CSV on stdout, one row per millisecond.                          */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bench.h"
#include "motor_params.h"

#define PI 3.141592653589793
#define LOAD_TIME 1.5
#define T_END     2.5

int main(int argc, char **argv)
{
    double rpm   = argc > 1 ? atof(argv[1]) : 1500.0;
    double load0 = argc > 2 ? atof(argv[2]) : 0.2;
    double load1 = argc > 3 ? atof(argv[3]) : 0.6;
    int typical  = argc > 4 && strcmp(argv[4], "typical") == 0;

    foc_config_t cfg;
    bench_default_config(&cfg);
    cfg.sensorless = 1;
    cfg.accel_max = (float)(fabs(rpm) / 60 * 2 * PI / 1.0);     /* same 1 s ramp as the other scenarios */
    cfg.bw_speed_hz = 20.0f;      /* sensorless: well below the 50 Hz PLL that supplies the speed */
    if (getenv("PLL_BW")) cfg.pll_bw_hz = (float)atof(getenv("PLL_BW"));
    if (getenv("W_BW"))   cfg.bw_speed_hz = (float)atof(getenv("W_BW"));
    if (typical) cfg.dt_comp = (float)(1e-6 * BENCH_F_PWM);
    bench_t b;
    bench_init(&b, &cfg);
    if (typical) {
        sensors_t s;
        sensors_typical(&s);
        b.inv.deadtime = 1e-6;
        bench_set_sensing(&b, &s, 1);
        b.t = 0.0;                             /* time axis starts after calibration */
    }
    if (getenv("THETA0"))                      /* initial rotor angle, electrical degrees */
        b.m.x.thm = atof(getenv("THETA0")) * PI / 180 / MOTOR_POLE_PAIRS;
    foc_set_mode(&b.foc, FOC_MODE_SPEED);
    b.foc.w_target = (float)(rpm / 60 * 2 * PI);

    printf("t,speed_rpm,speed_est_rpm,speed_ref_rpm,state,angle_err_deg,id,iq,torque,load\n");
    long n = (long)(T_END * BENCH_F_PWM);
    for (long k = 0; k < n; k++) {
        b.m.t_load = b.t >= LOAD_TIME ? load1 : load0;
        if (k % 10 == 0) {
            double err = b.foc.theta_e - pmsm_theta_e(&b.m);   /* control angle vs true angle */
            while (err >  PI) err -= 2 * PI;
            while (err < -PI) err += 2 * PI;
            double ref = b.foc.sl >= SL_MERGE ? b.foc.w_ref : b.foc.w_ol;
            printf("%.4f,%.2f,%.2f,%.2f,%d,%.3f,%.4f,%.4f,%.4f,%.3f\n",
                   b.t, b.m.x.wm * 60 / (2 * PI), b.foc.obs.w_filt / b.foc.cfg.pole_pairs * 60 / (2 * PI),
                   ref * 60 / (2 * PI), (int)b.foc.sl, err * 180 / PI,
                   b.m.x.id, b.m.x.iq, pmsm_torque(&b.m), b.m.t_load);
        }
        bench_period(&b);
    }
    return 0;
}
