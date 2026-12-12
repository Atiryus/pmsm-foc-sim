/* Sensorless FOC: observer accuracy, start-up with I/f and handover,
 * load step, reverse direction, and the observer's known error terms.
 *
 * Observer-only tests run with the encoder in control and the observer in
 * the background (obs_shadow), so its angle can be compared with the true
 * one while the operating point is held exactly.                         */
#include <math.h>
#include <stdio.h>
#include "bench.h"
#include "motor_params.h"

#define PI 3.141592653589793
#define RPM(x) ((x) / 60.0 * 2 * PI)

static int failures;

static void check_range(const char *name, double got, double lo, double hi)
{
    int ok = got >= lo && got <= hi;
    if (!ok) failures++;
    printf("  [%s] %-52s %10.4g   (expected %g .. %g)\n", ok ? "PASS" : "FAIL", name, got, lo, hi);
}

static double wrap_deg(double e)
{
    while (e >  PI) e -= 2 * PI;
    while (e < -PI) e += 2 * PI;
    return e * 180 / PI;
}

/* ---------- observer in the background -------------------------------------- */

typedef struct { double mean, rms, w_err_rpm; } obs_result_t;

static obs_result_t shadow(double rpm, double load, double r_scale, double l_scale, int typical)
{
    foc_config_t cfg; bench_default_config(&cfg);
    cfg.obs_shadow = 1;
    if (typical) cfg.dt_comp = (float)(1e-6 * BENCH_F_PWM);
    bench_t b; bench_init(&b, &cfg);
    if (typical) {
        sensors_t s; sensors_typical(&s);
        b.inv.deadtime = 1e-6;
        bench_set_sensing(&b, &s, 1);
    }
    b.m.p.rs *= r_scale; b.m.p.ld *= l_scale; b.m.p.lq *= l_scale;
    foc_set_mode(&b.foc, FOC_MODE_SPEED);
    b.foc.w_target = (float)RPM(rpm);
    b.m.t_load = load;
    for (int k = 0; k < 15000; k++) bench_period(&b);
    obs_result_t r = { 0, 0, 0 };
    int n = 5000;
    for (int k = 0; k < n; k++) {
        bench_period(&b);
        double e = wrap_deg(obs_angle(&b.foc.obs) - pmsm_theta_e(&b.m));
        r.mean += e; r.rms += e * e;
        r.w_err_rpm += (b.foc.obs.w_filt / MOTOR_POLE_PAIRS - b.m.x.wm) * 60 / (2 * PI);
    }
    r.mean /= n; r.rms = sqrt(r.rms / n); r.w_err_rpm /= n;
    return r;
}

static void test_observer_ideal(void)
{
    printf("Observer, exact sensors (angle error incl. timing corrections):\n");
    const double rpms[] = { 300, 1500, 3000, -1500 };
    double worst = 0, worst_w = 0;
    for (int i = 0; i < 4; i++) {
        obs_result_t r = shadow(rpms[i], 0.3, 1, 1, 0);
        worst = fmax(worst, fabs(r.mean));
        worst_w = fmax(worst_w, fabs(r.w_err_rpm));
    }
    check_range("worst mean angle error, 300..3000 rpm, both dir [deg]", worst, 0, 0.2);
    check_range("worst speed error [rpm]", worst_w, 0, 1);
}

/* With id = 0 the current is in phase with the back-EMF, so a wrong R only
 * scales the estimated EMF: no angle error. A wrong L adds L w i at 90 deg,
 * which divided by the EMF psi w is a constant angle: dL iq / psi. */
static void test_parameter_errors(void)
{
    printf("Observer parameter errors (0.3 N m):\n");
    double iq = 0.3 / (1.5 * MOTOR_POLE_PAIRS * MOTOR_PSI_F);
    obs_result_t hot = shadow(300, 0.3, 1.3, 1, 0);
    check_range("R +30 %: angle error [deg]", fabs(hot.mean), 0, 0.2);
    double expect = 0.2 * MOTOR_LQ * iq / MOTOR_PSI_F * 180 / PI;
    obs_result_t a = shadow(300, 0.3, 1, 0.8, 0), c = shadow(1500, 0.3, 1, 0.8, 0);
    check_range("L -20 %, 300 rpm: error / (dL iq / psi)", -a.mean / expect, 0.85, 1.15);
    check_range("L -20 %, 1500 rpm: error / (dL iq / psi)", -c.mean / expect, 0.85, 1.15);
}

/* Sensor noise is a fixed voltage error, the back-EMF shrinks with speed:
 * the angle scatter grows as the speed falls. This is why the observer only
 * takes over above 300 rpm. */
static void test_low_speed_limit(void)
{
    printf("Observer with typical sensors and dead-time (+ compensation):\n");
    obs_result_t lo = shadow(50, 0.3, 1, 1, 1), hi = shadow(300, 0.3, 1, 1, 1);
    check_range("rms angle error at 300 rpm (handover) [deg]", hi.rms, 0, 1.5);
    check_range("rms error 50 rpm / 300 rpm", lo.rms / hi.rms, 5, 1e9);
}

/* ---------- full sensorless run --------------------------------------------- */

typedef struct {
    double t_closed, final_min, final_max, angle_max, dip, track, if_backward;
    int closed;
} run_result_t;

static run_result_t run(double rpm, double load0, double load1, int typical, double theta0_deg)
{
    foc_config_t cfg; bench_default_config(&cfg);
    cfg.sensorless = 1;
    cfg.accel_max = (float)RPM(fabs(rpm));
    cfg.bw_speed_hz = 20.0f;
    if (typical) cfg.dt_comp = (float)(1e-6 * BENCH_F_PWM);
    bench_t b; bench_init(&b, &cfg);
    if (typical) {
        sensors_t s; sensors_typical(&s);
        b.inv.deadtime = 1e-6;
        bench_set_sensing(&b, &s, 1);
        b.t = 0;
    }
    b.m.x.thm = theta0_deg * PI / 180 / MOTOR_POLE_PAIRS;
    foc_set_mode(&b.foc, FOC_MODE_SPEED);
    b.foc.w_target = (float)RPM(rpm);
    run_result_t r = { -1, 1e9, -1e9, 0, 0, 0, 0, 0 };
    double sgn = rpm < 0 ? -1 : 1, merge_start = -1;
    for (long k = 0; k < (long)(2.5 * BENCH_F_PWM); k++) {
        b.m.t_load = b.t >= 1.5 ? load1 : load0;
        bench_period(&b);
        double w = sgn * b.m.x.wm * 60 / (2 * PI);
        if (b.foc.sl == SL_MERGE && merge_start < 0) merge_start = b.t;
        if (b.foc.sl == SL_IF) r.if_backward = fmax(r.if_backward, -w);
        if (b.foc.sl == SL_CLOSED && r.t_closed < 0) r.t_closed = b.t;
        if (b.foc.sl >= SL_MERGE && b.t < 1.5)  /* from the switch-over to the load step */
            r.track = fmax(r.track, fabs(w - sgn * b.foc.w_ref * 60 / (2 * PI)));
        if (b.t >= 1.5 && b.t < 2.0) r.dip = fmax(r.dip, fabs(rpm) - w);
        if (b.t >= 2.0) {
            r.final_min = fmin(r.final_min, w); r.final_max = fmax(r.final_max, w);
            r.angle_max = fmax(r.angle_max, fabs(wrap_deg(b.foc.theta_e - pmsm_theta_e(&b.m))));
        }
    }
    r.closed = b.foc.sl == SL_CLOSED;
    return r;
}

static void report(const char *label, run_result_t r, double rpm, double tol_rpm, double angle_max)
{
    printf("%s:\n", label);
    check_range("reached closed loop (1 = yes)", r.closed, 1, 1);
    check_range("time to closed loop [s] (0.2 s align + I/f)", r.t_closed, 0.55, 0.8);
    check_range("after switch-over: max |speed - reference| [rpm]", r.track, 0, 40);
    check_range("final speed, lowest [rpm]", r.final_min, fabs(rpm) - tol_rpm, fabs(rpm));
    check_range("final speed, highest [rpm]", r.final_max, fabs(rpm), fabs(rpm) + tol_rpm);
    check_range("final angle error [deg]", r.angle_max, 0, angle_max);
}

static void test_runs(void)
{
    run_result_t a = run(1500, 0.2, 0.6, 0, 0);
    report("Sensorless start 1500 rpm, 0.2 -> 0.6 N m at 1.5 s, exact sensors", a, 1500, 1, 0.5);
    check_range("speed dip at load step [rpm]", a.dip, 150, 400);

    run_result_t b = run(1500, 0.2, 0.6, 1, 0);
    report("Same, typical sensors + dead-time", b, 1500, 10, 3);

    /* the PLL must lock on the rotor, not on rotor + 180 deg, in reverse */
    run_result_t c = run(-1500, 0.2, 0.6, 1, 0);
    report("Reverse -1500 rpm, typical sensors + dead-time", c, -1500, 10, 3);

    run_result_t d = run(3000, 0.2, 0.6, 1, 0);
    report("Rated speed 3000 rpm, typical", d, 3000, 10, 3);
}

/* The rotor can be anywhere at standstill, including the alignment dead point
 * (exactly opposite the first vector). Every start must end in closed loop and
 * I/f must never run backwards. */
static void test_initial_angles(void)
{
    printf("Start from 12 rotor angles x 2 directions (typical sensors):\n");
    int closed = 0;
    double worst_back = 0, worst_final = 0;
    for (int i = 0; i < 12; i++)
        for (int d = -1; d <= 1; d += 2) {
            double th = -180 + 30 * i + (i == 9 ? -0.5 : 0);   /* includes the dead point 90 deg */
            run_result_t r = run(d * 1500, 0.2, 0.2, 1, th);
            closed += r.closed;
            worst_back = fmax(worst_back, r.if_backward);
            worst_final = fmax(worst_final, fmax(fabs(r.final_min - 1500), fabs(r.final_max - 1500)));
        }
    check_range("starts that reached closed loop (of 24)", closed, 24, 24);
    check_range("worst backward speed during I/f [rpm]", worst_back, 0, 5);
    check_range("worst final speed error [rpm]", worst_final, 0, 10);
}

/* Below the handover speed the observer is not trusted: the drive stays in I/f. */
static void test_below_handover(void)
{
    printf("Target below handover (200 rpm):\n");
    foc_config_t cfg; bench_default_config(&cfg);
    cfg.sensorless = 1;
    bench_t b; bench_init(&b, &cfg);
    foc_set_mode(&b.foc, FOC_MODE_SPEED);
    b.foc.w_target = (float)RPM(200);
    b.m.t_load = 0.2;
    double wsum = 0; int n = 0;
    for (long k = 0; k < (long)(1.0 * BENCH_F_PWM); k++) {
        bench_period(&b);
        if (b.t >= 0.6) { wsum += b.m.x.wm; n++; }
    }
    check_range("state stays I/f (1)", b.foc.sl, SL_IF, SL_IF);
    check_range("mean speed [rpm] (synchronous with I/f)", wsum / n * 60 / (2 * PI), 199, 201);
}

/* Set-point to 0 while running: down to half the handover speed, PWM off, coast;
 * set-point back up: restart from alignment and reach it again. */
static void test_stop_restart(void)
{
    printf("Stop and restart (1500 -> 0 rpm at 1.5 s, -> 1000 rpm at 3.5 s, typical):\n");
    foc_config_t cfg; bench_default_config(&cfg);
    cfg.sensorless = 1; cfg.bw_speed_hz = 20.0f;
    cfg.accel_max = (float)RPM(1500); cfg.dt_comp = (float)(1e-6 * BENCH_F_PWM);
    bench_t b; bench_init(&b, &cfg);
    sensors_t s; sensors_typical(&s);
    b.inv.deadtime = 1e-6;
    bench_set_sensing(&b, &s, 1);
    b.t = 0;
    b.m.t_load = 0.2;
    foc_set_mode(&b.foc, FOC_MODE_SPEED);
    b.foc.w_target = (float)RPM(1500);
    int stopped = 0, state_at_3 = -1;
    double w_at_3 = 0, track = 0, wmin = 1e9, wmax = -1e9;
    for (long k = 0; k < (long)(5.5 * BENCH_F_PWM); k++) {
        if (k == (long)(1.5 * BENCH_F_PWM)) b.foc.w_target = 0.0f;
        if (k == (long)(3.5 * BENCH_F_PWM)) b.foc.w_target = (float)RPM(1000);
        bench_period(&b);
        double w = b.m.x.wm * 60 / (2 * PI);
        if (b.foc.sl == SL_STOP) stopped = 1;
        if (k == (long)(3.0 * BENCH_F_PWM)) { state_at_3 = b.foc.sl; w_at_3 = w; }
        if (b.t > 1.5 && b.foc.sl == SL_CLOSED && b.t < 3.0)
            track = fmax(track, fabs(w - b.foc.w_ref * 60 / (2 * PI)));
        if (b.t >= 5.0) { wmin = fmin(wmin, w); wmax = fmax(wmax, w); }
    }
    check_range("PWM switched off (1 = yes)", stopped, 1, 1);
    check_range("decel: max |speed - reference| [rpm]", track, 0, 40);
    check_range("state at 3.0 s (4 = stop)", state_at_3, SL_STOP, SL_STOP);
    check_range("speed at 3.0 s [rpm] (coasted to rest)", w_at_3, -1, 1);
    check_range("closed loop again (1 = yes)", b.foc.sl == SL_CLOSED, 1, 1);
    check_range("final speed, lowest [rpm]", wmin, 990, 1000);
    check_range("final speed, highest [rpm]", wmax, 1000, 1010);
}

/* A set-point of 0 at power-up must not energise the motor. */
static void test_zero_at_rest(void)
{
    printf("Set-point 0 at power-up:\n");
    foc_config_t cfg; bench_default_config(&cfg);
    cfg.sensorless = 1;
    bench_t b; bench_init(&b, &cfg);
    foc_set_mode(&b.foc, FOC_MODE_SPEED);
    b.foc.w_target = 0.0f;
    double imax = 0;
    for (long k = 0; k < (long)(0.5 * BENCH_F_PWM); k++) {
        bench_period(&b);
        imax = fmax(imax, hypot(b.m.x.id, b.m.x.iq));
    }
    check_range("state (4 = stop)", b.foc.sl, SL_STOP, SL_STOP);
    check_range("largest current [A]", imax, 0, 1e-6);
}

/* Load above what I/f can pull (2 A gives 0.84 N m): the rotor never turns. The PLL
 * can still follow the rotating current vector and report the I/f speed, so the
 * lock check also asks for a back-EMF of the right size. With none, the drive must
 * not switch over, and gives up after 1 s at the handover speed. */
static void test_stalled_start(void)
{
    printf("Start against 1.0 N m (I/f limit 0.84 N m):\n");
    foc_config_t cfg; bench_default_config(&cfg);
    cfg.sensorless = 1; cfg.bw_speed_hz = 20.0f; cfg.accel_max = (float)RPM(1500);
    bench_t b; bench_init(&b, &cfg);
    b.m.t_load = 1.0;
    foc_set_mode(&b.foc, FOC_MODE_SPEED);
    b.foc.w_target = (float)RPM(1500);
    int switched = 0;
    double wmax = 0;
    for (long k = 0; k < (long)(2.5 * BENCH_F_PWM); k++) {
        bench_period(&b);
        if (b.foc.sl == SL_MERGE || b.foc.sl == SL_CLOSED) switched = 1;
        wmax = fmax(wmax, fabs(b.m.x.wm) * 60 / (2 * PI));
    }
    check_range("switched to the observer (0 = no)", switched, 0, 0);
    check_range("state (4 = stop) and fault flag", b.foc.sl == SL_STOP && b.foc.fault, 1, 1);
    check_range("rotor speed, highest [rpm]", wmax, 0, 5);
    /* the fault holds until the set-point goes below w_min, then it may restart */
    b.foc.w_target = 0.0f; bench_period(&b);
    b.foc.w_target = (float)RPM(1500); b.m.t_load = 0.2;
    for (long k = 0; k < (long)(2.0 * BENCH_F_PWM); k++) bench_period(&b);
    check_range("after 0 and a lighter load: closed loop (1 = yes)", b.foc.sl == SL_CLOSED, 1, 1);
}

/* Running, then a load beyond the current limit: the motor stops, the observer
 * would keep reporting speed. The small back-EMF gives it away. */
static void test_stall_running(void)
{
    printf("Running at 1500 rpm, load 5 N m at 1.5 s (limit 3.8 N m):\n");
    foc_config_t cfg; bench_default_config(&cfg);
    cfg.sensorless = 1; cfg.bw_speed_hz = 20.0f; cfg.accel_max = (float)RPM(1500);
    bench_t b; bench_init(&b, &cfg);
    b.m.t_load = 0.2;
    foc_set_mode(&b.foc, FOC_MODE_SPEED);
    b.foc.w_target = (float)RPM(1500);
    double t_stop = -1;
    for (long k = 0; k < (long)(2.5 * BENCH_F_PWM); k++) {
        if (k == (long)(1.5 * BENCH_F_PWM)) b.m.t_load = 5.0;
        bench_period(&b);
        if (t_stop < 0 && b.foc.sl == SL_STOP) t_stop = b.t;
    }
    check_range("stopped with fault (1 = yes)", b.foc.sl == SL_STOP && b.foc.fault, 1, 1);
    check_range("detected after the load step [s]", t_stop - 1.5, 0, 0.3);
}

int main(void)
{
    test_observer_ideal();
    test_parameter_errors();
    test_low_speed_limit();
    test_runs();
    test_initial_angles();
    test_below_handover();
    test_stop_restart();
    test_zero_at_rest();
    test_stalled_start();
    test_stall_running();
    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
