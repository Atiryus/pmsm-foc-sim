/* Step 6: DC link, protections, fault handling and restart. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "dcbus.h"
#include "im_bench.h"
#include "induction_params.h"
#include "inverter.h"

#define PI 3.141592653589793

static int failures;

static void check(const char *name, double got, double lo, double hi)
{
    int ok = got >= lo && got <= hi;
    if (!ok) failures++;
    printf("  [%s] %-54s %10.4g   (expected %g .. %g)\n", ok ? "PASS" : "FAIL", name, got, lo, hi);
}

/* ---------------------------------------------------------------- unit tests */

static void test_inverter_power(void)
{
    printf("Inverter: DC-side power = AC-side power:\n");
    inverter_t inv;
    inverter_init(&inv, 310.0);
    double worst = 0;
    for (int k = 0; k < 100; k++) {
        double d[3] = { 0.5 + 0.4 * sin(k), 0.5 + 0.4 * sin(k + 2.1), 0.5 + 0.4 * sin(k + 4.2) };
        double i[3] = { 3 * cos(0.3 * k), 3 * cos(0.3 * k - 2.094), 0 };
        i[2] = -i[0] - i[1];
        double v[3];
        inverter_apply(&inv, d, i, v);
        double p_ac = v[0] * i[0] + v[1] * i[1] + v[2] * i[2];
        double p_dc = 310.0 * dcbus_inverter_current(d, i);
        worst = fmax(worst, fabs(p_ac - p_dc));
    }
    check("max |P_dc - P_ac| [W]", worst, 0, 1e-9);
}

static void test_state_machine(void)
{
    printf("Protection state machine (no motor):\n");
    prot_config_t c;
    protect_default_config(&c);
    protect_t p;
    protect_init(&p, &c);
    protect_run(&p, 1);

    int on = protect_step(&p, 0, 250.0f);
    check("charging: gates off below v_ready", on, 0, 0);
    protect_step(&p, 0, 300.0f);            /* -> READY */
    on = protect_step(&p, 0, 300.0f);       /* -> RUN */
    check("runs once the bus is up (1 = on)", on, 1, 1);

    /* OC: auto-restart allowed, up to 3 times, then lockout */
    int restarts = 0;
    for (int trip = 0; trip < 4; trip++) {
        protect_step(&p, 11.0f, 310.0f);
        for (int k = 0; k < 2000 && p.state != PR_RUN && p.state != PR_LOCKOUT; k++) {
            protect_step(&p, 0, 310.0f);
            if (p.restart) restarts++;
        }
    }
    check("OC: restarts before lockout", restarts, 3, 3);
    check("OC: state after the 4th trip (4 = lockout)", p.state, PR_LOCKOUT, PR_LOCKOUT);
    protect_reset(&p);
    protect_step(&p, 0, 310.0f);
    check("reset: running again (2 = run)", p.state, PR_RUN, PR_RUN);

    /* the retry count clears after retry_window of good running */
    protect_step(&p, 11.0f, 310.0f);
    for (int k = 0; k < 2000 && p.state != PR_RUN; k++) protect_step(&p, 0, 310.0f);
    int r1 = p.retries;
    for (long k = 0; k < (long)(10.5f / c.ts); k++) protect_step(&p, 0, 310.0f);
    check("retries after one restart", r1, 1, 1);
    check("retries after 10.5 s without a fault", p.retries, 0, 0);

    /* OV does not restart on its own */
    protect_step(&p, 0, 401.0f);
    for (int k = 0; k < 5000; k++) protect_step(&p, 0, 310.0f);
    check("OV: locked out (4)", p.state, PR_LOCKOUT, PR_LOCKOUT);

    /* brake chopper hysteresis */
    prot_config_t cb = c;
    cb.brake_on = 1;
    protect_init(&p, &cb);
    protect_step(&p, 0, 375.0f); int b0 = p.brake;
    protect_step(&p, 0, 381.0f); int b1 = p.brake;
    protect_step(&p, 0, 375.0f); int b2 = p.brake;
    protect_step(&p, 0, 369.0f); int b3 = p.brake;
    check("chopper 375 V rising (0 = off)", b0, 0, 0);
    check("chopper 381 V (1 = on)", b1, 1, 1);
    check("chopper 375 V falling, still on", b2, 1, 1);
    check("chopper 369 V (off)", b3, 0, 0);
}

/* I^2 t: theta -> (I/I_rated)^2; trips at 1.21 after -tau ln(1 - 1.21 / x^2). */
static void test_overload_model(void)
{
    printf("I^2 t overload model:\n");
    prot_config_t c;
    protect_default_config(&c);
    c.ts = 1e-3f;                          /* the model only, a coarser step is enough */
    const double ratios[] = { 1.5, 2.0 };
    for (int k = 0; k < 2; k++) {
        protect_t p;
        protect_init(&p, &c);
        protect_run(&p, 1);
        protect_step(&p, 0, 310.0f); protect_step(&p, 0, 310.0f);
        float imag = (float)(ratios[k] * c.i_rated * sqrt(2.0));
        double t = 0;
        while (p.state == PR_RUN && t < 200) { protect_step(&p, imag, 310.0f); t += c.ts; }
        double want = -c.ol_tau * log(1.0 - c.ol_trip / (ratios[k] * ratios[k]));
        char name[80];
        snprintf(name, sizeof name, "%.0f %% current: trip time [s] (closed form %.1f)", ratios[k] * 100, want);
        check(name, t, want * 0.995, want * 1.005);
    }
    protect_t p;
    protect_init(&p, &c);
    protect_run(&p, 1);
    protect_step(&p, 0, 310.0f); protect_step(&p, 0, 310.0f);
    float imag = (float)(1.05 * c.i_rated * sqrt(2.0));
    for (long k = 0; k < (long)(600.0 / c.ts); k++) protect_step(&p, imag, 310.0f);
    check("105 % for 10 min: no trip (2 = run)", p.state, PR_RUN, PR_RUN);
}

/* ------------------------------------------------------------ with the motor */

static void base(vfd_config_t *c, prot_config_t *pc)
{
    im_bench_default_config(c);
    c->auto_boost = c->slip_comp = c->i_limit_on = 1;
    protect_default_config(pc);
}

static void test_bus_energy(void)
{
    printf("DC link energy balance (start, braking stop with chopper):\n");
    vfd_config_t c; prot_config_t pc;
    base(&c, &pc);
    c.t_accel = 2.0f; c.t_decel = 1.0f;
    pc.brake_on = 1;
    im_bench_t b;
    im_bench_init(&b, &c);
    b.m.p.j *= 4.0;
    im_bench_enable_protection(&b, &pc);
    double e0 = dcbus_energy(&b.bus);
    vfd_set_frequency(&b.vfd, 50.0f);
    while (b.t < 5.0) {
        if (b.t >= 2.5) vfd_set_frequency(&b.vfd, 0.0f);
        im_bench_period(&b);
    }
    double lhs = b.bus.e_src;
    double rhs = dcbus_energy(&b.bus) - e0 + b.bus.e_inv + b.bus.e_brake;
    check("mains energy = stored + inverter + brake [J]", lhs, rhs - 0.5, rhs + 0.5);
    printf("  (mains %.1f J, brake resistor %.1f J, inverter %.1f J)\n", b.bus.e_src, b.bus.e_brake, b.bus.e_inv);
}

typedef struct { double v_max, t_stop, e_brake; int trips; fault_t fault; double t_trip; } decel_t;

static decel_t run_decel(int ovstall, int brake)
{
    vfd_config_t c; prot_config_t pc;
    base(&c, &pc);
    c.t_accel = 2.0f; c.t_decel = 1.0f;
    c.ov_stall_on = ovstall;
    pc.brake_on = brake;
    im_bench_t b;
    im_bench_init(&b, &c);
    b.m.p.j *= 4.0;
    im_bench_enable_protection(&b, &pc);
    vfd_set_frequency(&b.vfd, 50.0f);
    decel_t r = { 0, -1, 0, 0, FAULT_NONE, -1 };
    while (b.t < 12.0) {
        if (b.t >= 2.5) vfd_set_frequency(&b.vfd, 0.0f);
        im_bench_period(&b);
        r.v_max = fmax(r.v_max, b.bus.v);
        if (r.t_stop < 0 && b.t > 2.5 && fabs(im_bench_rpm(&b)) < 5) r.t_stop = b.t - 2.5;
        if (r.t_trip < 0 && b.prot.trips) r.t_trip = b.t - 2.5;
    }
    r.e_brake = b.bus.e_brake;
    r.trips = b.prot.trips;
    r.fault = b.prot.fault;
    return r;
}

static void test_decel(void)
{
    printf("Stop from 1500 rpm in 1 s, 4 x inertia (kinetic energy 247 J):\n");
    decel_t n = run_decel(0, 0), o = run_decel(1, 0), br = run_decel(0, 1);
    printf("  (none: OV after %.3f s; OV stall: peak %.1f V, stops after %.2f s; "
           "chopper: peak %.1f V, stops after %.2f s, %.0f J in the resistor)\n",
           n.t_trip, o.v_max, o.t_stop, br.v_max, br.t_stop, br.e_brake);
    check("no OV handling: trips OV (2)", n.fault, FAULT_OV, FAULT_OV);
    check("no OV handling: within 0.2 s of the stop command", n.t_trip, 0, 0.2);
    check("OV stall: no trip", o.trips, 0, 0);
    check("OV stall: bus peak [V]", o.v_max, 360, 390);
    check("OV stall: stops, slower than the 1 s ramp [s]", o.t_stop, 2.0, 9.5);
    check("chopper: no trip", br.trips, 0, 0);
    check("chopper: bus peak [V]", br.v_max, 375, 385);
    check("chopper: stop time [s]", br.t_stop, 1.0, 2.0);
    check("chopper: energy in the resistor [J]", br.e_brake, 100, 247);
}

static void test_jam(void)
{
    printf("Load jams from 2 to 20 N m at 25 Hz:\n");
    for (int lim = 0; lim < 2; lim++) {
        vfd_config_t c; prot_config_t pc;
        base(&c, &pc);
        c.i_limit_on = lim;
        im_bench_t b;
        im_bench_init(&b, &c);
        im_bench_enable_protection(&b, &pc);
        vfd_set_frequency(&b.vfd, 25.0f);
        double t_first = -1, i_after = 0, i_max = 0;
        while (b.t < 2.0) {
            b.m.t_load = b.t >= 1.0 ? 20.0 : 2.0;
            im_bench_period(&b);
            double i[3];
            im_phase_currents(&b.m, i);
            double im = hypot(i[0], (i[0] + 2 * i[1]) / sqrt(3.0));
            i_max = fmax(i_max, im);
            if (t_first < 0 && b.prot.trips) t_first = b.t - 1.0;
            if (t_first >= 0 && b.t - 1.0 < t_first + 0.05) i_after = fmax(i_after, b.gates ? 0 : im);
        }
        if (!lim) {
            check("no current limit: first OC trip after the jam [ms]", t_first * 1e3, 0, 20);
            check("gates off: motor current [A]", i_after, 0, 1e-9);
            check("3 restarts then lockout: trips", b.prot.trips, 4, 4);
            check("state (4 = lockout)", b.prot.state, PR_LOCKOUT, PR_LOCKOUT);
        } else {
            check("current limit: no trip", b.prot.trips, 0, 0);
            check("current limit: peak stays under the OC level [A]", i_max, 0, 10.4);
        }
    }
}

typedef struct { int trips, state; double lock_err, t_back, i_max_after; } dip_t;

static dip_t run_dip(int search, double load, double dip)
{
    vfd_config_t c; prot_config_t pc;
    base(&c, &pc);
    im_bench_t b;
    im_bench_init(&b, &c);
    im_bench_enable_protection(&b, &pc);
    b.speed_search = search;
    vfd_set_frequency(&b.vfd, 40.0f);
    dip_t r = { 0, 0, -1, -1, 0 };
    int was = 0;
    while (b.t < 3.0) {
        b.bus.mains_on = !(b.t >= 1.0 && b.t < 1.0 + dip);
        b.m.t_load = load;
        im_bench_period(&b);
        int s = b.gates && b.vfd.mode == VFD_SEARCH;
        if (was && !s) r.lock_err = b.vfd.f_ref - im_bench_rpm(&b) / 30.0;
        was = s;
        if (b.t > 1.0 + dip) {
            double i[3];
            im_phase_currents(&b.m, i);
            r.i_max_after = fmax(r.i_max_after, hypot(i[0], (i[0] + 2 * i[1]) / sqrt(3.0)));
            if (r.t_back < 0 && fabs(im_bench_rpm(&b) - 1200) < 10) r.t_back = b.t - 1.0 - dip;
        }
    }
    r.trips = b.prot.trips;
    r.state = b.prot.state;
    return r;
}

static void test_dip(void)
{
    printf("Mains dip at 40 Hz, restart with and without a speed search:\n");
    dip_t s = run_dip(1, 0.5, 0.3), n = run_dip(0, 0.5, 0.3);
    printf("  (with: rotor caught %.2f Hz off, 1200 rpm %.2f s after the mains returns, peak %.2f A;"
           " without: %d trips)\n", s.lock_err, s.t_back, s.i_max_after, n.trips);
    check("0.3 s dip, with search: only the UV trip", s.trips, 1, 1);
    check("with search: lock error [Hz]", s.lock_err, -1.0, 1.0);
    check("with search: back at 1200 rpm after [s]", s.t_back, 0, 0.5);
    check("without search: UV + 3 OC trips", n.trips, 4, 4);
    check("without search: locked out (4)", n.state, PR_LOCKOUT, PR_LOCKOUT);

    printf("Speed search over dips and loads (lock error within 1 Hz):\n");
    const double loads[] = { 0.3, 0.5, 1.0 }, dips[] = { 0.3, 0.4 };
    double worst = 0;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 2; j++) {
            dip_t r = run_dip(1, loads[i], dips[j]);
            if (r.lock_err != -1) worst = fmax(worst, fabs(r.lock_err));
            if (r.trips != 1) failures++, printf("  [FAIL] load %.1f dip %.1f: %d trips\n", loads[i], dips[j], r.trips);
        }
    check("worst |lock error| [Hz]", worst, 0, 1.0);

    dip_t ride = run_dip(1, 0.5, 0.1);
    check("0.1 s dip: the bus rides through, no trip", ride.trips, 0, 0);
}

int main(void)
{
    test_inverter_power();
    test_state_machine();
    test_overload_model();
    test_bus_energy();
    test_decel();
    test_jam();
    test_dip();
    printf(failures ? "\n%d FAILED\n" : "\nAll protection tests passed.\n", failures);
    return failures ? 1 : 0;
}
