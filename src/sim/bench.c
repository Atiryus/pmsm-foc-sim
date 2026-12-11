#include "bench.h"
#include "motor_params.h"

#define TWO_PI 6.283185307179586

void bench_default_config(foc_config_t *c)
{
    c->pole_pairs    = MOTOR_POLE_PAIRS;
    c->rs            = MOTOR_RS;
    c->ld            = MOTOR_LD;
    c->lq            = MOTOR_LQ;
    c->psi_f         = MOTOR_PSI_F;
    c->j             = MOTOR_J;
    c->ts            = (float)(1.0 / BENCH_F_PWM);
    c->speed_div     = 10;            /* 1 kHz speed loop */
    c->i_max         = MOTOR_MAX_CURRENT;
    c->v_margin      = 0.95f;
    c->bw_current_hz = 500.0f;        /* f_pwm / 20: ~63 deg phase margin with 1.5 periods of delay */
    c->bw_speed_hz   = 40.0f;         /* about 1/12 of the current loop */
    c->accel_max     = 3000.0f / 60.0f * 6.2831853f / 0.2f;   /* 0 -> 3000 rpm in 0.2 s */
    c->dt_comp       = 0.0f;
    c->sensorless    = 0;
    c->obs_shadow    = 0;
    c->align_time    = 0.2f;          /* 0.1 s current ramp + 0.1 s hold */
    c->if_current    = 2.0f;          /* 0.84 N m available during start-up */
    c->if_accel      = 1000.0f / 60.0f * 6.2831853f;   /* 1000 rpm/s */
    c->w_handover    = 300.0f / 60.0f * 6.2831853f;    /* 10 % of rated speed */
    c->merge_time    = 0.05f;
    c->lock_time     = 0.1f;
    c->pll_bw_hz     = 50.0f;
    c->w_max         = 3300.0f / 60.0f * 6.2831853f;
}

void bench_init(bench_t *b, const foc_config_t *cfg)
{
    pmsm_params_t p;
    pmsm_default_params(&p);
    pmsm_init(&b->m, &p);
    inverter_init(&b->inv, DC_BUS_VOLTAGE);
    b->inv.tpwm = 1.0 / BENCH_F_PWM;
    sensors_ideal(&b->sens);
    cs_init(&b->cs, 0, (float)b->sens.range, BENCH_N_CALIB);
    b->cs.calibrated = 1;                 /* ideal sensors need no calibration */
    foc_init(&b->foc, cfg);
    b->duty_now.a = b->duty_now.b = b->duty_now.c = 0.5f;
    b->t = 0.0;
}

/* sensor hardware -> firmware readings: ADC counts (or volts-as-amps) and encoder angle */
static void sample(bench_t *b, float *raw_a, float *raw_b, float *theta_m)
{
    double i[3];
    sensor_reading_t r;
    pmsm_phase_currents(&b->m, i);
    sensors_read(&b->sens, i, b->m.x.thm, &r);
    if (b->sens.bits > 0) { *raw_a = (float)r.adc[0]; *raw_b = (float)r.adc[1]; }
    else                  { *raw_a = (float)r.analog[0]; *raw_b = (float)r.analog[1]; }
    *theta_m = b->sens.enc_counts > 0
             ? (float)(r.enc * (TWO_PI / b->sens.enc_counts))
             : (float)r.thm;
}

static void plant_period(bench_t *b)
{
    const double ts = 1.0 / BENCH_F_PWM;
    double i[3], v[3];
    double d[3] = { b->duty_now.a, b->duty_now.b, b->duty_now.c };
    pmsm_phase_currents(&b->m, i);          /* current direction decides the dead-time error */
    inverter_apply(&b->inv, d, i, v);
    for (int s = 0; s < BENCH_SUBSTEPS; s++) pmsm_step(&b->m, v, ts / BENCH_SUBSTEPS);
    b->t += ts;
}

void bench_set_sensing(bench_t *b, const sensors_t *s, int calibrate)
{
    b->sens = *s;
    cs_init(&b->cs, s->bits, (float)s->range, BENCH_N_CALIB);
    if (!calibrate) { b->cs.calibrated = 1; return; }

    /* power-up: PWM off (all legs at 50 %, zero voltage), read the offsets */
    foc_mode_t mode = b->foc.mode;
    foc_set_mode(&b->foc, FOC_MODE_OFF);
    b->duty_now.a = b->duty_now.b = b->duty_now.c = 0.5f;
    while (!b->cs.calibrated) {
        float ra, rb, th;
        sample(b, &ra, &rb, &th);
        cs_calibrate(&b->cs, ra, rb);
        plant_period(b);
    }
    foc_set_mode(&b->foc, mode);
}

void bench_period(bench_t *b)
{
    float ra, rb, th, ia, ib;

    /* 1. sample and convert, as the firmware sees it */
    sample(b, &ra, &rb, &th);
    cs_convert(&b->cs, ra, rb, &ia, &ib);
    foc_inputs_t in = { ia, ib, th, (float)b->inv.vdc };

    /* 2. control -> duties for the next period */
    abc_t next = foc_step(&b->foc, &in);

    /* 3. plant over this period with the duties computed last period */
    plant_period(b);
    b->duty_now = next;
}
