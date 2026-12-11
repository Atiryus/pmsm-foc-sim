#ifndef BENCH_H
#define BENCH_H

/* Couples the controller (float, "firmware") to the plant (double, "physics").
 *
 * One call to bench_period() is one PWM period k:
 *   1. sample: the sensors read the phase currents and the rotor angle at the
 *      start of the period; the firmware converts the readings (ADC counts,
 *      encoder counts) to amps and radians
 *   2. run foc_step() -> duties for period k+1
 *   3. integrate the plant over period k with the duties computed in k-1
 * so the controller sees the same one-period delay as on real hardware.
 *
 * By default the sensors are ideal and the inverter has no dead-time, which
 * is the setup of steps 1 and 2.                                           */

#include "pmsm.h"
#include "inverter.h"
#include "sensors.h"
#include "foc.h"
#include "current_sense.h"

#define BENCH_F_PWM     10000.0
#define BENCH_SUBSTEPS  10
#define BENCH_N_CALIB   1024      /* offset calibration samples (~0.1 s) */

typedef struct {
    pmsm_t           m;
    inverter_t       inv;
    sensors_t        sens;
    current_sense_t  cs;
    foc_t            foc;
    abc_t            duty_now;   /* duties applied during the current period */
    double           t;
} bench_t;

void bench_default_config(foc_config_t *cfg);
void bench_init(bench_t *b, const foc_config_t *cfg);

/* Replace the measurement hardware. With calibrate = 1 the firmware first
 * runs BENCH_N_CALIB periods with the PWM off and measures the ADC offsets,
 * as a drive does at power-up; time advances during it. */
void bench_set_sensing(bench_t *b, const sensors_t *s, int calibrate);

void bench_period(bench_t *b);

#endif /* BENCH_H */
