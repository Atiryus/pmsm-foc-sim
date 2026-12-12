#ifndef IM_BENCH_H
#define IM_BENCH_H

/* Couples the V/f drive (float, "firmware") to the induction motor (double,
 * "physics"), with the same timing as the PMSM bench: currents sampled at the
 * start of period k, duties computed in k applied during period k+1.
 * Ideal current sensing and switches; step 3 showed what real sensing adds. */

#include "induction.h"
#include "inverter.h"
#include "vfd.h"

#define IMB_F_PWM     10000.0
#define IMB_SUBSTEPS  10

typedef struct {
    im_t        m;
    inverter_t  inv;
    vfd_t       vfd;
    abc_t       duty_now;
    double      t;
} im_bench_t;

/* VFD settings for the motor in induction_params.h, every feature off. */
void im_bench_default_config(vfd_config_t *c);
void im_bench_init(im_bench_t *b, const vfd_config_t *c);
void im_bench_period(im_bench_t *b);

double im_bench_rpm(const im_bench_t *b);

#endif /* IM_BENCH_H */
