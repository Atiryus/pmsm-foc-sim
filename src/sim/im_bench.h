#ifndef IM_BENCH_H
#define IM_BENCH_H

/* Couples the V/f drive (float, "firmware") to the induction motor (double,
 * "physics"), with the same timing as the PMSM bench: currents sampled at the
 * start of period k, duties computed in k applied during period k+1.
 * Ideal current sensing and switches; step 3 showed what real sensing adds.
 *
 * By default the bus is a stiff 310 V and there are no protections (step 5).
 * With use_bus the DC link is modelled (capacitor, rectifier, brake resistor);
 * with use_protect the protection module runs ahead of the controller and can
 * block the gates, which opens the motor's stator (step 6). A trip blocks the
 * gates in the period it is seen, like a hardware comparator.              */

#include "dcbus.h"
#include "induction.h"
#include "inverter.h"
#include "protect.h"
#include "vfd.h"

#define IMB_F_PWM     10000.0
#define IMB_SUBSTEPS  10

typedef struct {
    im_t        m;
    inverter_t  inv;
    vfd_t       vfd;
    abc_t       duty_now;
    double      t;

    int         use_bus;       /* 0: stiff 310 V bus                     */
    dcbus_t     bus;
    int         use_protect;   /* 0: always switching, no faults          */
    protect_t   prot;
    int         speed_search;  /* restarts after a trip use a speed search */
    int         gates;         /* gates switched during the last period   */
} im_bench_t;

/* VFD settings for the motor in induction_params.h, every feature off. */
void im_bench_default_config(vfd_config_t *c);
void im_bench_init(im_bench_t *b, const vfd_config_t *c);
/* Turn on the bus model and the protections (step 6). */
void im_bench_enable_protection(im_bench_t *b, const prot_config_t *pc);
void im_bench_period(im_bench_t *b);

double im_bench_rpm(const im_bench_t *b);

#endif /* IM_BENCH_H */
