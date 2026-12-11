#ifndef SVPWM_H
#define SVPWM_H

#include "foc_math.h"

/* Space-vector PWM by min-max common-mode injection.
 *
 * Equivalent to the classic sector-based SVPWM, without the sector table:
 * the three sinusoidal references get a common offset that centres the
 * largest and smallest of them, which extends the linear range from
 * Vdc/2 (sine PWM) to Vdc/sqrt(3), 15% more voltage from the same bus.     */

#define SVPWM_VMAX(vdc)  ((vdc) * FOC_INV_SQRT3)

/* v: requested alpha/beta voltage [V]; returns duties in [0, 1]. */
abc_t svpwm(ab_t v, float vdc);

#endif /* SVPWM_H */
