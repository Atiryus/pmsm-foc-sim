#ifndef INVERTER_H
#define INVERTER_H

/* Two-level three-phase inverter, average model over one PWM period.
 *
 * Each leg's output is duty * Vdc measured from the negative DC rail. The
 * motor neutral floats, so the phase-to-neutral voltage is the leg voltage
 * minus the common-mode part (the mean of the three legs).
 *
 * Dead-time: around every switching edge both switches of a leg are off for
 * td, and the phase current picks the diode. Current flowing into the motor
 * (i > 0) freewheels through the low-side diode, so the leg sits low for an
 * extra td per period; i < 0 holds it high. Averaged over a period the leg
 * duty loses sign(i) * td / Tpwm. Near zero current the PWM ripple smears
 * this sign, modelled here as tanh(i / i0).                               */

typedef struct {
    double vdc;          /* DC-bus voltage [V]                         */
    double deadtime;     /* td [s]; 0 = ideal switches                 */
    double tpwm;         /* PWM period [s]                             */
    double i0;           /* current where the dead-time effect is ~76 % of full [A] */
} inverter_t;

void inverter_init(inverter_t *inv, double vdc);

/* duty[k] in [0, 1] (clamped) -> phase-to-neutral voltages v_abc[k].
 * i_abc: phase currents for the dead-time effect; may be NULL when deadtime = 0. */
void inverter_apply(const inverter_t *inv, const double duty[3], const double i_abc[3], double v_abc[3]);

#endif /* INVERTER_H */
