#ifndef OBSERVER_H
#define OBSERVER_H

/* Sensorless rotor angle and speed: sliding-mode current observer + PLL.
 *
 * Observer (stationary alpha/beta frame, surface PMSM):
 *     L di/dt = v - R i - e,           e = psi_f w_e [-sin th, cos th]
 *     L di^/dt = v - R i^ - z,         z = k sat((i^ - i) / phi)
 * z is driven so that i^ tracks i; on average z then equals the back-EMF e,
 * which carries the rotor angle. sat() is a boundary layer instead of the
 * pure sign(): at 10 kHz a sign() with k above the back-EMF chatters and goes
 * unstable, so inside the layer the observer acts with the linear gain
 * k / phi, kept below the discrete stability limit (k/phi * Ts / L < 1).
 *
 * The observer filters the back-EMF like K / (L s + R + K), K = k / phi,
 * which delays it by atan(w_e L / (R + K)); that lag is added back.
 *
 * PLL: error = sin(th - th^) = (-z_a cos th^ - z_b sin th^) / |z|. Dividing by
 * |z| makes the loop gain independent of speed, so one tuning serves the whole
 * range. A PI gives w^, which is integrated to th^.
 *
 * The back-EMF flips with the direction of rotation, so the error's sign
 * depends on it. The direction is taken from the command (dir), not from w^:
 * at low speed the PLL's own w^ swings through zero, and flipping the sign on
 * it gives the loop a second, false equilibrium half a turn away.            */

typedef struct {
    /* tuning */
    float rs, ls;          /* motor model the observer uses            */
    float k, phi;          /* switching gain [V], boundary layer [A]   */
    float ts;              /* sample time [s]                          */
    float pll_kp, pll_ki;  /* PLL PI on the normalised angle error     */
    float lag_comp;        /* 1: add back the observer's phase lag     */
    float dir;             /* commanded direction, +1 or -1            */

    /* state */
    float ia_hat, ib_hat;  /* estimated currents                       */
    float za, zb;          /* switching term = back-EMF estimate [V]   */
    float theta;           /* estimated electrical angle [rad]         */
    float w;               /* estimated electrical speed [rad/s]       */
    float pll_integ;
    float w_filt;          /* low-pass filtered speed for the speed loop */
} observer_t;

void  obs_init(observer_t *o, float rs, float ls, float psi_f, float w_max, float ts, float pll_bw_hz);

/* One update per PWM period: measured currents now, and the alpha/beta
 * voltage that was applied during the period that just ended. */
void  obs_update(observer_t *o, float ia, float ib, float va, float vb);

/* Angle for control, with the observer lag added back. */
float obs_angle(const observer_t *o);

#endif /* OBSERVER_H */
