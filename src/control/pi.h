#ifndef PI_H
#define PI_H

/* Discrete PI controller, parallel form, with output clamping and
 * conditional-integration anti-windup: the integrator stops when the output
 * is saturated and the error would push it further into saturation.       */

typedef struct {
    float kp, ki;        /* ki in 1/s units: u = kp*e + ki * integral(e) */
    float ts;            /* sample time [s]                               */
    float out_min, out_max;
    float integ;         /* integrator state (already multiplied by ki)   */
} pi_t;

void  pi_init(pi_t *c, float kp, float ki, float ts, float out_min, float out_max);
void  pi_reset(pi_t *c);
/* ff is a feed-forward term added before the clamp (e.g. decoupling voltage). */
float pi_step(pi_t *c, float err, float ff);
/* Change the limits at run time (e.g. the voltage limit follows the DC bus). */
void  pi_set_limits(pi_t *c, float out_min, float out_max);

#endif /* PI_H */
