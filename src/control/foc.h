#ifndef FOC_H
#define FOC_H

/* Field-oriented control of a PMSM, written as it would run on an MCU:
 * foc_step() is the body of the PWM interrupt. It reads two phase currents
 * and the rotor angle, runs the dq current loops every call and the speed
 * loop every speed_div calls, and returns the three PWM duties.
 *
 * Timing model: currents are sampled at the start of PWM period k and the
 * duties returned are applied during period k+1 (one period of computation
 * delay, as on real hardware). The inverse Park transform uses the angle
 * advanced by 1.5 periods, the middle of the period the voltage is applied
 * in, to compensate for that delay at high speed.                         */

#include "foc_math.h"
#include "pi.h"

typedef enum {
    FOC_MODE_OFF = 0,      /* duties 50 %, zero voltage, integrators reset */
    FOC_MODE_CURRENT,      /* id_ref / iq_ref set directly                 */
    FOC_MODE_SPEED         /* speed loop produces iq_ref, id_ref = 0       */
} foc_mode_t;

typedef struct {
    int   pole_pairs;
    float rs, ld, lq, psi_f;     /* motor model used for tuning and decoupling */
    float ts;                    /* current-loop period [s]                    */
    int   speed_div;             /* speed loop runs every speed_div periods    */
    float i_max;                 /* current limit, peak [A]                    */
    float v_margin;              /* usable fraction of the SVPWM voltage limit */
    float bw_current_hz;         /* current-loop bandwidth                     */
    float bw_speed_hz;           /* speed-loop bandwidth                       */
    float accel_max;             /* speed reference ramp [rad/s^2] (mechanical) */
    float dt_comp;               /* dead-time compensation, td / Tpwm; 0 = off  */
    float j;                     /* inertia for speed-loop tuning [kg m^2]     */
} foc_config_t;

typedef struct {
    float ia, ib;                /* measured phase currents [A]       */
    float theta_m;               /* encoder angle, mechanical [rad]   */
    float vdc;                   /* measured DC-bus voltage [V]       */
} foc_inputs_t;

typedef struct {
    foc_config_t cfg;
    foc_mode_t   mode;
    pi_t pi_d, pi_q, pi_w;

    /* references */
    float id_ref, iq_ref;        /* [A]                       */
    float w_target;              /* speed set-point, mechanical [rad/s]       */
    float w_ref;                 /* ramped speed reference fed to the loop    */

    /* internal / observable state */
    float theta_e;               /* electrical angle used this period  */
    float w_m;                   /* measured mechanical speed [rad/s]  */
    dq_t  i;                     /* measured dq currents               */
    dq_t  v;                     /* commanded dq voltages              */
    float theta_m_prev;
    int   speed_cnt;
    int   started;
} foc_t;

void  foc_init(foc_t *f, const foc_config_t *cfg);
void  foc_set_mode(foc_t *f, foc_mode_t mode);
abc_t foc_step(foc_t *f, const foc_inputs_t *in);

#endif /* FOC_H */
