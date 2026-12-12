#ifndef VFD_H
#define VFD_H

/* Classic scalar (V/f) drive for an induction motor, the way general-purpose
 * VFDs have run motors for decades: no speed sensor, no field orientation.
 * Runs once per PWM period, single precision, like the FOC code.
 *
 * Signal path each period:
 *
 *   set-point -> ramp -> f_ref -(+ slip comp)-(- current limit)-> f_out
 *   f_out -> V/f curve (+ boost) -> voltage vector at angle theta -> SVPWM
 *
 * Features, each one switchable so its effect can be measured on its own:
 *
 * - Ramp: acceleration and deceleration times from 0 to base frequency.
 * - V/f curve: voltage proportional to frequency up to base, constant above
 *   (constant flux, then field weakening).
 * - Manual boost: extra voltage at low frequency for the stator resistance
 *   drop, fading out linearly to zero at base frequency. Fixed, so it is too
 *   much at no load and too little at full load.
 * - Automatic boost (IR compensation): chooses the voltage magnitude so that
 *   the stator flux stays at its rated value whatever the load,
 *   |v - Rs i| = w psi_rated, with the voltage kept on the q axis of the
 *   output frame. The current is filtered at 200 Hz only: with a 10 Hz filter
 *   the lag in this loop left the speed ringing for a second after a load
 *   step at 17-25 Hz. Compensating the full current vector instead
 *   (v = Rs i + j w psi) looks more exact but leaves the stator flux undamped
 *   in the rotating frame. Adding Rs i_active to the V/f voltage was stable
 *   but over-fluxed the motor at low frequency (2.3x rated flux at 1 Hz).
 * - Slip compensation: estimates the torque from the stator flux (integral of
 *   v - Rs i, leaky below 1 Hz) and the measured current,
 *   T = 1.5 p (psi_s x i_s), and raises the output
 *   frequency by the slip that torque needs, slip ~ T / psi^2. The nameplate
 *   slip was measured at the nameplate flux, which is lower than V/f because
 *   of the Rs drop (0.569 vs 0.598 Wb here); the drive works it out from the
 *   nameplate current and cos(phi). The rotor then turns at the set speed
 *   instead of sagging by the slip.
 * - Current limit (stall prevention): when the current vector passes i_limit,
 *   the ramp stops and moves back toward the rotor speed (down when motoring,
 *   up when braking) at a rate proportional to the excess current, instead of
 *   tripping. Slip compensation is held meanwhile. Motoring or braking is
 *   read from the sign of an instantaneous torque estimate (stator flux from
 *   a voltage-model observer, crossed with the measured current); taking it
 *   from the ramp instead pulled the frequency the wrong way when the rotor
 *   overshot at no load.
 *
 * Inputs: the two measured phase currents and the DC-bus voltage, nothing else. */

#include "foc_math.h"

typedef struct {
    int   pole_pairs;
    float ts;              /* PWM period [s]                                  */
    float f_base;          /* base frequency [Hz]                             */
    float v_base;          /* phase voltage at base frequency, peak [V]       */
    float f_max;           /* output frequency limit [Hz]                     */
    float t_accel;         /* ramp time 0 -> f_base [s]                       */
    float t_decel;         /* ramp time f_base -> 0 [s]                       */

    float boost_v;         /* manual boost at 0 Hz, peak [V]; 0 = off         */
    int   auto_boost;      /* 1: IR compensation                              */
    float rs_est;          /* stator resistance the drive believes [ohm]      */
    float ir_gain;         /* fraction of Rs i_active added (1.0)             */
    float i_filter_hz;     /* current filter for the automatic boost [Hz]     */

    int   slip_comp;       /* 1: slip compensation                            */
    float slip_rated_hz;   /* slip frequency at rated torque [Hz]             */
    float t_rated;         /* rated torque [N m]                              */
    float i_rated;         /* rated current, rms [A]                          */
    float cos_phi_rated;   /* rated power factor                              */
    float slip_max;        /* clamp, in multiples of slip_rated_hz            */
    float t_filter_hz;     /* torque estimate filter                          */

    int   i_limit_on;      /* 1: current limit active                         */
    float i_limit;         /* current vector magnitude limit, peak [A]        */
    float i_limit_kp;      /* [Hz/A]                                          */
    float i_limit_ki;      /* [Hz/(A s)]                                      */

    int   ov_stall_on;     /* 1: hold the deceleration on a high bus (step 6) */
    float v_ov_stall;      /* bus voltage it starts at [V]                    */
    float ov_kp;           /* [Hz/V]                                          */
    float ov_ki;           /* [Hz/(V s)]                                      */

    float search_v;        /* speed search: voltage, fraction of V/f          */
    float search_rate;     /* speed search: scan rate [Hz/s]                  */
    float search_settle;   /* speed search: hold at the start frequency [s]   */
    float search_lag;      /* speed search: detection delay, measured [s]     */
    float remag_time;      /* after the search: voltage ramp back to V/f [s]  */
} vfd_config_t;

typedef enum {
    VFD_RUN = 0,           /* normal V/f operation                            */
    VFD_SEARCH             /* speed search: scanning down at reduced voltage  */
} vfd_mode_t;

typedef struct {
    vfd_config_t c;
    float f_set;           /* set-point [Hz], signed for direction            */
    float f_ref;           /* ramp output [Hz]                                */
    float f_slip;          /* slip compensation [Hz]                          */
    float f_out;           /* applied output frequency [Hz]                   */
    float theta;           /* electrical angle of the output [rad]            */
    float psi_rated;       /* v_base / (2 pi f_base) [Wb]                     */

    dq_t  i_dq;            /* measured current in the output frame (flux on d) */
    dq_t  i_filt;          /* filtered, for IR and slip compensation          */
    float i_mag;           /* |i| [A, peak]                                   */
    ab_t  psi_ab;          /* stator flux, leaky-integrator state [Wb]        */
    ab_t  v_ab_applied;    /* voltage applied during the current period       */
    ab_t  i_ab_prev;
    float t_fast;          /* instantaneous torque estimate [N m]             */
    float t_est;           /* estimated torque, filtered [N m]                */
    float psi_est;         /* estimated stator flux magnitude, filtered [Wb]  */
    float psi_nameplate;   /* stator flux at the nameplate operating point    */
    dq_t  v_dq;            /* commanded voltage in the output frame           */
    ab_t  v_ab;
    float v_limit;         /* SVPWM limit this period                         */
    int   limiting;        /* 1 while the current limit is active             */
    int   ov_limiting;     /* 1 while the OV stall holds the deceleration     */
    vfd_mode_t mode;
    float t_mode;          /* time in the current mode [s]                    */
    float v_scale;         /* voltage factor: 1, or less while searching      */
    float f_last;          /* output frequency when the gates went off [Hz]   */
    float srch_i, srch_min, srch_f;   /* speed search: filtered |i|, its minimum, f there */
} vfd_t;

void  vfd_default_config(vfd_config_t *c);
void  vfd_init(vfd_t *v, const vfd_config_t *c);
void  vfd_set_frequency(vfd_t *v, float f_hz);

/* One PWM period: measured phase currents a, b [A] and bus voltage [V] in,
 * duties for the next period out. */
abc_t vfd_step(vfd_t *v, float ia, float ib, float vdc);

/* Gates went off (stop or trip): clear the filters and the flux observer,
 * remember the output frequency for a speed search. */
void  vfd_off(vfd_t *v);

/* Gates back on. search = 0: start from 0 Hz. search = 1: speed search
 * (flying start) from the last output frequency: hold it for search_settle
 * at reduced voltage (the switch-on transient dies out, the motor
 * magnetises), then scan down until the air-gap power, v_q i_q - Rs |i|^2,
 * turns negative: the output has just passed below the rotor. The detection
 * comes 11 ms late (current filter, power filter and the rotor flux lag; it
 * was the same 11-12 ms at 200 and 400 Hz/s, for every load tried), so the
 * frequency the scan covered in that time is added back. Then rebuild
 * the voltage over remag_time and carry on from that frequency.
 * Two simpler criteria failed: the sign of the active current (the copper
 * losses keep it positive well below the rotor frequency at a fifth of the
 * voltage) and the current minimum (too flat beyond a few hertz of slip and
 * lost in the switch-on transient). Scanning without the initial hold locked
 * up to 9 Hz too high, on that transient.                                  */
void  vfd_start(vfd_t *v, int search);

#endif /* VFD_H */
