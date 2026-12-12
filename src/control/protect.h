#ifndef PROTECT_H
#define PROTECT_H

/* Drive protections and fault handling, once per PWM period, ahead of the
 * V/f controller. Everything a VFD does to keep itself and the motor alive:
 *
 *   OC   over-current: |i| above i_oc. In hardware this is a comparator that
 *        blocks the gates within microseconds; here it acts on the sample of
 *        the period it is seen in. It backs up the current limit, which
 *        handles slow overloads without tripping.
 *   OV   over-voltage: bus above v_ov, from braking energy the mains
 *        rectifier cannot take back. The OV stall in the V/f controller
 *        (slower deceleration) or the brake chopper should act first.
 *   UV   under-voltage: bus below v_uv while running (mains dip or loss).
 *   OL   motor overload, I^2 t: a first-order thermal image of the motor,
 *        theta' = ((I / I_rated)^2 - theta) / tau, trips at theta_trip. With
 *        theta_trip = 1.1^2, 110 % runs forever and 150 % trips after
 *        tau * ln(2.25 / (2.25 - 1.21)) = 0.77 tau.
 *
 * Brake chopper: switches the brake resistor across the bus above v_br_on and
 * off below v_br_off (hysteresis), independent of the fault state.
 *
 * Faults latch: gates off, fault code kept. OC and UV may restart on their own
 * (mains dips, a one-off current spike) after restart_delay once the bus is
 * back above v_ready, at most max_retries times; a run of retry_window
 * seconds without a fault clears the count. Running out of retries, or an
 * OV or OL fault, locks the drive until protect_reset(). The restart can use
 * a speed search (flying start) so the drive catches a still-turning motor
 * instead of applying 0 Hz to it.                                           */

typedef enum {
    FAULT_NONE = 0,
    FAULT_OC,
    FAULT_OV,
    FAULT_UV,
    FAULT_OL
} fault_t;

typedef enum {
    PR_CHARGING = 0,     /* waiting for the bus after power-up       */
    PR_READY,            /* bus up, gates off, no run command        */
    PR_RUN,
    PR_FAULT,            /* tripped, waiting to restart              */
    PR_LOCKOUT           /* tripped, needs protect_reset()           */
} prot_state_t;

typedef struct {
    float ts;
    float i_oc;          /* over-current trip, |i| peak [A]       */
    float v_ov;          /* over-voltage trip [V]                 */
    float v_uv;          /* under-voltage trip [V]                */
    float v_ready;       /* bus needed to start or restart [V]    */
    float i_rated;       /* motor rated current, rms [A]          */
    float ol_tau;        /* thermal time constant [s]             */
    float ol_trip;       /* theta at which OL trips               */
    int   brake_on;      /* brake chopper fitted                  */
    float v_br_on, v_br_off;
    int   restart_mask;  /* bit per fault_t that may auto-restart */
    float restart_delay; /* [s]                                   */
    int   max_retries;
    float retry_window;  /* [s]                                   */
} prot_config_t;

typedef struct {
    prot_config_t c;
    prot_state_t  state;
    fault_t       fault;      /* last fault                         */
    float         t_fault;    /* time in the fault state [s]        */
    float         t_running;  /* time running since the last fault  */
    int           retries;
    int           run_cmd;
    float         theta;      /* thermal image, (I/I_rated)^2 units */
    int           brake;      /* chopper output                     */
    int           restart;    /* 1 for one period: (re)start the controller now */
    int           trips;      /* total trips, for the log           */
} protect_t;

void protect_default_config(prot_config_t *c);
void protect_init(protect_t *p, const prot_config_t *c);
void protect_run(protect_t *p, int on);    /* run command             */
void protect_reset(protect_t *p);          /* clear a lockout         */

/* One period: current vector magnitude [A peak] and bus voltage in.
 * Returns 1 if the gates may switch during this period. */
int  protect_step(protect_t *p, float i_mag, float vdc);

const char *fault_name(fault_t f);

#endif /* PROTECT_H */
