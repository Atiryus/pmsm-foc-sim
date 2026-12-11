#ifndef PMSM_H
#define PMSM_H

/* Continuous-time PMSM model, integrated with fixed-step RK4.
 *
 * States are kept in the rotor (dq) frame, which keeps the equations smooth;
 * the interface is in phase quantities (abc), like a real motor: the inverter
 * applies phase voltages, the controller measures phase currents.
 *
 *   L_d di_d/dt = v_d - R i_d + w_e L_q i_q
 *   L_q di_q/dt = v_q - R i_q - w_e L_d i_d - w_e psi_f
 *   J  dw_m/dt  = T_e - B w_m - T_load
 *       dth_m/dt = w_m,   w_e = p w_m,   th_e = p th_m
 *   T_e = 1.5 p (psi_f i_q + (L_d - L_q) i_d i_q)
 */

typedef struct {
    int    pole_pairs;
    double rs, ld, lq, psi_f, j, b;
} pmsm_params_t;

typedef struct {
    double id, iq;       /* rotor-frame currents [A]        */
    double wm;           /* mechanical speed [rad/s]        */
    double thm;          /* mechanical angle [rad], wrapped */
} pmsm_state_t;

typedef enum {
    PMSM_MECH_FREE = 0,  /* speed follows the torque balance          */
    PMSM_MECH_FIXED      /* speed held constant (dynamometer / locked) */
} pmsm_mech_mode_t;

typedef struct {
    pmsm_params_t    p;
    pmsm_state_t     x;
    pmsm_mech_mode_t mech;
    int              open_circuit;   /* 1: terminals open, currents forced to 0 */
    double           t_load;         /* load torque [N m], opposes rotation     */
} pmsm_t;

void   pmsm_init(pmsm_t *m, const pmsm_params_t *p);
void   pmsm_default_params(pmsm_params_t *p);

/* Advance by dt [s] with the phase-to-neutral voltages held constant. */
void   pmsm_step(pmsm_t *m, const double v_abc[3], double dt);

void   pmsm_phase_currents(const pmsm_t *m, double i_abc[3]);
double pmsm_torque(const pmsm_t *m);
double pmsm_theta_e(const pmsm_t *m);   /* electrical angle, wrapped to [0, 2pi) */
double pmsm_we(const pmsm_t *m);        /* electrical speed [rad/s]              */

/* Stored magnetic energy 0.5*(1.5)*(Ld id^2 + Lq iq^2) and kinetic energy, for energy checks. */
double pmsm_magnetic_energy(const pmsm_t *m);
double pmsm_kinetic_energy(const pmsm_t *m);

#endif /* PMSM_H */
