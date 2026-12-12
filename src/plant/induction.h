#ifndef INDUCTION_H
#define INDUCTION_H

/* Continuous-time squirrel-cage induction motor, integrated with fixed-step RK4.
 *
 * States are the stator and rotor flux linkages in the stationary (alpha/beta)
 * frame plus speed and angle. Flux linkages as states keep the equations free
 * of any matrix inversion during integration; the currents follow from
 *
 *   psi_s = Ls i_s + Lm i_r,   psi_r = Lm i_s + Lr i_r,
 *   Ls = Lls + Lm,  Lr = Llr + Lm.
 *
 * Voltage equations (rotor quantities referred to the stator, stationary frame,
 * w_e = p w_m is the rotor's electrical speed, j rotates by +90 degrees):
 *
 *   dpsi_s/dt = v_s - Rs i_s
 *   dpsi_r/dt = -Rr i_r + j w_e psi_r
 *   T_e = 1.5 p (psi_s,alpha i_s,beta - psi_s,beta i_s,alpha)
 *   J dw_m/dt = T_e - B w_m - T_load
 *
 * Same interface as the PMSM model: phase-to-neutral voltages in, phase
 * currents out. Amplitude-invariant transforms: alpha/beta = phase peak.   */

typedef struct {
    int    pole_pairs;
    double rs, rr, lls, llr, lm, j, b;
} im_params_t;

typedef struct {
    double psa, psb;     /* stator flux linkage, alpha/beta [Wb] */
    double pra, prb;     /* rotor flux linkage,  alpha/beta [Wb] */
    double wm;           /* mechanical speed [rad/s]             */
    double thm;          /* mechanical angle [rad], wrapped      */
} im_state_t;

typedef enum {
    IM_MECH_FREE = 0,    /* speed follows the torque balance          */
    IM_MECH_FIXED        /* speed held constant (dynamometer / locked) */
} im_mech_mode_t;

typedef struct {
    im_params_t    p;
    im_state_t     x;
    im_mech_mode_t mech;
    double         t_load;     /* load torque [N m], opposes rotation   */
    int            open;       /* 1: inverter gates off, stator open    */
} im_t;

void   im_default_params(im_params_t *p);
void   im_init(im_t *m, const im_params_t *p);

/* Advance by dt [s] with the phase-to-neutral voltages held constant.
 *
 * With m->open set (inverter gates off) the voltages are ignored and the
 * stator current is zero: the stator flux follows the rotor flux,
 * psi_s = (Lm / Lr) psi_r, and the rotor flux decays with Tr = Lr / Rr while
 * it turns with the rotor. Switching off with current flowing would send that
 * current through the diodes into the bus; the energy (0.5 L i^2, under 0.1 J
 * here) is neglected and the current drops to zero at once. Back-EMF never
 * reaches the bus voltage in this motor, so the diodes stay off after that. */
void   im_step(im_t *m, const double v_abc[3], double dt);

/* Stator back-EMF magnitude while open, |dpsi_s/dt| [V peak]. */
double im_open_emf(const im_t *m);

void   im_currents_ab(const im_t *m, double *isa, double *isb, double *ira, double *irb);
void   im_phase_currents(const im_t *m, double i_abc[3]);
double im_torque(const im_t *m);
double im_rotor_flux(const im_t *m);    /* |psi_r| [Wb] */
double im_magnetic_energy(const im_t *m);
double im_kinetic_energy(const im_t *m);

/* Steady state from the per-phase equivalent circuit (T-circuit), for tests and
 * for the nameplate: phase voltage v_pk (peak) at f [Hz] and slip s.
 * Returns the torque; i_pk receives the stator current (peak), pf the power factor. */
double im_steady_state(const im_params_t *p, double v_pk, double f, double s,
                       double *i_pk, double *pf);

#endif /* INDUCTION_H */
