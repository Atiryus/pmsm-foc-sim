#ifndef MOTOR_PARAMS_H
#define MOTOR_PARAMS_H

/* Representative 400 W, 230 VAC-class servo PMSM (surface-mounted magnets).
 * Values are typical for this class of motor, not a specific catalogue part;
 * change them here to simulate another machine.
 *
 * Conventions: amplitude-invariant Clarke transform, so dq quantities equal
 * phase peak values. Torque = 1.5 * p * (psi_f * iq + (Ld - Lq) * id * iq).  */

#define MOTOR_POLE_PAIRS   4
#define MOTOR_RS           2.0f       /* phase resistance [ohm]                  */
#define MOTOR_LD           8.0e-3f    /* d-axis inductance [H]                   */
#define MOTOR_LQ           8.0e-3f    /* q-axis inductance [H]                   */
#define MOTOR_PSI_F        0.07f      /* PM flux linkage, peak per phase [Wb]    */
#define MOTOR_J            1.0e-4f    /* rotor + load inertia [kg m^2]           */
#define MOTOR_B            1.0e-4f    /* viscous friction [N m s/rad]            */

#define MOTOR_RATED_SPEED_RPM  3000.0f
#define MOTOR_RATED_TORQUE     1.27f  /* [N m] -> about 3.0 A peak               */
#define MOTOR_MAX_CURRENT      9.0f   /* peak, 3x rated, short-term              */

#define DC_BUS_VOLTAGE     310.0f     /* rectified 230 VAC [V]                   */

#endif /* MOTOR_PARAMS_H */
