#ifndef INDUCTION_PARAMS_H
#define INDUCTION_PARAMS_H

/* Representative 0.75 kW, 4-pole, 230 V / 50 Hz squirrel-cage induction motor,
 * the kind a 230 VAC single-phase-input VFD drives (delta-connected 230 V
 * winding). Values are typical for this size, not a specific catalogue part.
 *
 * All values are for the equivalent star (per phase, to neutral), so they
 * plug straight into the same amplitude-invariant alpha/beta transforms as
 * the PMSM. The equivalent circuit (im_steady_state(), checked in tests/test_induction.c) gives:
 *   1424 rpm, 5.03 N m, 2.94 A rms, cos(phi) 0.74 at rated load,
 *   no-load current 1.80 A rms, breakdown torque 12.1 N m (2.4 x rated).   */

#define IM_POLE_PAIRS   2
#define IM_RS           3.0f      /* stator resistance [ohm]                  */
#define IM_RR           2.6f      /* rotor resistance, referred [ohm]         */
#define IM_LLS          0.015f    /* stator leakage inductance [H]            */
#define IM_LLR          0.015f    /* rotor leakage inductance [H]             */
#define IM_LM           0.22f     /* magnetising inductance [H]               */
#define IM_J            5.0e-3f   /* rotor + coupled load inertia [kg m^2]    */
#define IM_B            1.0e-3f   /* viscous friction [N m s/rad]             */

#define IM_RATED_FREQ     50.0f   /* [Hz]                                     */
#define IM_RATED_VOLTAGE  230.0f  /* line-to-line rms [V]                     */
#define IM_RATED_SPEED    1424.0f /* [rpm]                                    */
#define IM_RATED_TORQUE   5.03f   /* [N m]                                    */
#define IM_RATED_CURRENT  2.94f   /* rms [A]                                  */
#define IM_RATED_COS_PHI  0.74f

#endif /* INDUCTION_PARAMS_H */
