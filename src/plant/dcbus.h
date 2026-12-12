#ifndef DCBUS_H
#define DCBUS_H

/* DC link of a small single-phase-input drive.
 *
 *   mains -> rectifier (ideal diode + source resistance) -> C -> inverter
 *                                                         \-> brake chopper + resistor
 *
 * The rectified mains is an ideal 310 V source behind r_src; the diode lets
 * current flow only into the bus, so energy the motor sends back (braking)
 * can only charge the capacitor or burn in the brake resistor:
 *
 *   C dV/dt = i_rect - i_inv - i_brake,
 *   i_rect  = max(0, (V_src - V) / r_src)   (0 while the mains is off)
 *   i_inv   = sum(duty_k * i_k)             (average over a PWM period)
 *   i_brake = brake_on ? V / r_brake : 0
 *
 * The 100 Hz ripple of a real single-phase rectifier is left out; the bus
 * sits at the mean of it.                                                */

typedef struct {
    double v;            /* bus voltage [V]                       */
    double c;            /* capacitance [F]                       */
    double v_src;        /* rectified mains, mean [V]             */
    double r_src;        /* mains + rectifier resistance [ohm]    */
    double r_brake;      /* brake resistor [ohm]                  */
    int    mains_on;
    int    brake_on;     /* chopper switch, set by the firmware    */
    double e_src;        /* energy from the mains [J]              */
    double e_brake;      /* energy into the brake resistor [J]     */
    double e_inv;        /* energy into the inverter [J]           */
} dcbus_t;

void   dcbus_init(dcbus_t *b);
/* Advance by dt with the inverter drawing i_inv [A] (positive = motoring). */
void   dcbus_step(dcbus_t *b, double i_inv, double dt);
double dcbus_energy(const dcbus_t *b);    /* 0.5 C V^2 */
/* Inverter input current from leg duties and phase currents. */
double dcbus_inverter_current(const double duty[3], const double i_abc[3]);

#endif /* DCBUS_H */
