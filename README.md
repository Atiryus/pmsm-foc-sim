# PMSM Field-Oriented Control Simulation

A PC simulation, in C, of a three-phase PMSM drive: motor and inverter model,
field-oriented current control, and sensorless speed estimation. The control
code is written the way it would run in a 10 kHz PWM interrupt on an MCU, so it
can later move to real hardware.

> Work in progress. Steps 1-3 (motor/inverter model, V/f baseline, sensored FOC,
> realistic sensing) are done; the sensorless observer follows.

## Motor

Representative 400 W, 230 VAC-class servo PMSM (`src/plant/motor_params.h`):
4 pole pairs, R = 2.0 Ω, L = 8 mH, ψf = 0.07 Wb, 3000 rpm, 1.27 N·m, 310 V DC bus.

## Step 1: why V/f is not enough for a PMSM

Open-loop V/f ramps the frequency and scales the voltage with it, with no
measurement. At 750 rpm the motor follows and carries a 0.6 N·m load step.
At 1500 rpm the rotor's mechanical mode is undamped: speed oscillates at about
60 Hz with growing amplitude and the motor falls out of step about 0.35 s after
the ramp ends.

![Open-loop V/f start at 750 and 1500 rpm](docs/vf_start.png)

Linearising the motor around the V/f operating point gives the same picture: the
mechanical mode becomes unstable above roughly 1100 rpm, with an oscillation
frequency of 377 rad/s (60 Hz) at 1500 rpm, matching the simulation. An induction
motor's rotor cage damps this mode; a PMSM has no cage, so it needs a
stabilising loop on top of V/f, or field-oriented control.

## Step 2: sensored field-oriented control

Same motor, same 1500 rpm ramp, same load step. FOC measures the rotor angle and
two phase currents, keeps the current on the torque-producing q axis, and holds
the speed where V/f lost synchronism.

![FOC versus V/f at 1500 rpm](docs/foc_vs_vf.png)

It also does it with far less current: during the ramp, V/f drives 2.35 A peak
into the unloaded motor, mostly on the d axis where it makes no torque; FOC needs
0.07 A. Under the 0.6 N·m load, i_q settles at 1.47 A = (T_load + B·ω) / K_t.

### Controller (`src/control/`)

Written as the body of a 10 kHz PWM interrupt, in single precision, using only what
an MCU can measure (two phase currents, encoder angle, DC-bus voltage):

- **Transforms**: amplitude-invariant Clarke (two-shunt), Park, inverse Park.
- **Current loops** (10 kHz): PI with the zero placed on the winding pole R/L,
  Kp = L·ωc, Ki = R·ωc, giving a first-order loop. Bandwidth 500 Hz (f_pwm / 20).
  An 800 Hz design was tried first: with 1.5 PWM periods of delay its phase margin
  is 47° and the step overshoots by 25 %; at 500 Hz the margin is about 63° and the
  overshoot is 2 %.
- **Decoupling feed-forward**: cancels the ωL cross-coupling and back-EMF terms.
  At 3000 rpm it cuts d-axis cross-talk during a q step from 1.0 A to 0.4 A; the
  rest comes from the one-period measurement delay and decays within milliseconds.
- **Voltage limit**: SVPWM linear region (Vdc/√3, 15 % more than sine PWM), d axis
  first, q axis gets the rest of the circle; anti-windup by conditional integration.
- **Delay compensation**: the inverse Park uses the angle 1.5 periods ahead, where
  the next voltage is applied.
- **Speed loop** (1 kHz): PI tuned from J and K_t for 40 Hz bandwidth, ramp
  generator for the reference, and acceleration feed-forward J·a/K_t so the PI does
  not chase the ramp (overshoot 4.3 % without it, 2.7 % with it).

The bench (`src/sim/bench.c`) runs the controller against the double-precision
plant with the same one-period delay as real hardware: currents sampled at the
start of period k, duties applied during period k+1.

## Step 3: realistic sensing and dead-time

The controller now sees what a real drive sees. The measurement hardware
(`src/plant/sensors.c`) is a 12-bit ADC over ±12 A with per-phase offset
(+0.12 / −0.08 A), gain error (+2 % / −1 %) and 15 mA rms noise, plus a
2500-line encoder (10 000 counts per revolution). The inverter gets 1 µs of
dead-time, about 3 V of error per leg on a 310 V bus.

Each imperfection leaves its own fingerprint in the torque, at a multiple of the
electrical frequency fe:

![Speed ripple from each measurement imperfection](docs/sensing_ripple.png)

| Imperfection | Torque ripple at | Why | Counter-measure (firmware) |
| --- | --- | --- | --- |
| Current offset | 1×fe | A DC error in the stationary frame rotates once per electrical period in dq | Start-up calibration: 1024 ADC samples with the PWM off, residual < 1 mA |
| Gain mismatch | 2×fe | Unequal gains make the measured vector elliptical: a negative-sequence part | None at start-up; needs a known test current (end-of-line calibration) |
| Dead-time | 6×fe | Each leg loses sign(i)·td/T of duty: a six-step voltage error | Feed-forward compensation from the reference current direction: 6×fe ripple 17× lower |
| ADC, noise, encoder | broadband | Quantisation and noise | Inertia filters most of it |

The test suite checks these against closed forms with the speed held fixed: the
offset ripple is K_t·|offset vector| and the gain ripple is K_t·n/g0·i_q, where n is
the negative-sequence part of the measurement gain matrix. Both match the
simulation within 3 % at 300 rpm. At 1500 rpm the ripple sits at 100–200 Hz,
where the 500 Hz current loop only passes about 93 % of it, and the simulation
shows that too.

Of the counter-measures, start-up offset calibration matters most: a 0.12 A
offset (20 mV on a typical shunt amplifier) causes 47 rpm of speed ripple at
300 rpm, and calibration removes it completely. The compensation for dead-time
takes the current direction from the reference, not the measurement, because the
measured current is noisy around its zero crossings.

## Model

- **Motor** (`src/plant/pmsm.c`): dq-frame equations integrated with fixed-step RK4
  in double precision; phase voltages in, phase currents out.
- **Inverter** (`src/plant/inverter.c`): two-level, average model over a PWM period,
  floating neutral.
- **Tests** (`tests/test_plant.c`): the model is checked against closed-form
  results - locked-rotor current step, short-circuit current and braking torque at
  constant speed, open-circuit spin-down, and an energy balance (input energy equals
  losses plus stored energy).
- **Control tests** (`tests/test_control.c`): transform identities, SVPWM voltage
  accuracy up to the linear limit, PI anti-windup, current step response at
  standstill and at 3000 rpm, speed ramp and load-step rejection.
- **Sensing tests** (`tests/test_sensing.c`): ADC and encoder resolution, offset
  calibration accuracy, the dead-time model, and the 1×, 2× and 6×fe torque
  ripple of each imperfection against closed forms.

## Build and run

Needs gcc and, for the plots, Python with matplotlib.

```
mingw32-make test     # Windows (WinLibs); use "make" on Linux/macOS
mingw32-make plots    # runs the scenarios and redraws the figures in docs/
```

## Roadmap

1. Motor and inverter model, open-loop V/f baseline - **done**
2. Sensored FOC: Clarke/Park, dq current PI loops, SVPWM, speed loop - **done**
3. Realistic sensing: ADC quantisation, offset and noise, inverter dead-time - **done**
4. Sensorless: sliding-mode observer + PLL, I/f start-up and hand-over
5. Protection: over-current and over-voltage trips, fault handling
