# PMSM Field-Oriented Control Simulation

A PC simulation, in C, of a three-phase PMSM drive: motor and inverter model,
field-oriented current control, and sensorless speed estimation. The control
code is written the way it would run in a 10 kHz PWM interrupt on an MCU, so it
can later move to real hardware.

**[Live simulator](https://atiryus.github.io/pmsm-foc-sim/)**: the same model and
controllers ported to JavaScript, running in the browser. Switch between V/f,
encoder FOC and sensorless FOC, change speed, load and sensor imperfections, and
watch the rotor and the current vector.

> Work in progress. Steps 1-4 (motor/inverter model, V/f baseline, sensored FOC,
> realistic sensing, sensorless FOC) are done; an induction-motor VFD and
> protections follow.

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

## Step 4: sensorless FOC

The encoder is gone. The rotor angle and speed now come from the motor's own
back-EMF, estimated from the same two phase currents and the voltage the
inverter was told to apply. At standstill there is no back-EMF, so the drive
starts open-loop and hands over once the estimate is good.

![Sensorless start and observer accuracy](docs/sensorless.png)

### Start-up sequence (`src/control/foc.c`)

1. **Align** (0.2 s): the current is ramped up to 2 A at a fixed angle and the
   rotor turns onto it. A rotor that happens to sit exactly opposite feels no
   torque, so the vector is held at two angles 90° apart and slides between them.
   Tested from 12 rotor angles in both directions: the motor never starts
   backwards.
2. **I/f**: the 2 A vector is rotated at a ramped frequency (1000 rpm/s) and the
   rotor follows it like a synchronous motor, lagging by its load angle. The
   observer runs from the start.
3. **Switch-over** at 300 rpm, once the observer speed has agreed with the I/f
   frequency within 10 % for 100 ms without a break, and the estimated back-EMF
   is at least half of ψ·ω. The control angle jumps to
   the observer angle in one step. To keep the torque, the measured current is
   projected onto the observer's q axis and the speed loop starts from that
   (integrator preload) and from the observed speed. The d current I/f was
   carrying makes no torque in a surface PMSM; it is ramped out over 50 ms.
4. **Sensorless FOC**: the observer supplies the angle for Park and the speed for
   the speed loop.
5. **Stop**: a set-point below 150 rpm (half the handover speed, where the angle
   scatter passes 2°) brings the motor down to 150 rpm under control, then the PWM
   is switched off and it coasts. A set-point below 150 rpm at power-up does not
   energise the motor at all. A set-point back above 150 rpm restarts from step 1;
   the alignment current also holds a rotor that is still turning.

The back-EMF check was added after a false lock showed up in the browser
simulator: with 1.0 N·m of load, more than the 0.84 N·m that 2 A of I/f current can
pull, the rotor never turned, yet the drive switched over and reported 1600 rpm.
The PLL only sees the direction of the observer's back-EMF; with the rotor still,
that tiny residual (0.02 V instead of 8.8 V) rotates with the current vector, so the
PLL followed it to exactly the I/f speed. Checking the size as well catches it.
Two related guards stop the drive with a fault: no lock within 1 s at the handover
speed (start failed), and in closed loop a back-EMF under a quarter of what the
estimated speed should give, for 50 ms (stall). A set-point below 150 rpm clears
the fault.

A first version slid the angle from I/f to the observer over 50 ms instead. It
worked with exact sensors but lost the rotor in reverse with 2.5 A I/f current:
during the slide the torque was set open-loop, the rotor slowed to 100 rpm and the
observer, now below its useful speed, let go. Switching in one step with the speed
loop already closed removed that failure.

### Observer (`src/control/observer.c`)

- **Sliding-mode current observer** in the stationary frame: a motor model
  predicts the current, and the correction term needed to keep the prediction on
  the measurement is the back-EMF. A boundary layer turns the switching function
  into a high linear gain (48 V/A) near zero, which avoids chattering.
- **PLL** on the normalised back-EMF (50 Hz bandwidth, damping 0.7) for angle and
  speed. Normalising makes the loop gain independent of speed. The PLL error is
  signed with the commanded direction: taking the sign from the PLL's own speed
  made it lock 180° off at low speed.
- **Timing**: the observer's low-pass lag atan(ωL / (R + K)) is added back, and
  half a PWM period is taken off because the back-EMF estimate comes from an Euler
  step over the last period. Without these the angle error grows linearly with
  speed, to −7.8° at 3000 rpm; with them it is under 0.1° at every speed.

### Where the estimate goes wrong

Measured with the encoder in control and the observer running alongside, so the
operating point is exact (`src/sim/sim_observer.c`, right-hand plot):

| Error source | Angle error | Why |
| --- | --- | --- |
| Sensor noise, ADC, residual offset | 0.6° rms at 300 rpm, 7.6° at 30 rpm | A fixed voltage error against a back-EMF that shrinks with speed |
| Dead-time, no compensation | 2.2° rms at 300 rpm | The six-step voltage error appears as 6×fe angle ripple |
| Dead-time with compensation | 0.6° rms at 300 rpm | Step-3 compensation, reused |
| Resistance +30 % (hot motor) | < 0.1° | With i_d = 0 the current is in phase with the back-EMF, so a wrong R changes its size, not its angle |
| Inductance −20 % (saturation) | −0.9°, constant | The error ΔL·ω·i_q is at 90° to the back-EMF ψ·ω: angle ΔL·i_q/ψ, independent of speed, proportional to load |

The last two rows were checked against the closed form (within 6 %). The table
is also the reason for the 300 rpm handover: below about 150 rpm the angle
scatter with real sensors passes 2°, and at 30 rpm it is 14°.

### Tuning limits found in a sweep

864 starts (I/f current 1.5–4 A, load 0–0.4 N·m, handover 200–500 rpm, PLL
30–100 Hz, 4 rotor angles, both directions, typical sensors):

- With PLL ≥ 50 Hz and handover ≥ 300 rpm, every start reached the set speed.
- PLL 30 Hz with the 20 Hz speed loop: the speed oscillates by ±40 rpm. The PLL is
  inside the speed loop, so it needs to be at least ~2.5× faster.
- Handover at 200 rpm with 2 A: I/f oscillates too much to pass the lock check,
  so the drive stops with a start fault after 1 s. More current fixes it.

The speed loop runs at 20 Hz here (40 Hz with the encoder), well inside the PLL.
At 1500 rpm with typical sensors the speed holds within ±3 rpm, and a 0.2 → 0.6
N·m load step dips it by 293 rpm, recovering in about 0.1 s.

## Browser simulator

`docs/index.html` and `docs/sim.js` are served by GitHub Pages at
<https://atiryus.github.io/pmsm-foc-sim/>. `sim.js` is a line-by-line port of the
plant, the inverter, the sensors and the controllers; Turkish and English UI.
`tools/check_web.js` runs it on the same scenarios as the C programs (needs Node.js):

```
build/sim_foc 1500 > build/foc_1500.csv
build/sim_sensorless 1500 0.2 0.6 > build/sensorless_ideal.csv
node tools/check_web.js build/foc_1500.csv build/sensorless_ideal.csv
```

Encoder FOC agrees within 0.01 rpm; the sensorless start switches over at the
same instant and agrees within 0.6 rpm (the C controller is float, the port double).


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
- **Sensorless tests** (`tests/test_sensorless.c`): observer accuracy in both
  directions, the R and L error terms against closed forms, low-speed scatter,
  full starts with load step (exact and typical sensors, reverse, rated speed),
  starts from 12 rotor angles, staying in I/f below the handover speed, stop
  and restart, no current for a zero set-point at rest, and the stalled-start and
  running-stall faults.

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
4. Sensorless: sliding-mode observer + PLL, alignment, I/f start-up and hand-over - **done**
5. Induction motor and classic VFD: V/f with boost and slip compensation, current limit
6. Protection: over-current and over-voltage trips, fault handling
