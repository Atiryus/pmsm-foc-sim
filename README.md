# PMSM Field-Oriented Control Simulation

A PC simulation, in C, of a three-phase PMSM drive: motor and inverter model,
field-oriented current control, and sensorless speed estimation. A second part
drives an induction motor the classic way, with a V/f inverter. The control
code is written the way it would run in a 10 kHz PWM interrupt on an MCU, so it
can later move to real hardware.

**[Live simulator](https://atiryus.github.io/pmsm-foc-sim/)**: the same model and
controllers ported to JavaScript, running in the browser. Switch between V/f,
encoder FOC and sensorless FOC, change speed, load and sensor imperfections, and
watch the rotor and the current vector.

> Steps 1-6 are done: motor/inverter model, V/f baseline, sensored FOC,
> realistic sensing, sensorless FOC, an induction motor with a classic V/f
> drive, and that drive's DC link, protections and fault handling.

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

## Step 5: induction motor and a classic V/f drive

Most of the drives in a factory still run induction motors with no speed sensor
and no field orientation: the drive sets a frequency and a voltage and the motor
follows with some slip. This step builds that drive and measures what each of its
standard features is for.

### Motor (`src/plant/induction.c`)

A representative 0.75 kW, 4-pole, 230 V / 50 Hz cage motor, the kind a
single-phase-input VFD runs (`src/plant/induction_params.h`). The model uses
stator and rotor flux linkages in the stationary frame as states (no matrix
inversion inside RK4) and has the same interface as the PMSM: phase voltages in,
phase currents out. Its nameplate follows from the parameters: 1424 rpm,
5.03 N·m, 2.94 A rms, cos φ 0.74, breakdown torque 2.4 × rated.

`tests/test_induction.c` checks it against the per-phase equivalent circuit
(torque and current at rated, breakdown, locked-rotor and generating slip, all
within 10⁻⁵), against an energy balance over a direct-on-line start (input =
copper losses + friction + load work + stored energy, within 2·10⁻⁶), and
against DC magnetisation (flux Lm·V/Rs, no torque). Started direct on line it
draws 21 A peak, 5.2 × rated.

The bus is the same 310 V. SVPWM gives at most 179 V peak per phase, 5 % short
of the 188 V the motor's 230 V rating needs, so near 50 Hz the drive runs
slightly under-fluxed. Real 230 V single-phase drives have the same limit.

### Drive (`src/control/vfd.c`)

Ramp → V/f curve → voltage vector → SVPWM, once per PWM period, from the two
phase currents and the bus voltage. Each feature can be switched on alone:

- **Manual boost**: a fixed extra voltage at low frequency for the Rs drop.
- **Automatic boost**: sets the voltage so that the stator flux stays at its
  rated value, |v − Rs·i| = ω·ψ_rated, using the measured current.
- **Slip compensation**: estimates the torque as 1.5·p·ψs × i, with ψs from a
  voltage-model observer (leaky integrator with its gain and phase error put
  back), and adds the slip that torque needs, scaled by 1/ψ².
- **Current limit**: above 1.5 × rated current, holds the ramp and moves the
  frequency back toward the rotor, down when motoring and up when braking.

![V/f drive: boost, slip compensation, current limit](docs/vfd.png)

**Low speed (left).** At 5 Hz a plain V/f curve gives too little voltage: the
equivalent circuit allows at most 2.45 N·m there, so the motor stalls under its
5.03 N·m rated load. A 12 V manual boost carries the load at 92 rpm, but it
is there at no load too, where it pushes the magnetising current from 2.54 A to
3.71 A. Automatic boost keeps the stator flux at 0.598 Wb (within 1 %) from 2 to
40 Hz, loaded or not, so the no-load current is 2.54 A at every frequency. Speed
still sags by the slip; with slip compensation as well, the motor holds 150 rpm.

**Slip (middle).** At 25 Hz the rated load costs 69 rpm of slip. Slip
compensation brings the motor back to 750.6 rpm. From 2 to 40 Hz, in both
directions, it holds the set speed within 1 rpm at rated load, and the torque
estimate matches the motor within 0.1 %. The nameplate slip was measured at
0.569 Wb, lower than the 0.598 Wb of the V/f ratio because of the Rs drop; the
drive works this out from the nameplate current and cos φ. Without that
correction the slip was over-compensated by 8 rpm at 10 Hz.

**Current limit (right).** A 0.1 s ramp to 50 Hz is about ten times too fast
for this inertia. Without a limit the current peaks at 20 A. With it the peak
is 9.2 A (1.5 × the limit) and the motor reaches 1500 rpm in about 0.32 s
instead of 0.11 s. With a 0.3 s ramp the peak is 1.2 × the limit; on plain V/f,
1.1 ×. Braking from 50 to 10 Hz in 0.1 s, the limit holds the peak at 6.6 A
instead of 8.1 A.

### What did not work first

- **Boost from the full current vector** (v = Rs·i + jω·ψ): looks exact, but in
  the rotating frame it leaves the stator flux undamped, and the motor oscillated
  at 5 Hz even with no load. Adding Rs·i_active to the V/f voltage was stable but
  over-fluxed the motor: 2.3 × rated flux at 1 Hz.
- **A 10 Hz filter on the boost current**: enough lag to leave the speed ringing
  for about a second after a load step at 17–25 Hz. At 200 Hz the ringing is gone.
- **Current-limit direction**: a slow torque estimate, and then the ramp
  direction, both pulled the frequency the wrong way at some point (below the
  rotor, so the motor braked and the current rose further). An instantaneous
  torque estimate from the flux observer fixed it.

### Limits

- Rated torque is held from 2 Hz up (1:25 speed range). Below 1.5 Hz the flux
  observer is not trusted and the torque estimate is held. With rated load at
  1 Hz the motor stalls.
- With fast ramps under the current limit the current oscillates around the
  limit for about 0.2 s, and the peak still reaches 1.5 × the limit. A hardware
  over-current trip (step 6) has to cover that.
- Sensing is ideal and the inverter has no dead-time here. Step 3 showed what
  real sensing adds.

## Step 6: DC link, protections and fault handling

A drive spends most of its firmware not on control but on staying alive. This
step gives the V/f drive of step 5 a real DC link and the protections a
general-purpose VFD has, then breaks things on purpose.

### DC link and gates off (`src/plant/dcbus.c`, `src/plant/induction.c`)

The bus is now a 680 µF capacitor fed from the rectified mains (310 V behind
1 Ω and a diode), with a 150 Ω brake resistor behind a chopper switch. The diode
is the point: energy the motor sends back while braking cannot return to the
mains, so it charges the capacitor. Between 310 V and the 400 V trip level the
capacitor holds only 22 J. A stop from 1500 rpm with a flywheel load (4 × the
inertia) releases 247 J.

The inverter current into the bus is Σ duty·i, which equals the AC power to
10⁻¹³ W. The mains energy equals the stored, inverter and brake energy within
0.5 J out of 379 J. With the gates blocked the motor's stator is open: no
current flows, the rotor flux decays with Tr = 90 ms, and the rotor coasts.

### Protections (`src/control/protect.c`)

| | Trip level | After the trip |
|---|---|---|
| **OC** over-current | 10.4 A peak (2.5 × rated) | restart, up to 3 times |
| **OV** over-voltage | 400 V | lockout |
| **UV** under-voltage | 200 V while running | restart once the bus is back above 270 V |
| **OL** motor overload, I²t | thermal image, τ = 77 s: 110 % forever, 150 % for 59 s | lockout |

A fault blocks the gates in the period it is seen and latches. OC and UV restart
on their own after 0.1 s, at most three times; ten seconds without a fault
clears the count. Running out of retries, or an OV or OL fault, locks the drive
until it is reset. The tests check the state machine, the chopper's 370/380 V
hysteresis, and the I²t trip times against the closed form: 59.4 s at 150 % and
27.7 s at 200 %, both within 0.5 %, and no trip after 10 minutes at 105 %.

Two functions in the V/f controller act before a trip:

- **OV stall:** above 370 V while braking, the deceleration is held back so
  the motor returns only what the losses can absorb. It works like the current
  limit, but on the bus voltage.
- **Speed search (flying start):** restarts onto a motor that is still turning.

![Protections: braking stop and mains dip](docs/protect.png)

**Braking (left).** A 1 s stop from 1500 rpm with 4 × inertia:

- With no OV handling, the bus reaches 400 V 73 ms into the stop. The drive
  trips and the motor coasts.
- The OV stall keeps the bus at 370–386 V and never trips, but the stop takes
  6.2 s.
- The brake chopper holds the bus at 380 V and stops the motor in 1.6 s. 167 J
  of the 247 J ends up in the resistor; the motor's own losses take the rest.

**Mains dip (right).** At 40 Hz with 0.5 N·m, the mains drops out for 0.3 s.
The capacitor carries the motor for 195 ms, then the drive trips on UV. A 0.1 s
dip rides through with no trip.

- **Restart from 0 Hz** puts a standstill frequency on a motor still turning at
  about 1070 rpm. The current hits the OC level within milliseconds, three
  times. After the third retry the drive locks out and the motor stops.
- **Restart with a speed search** finds the rotor, then rebuilds the voltage
  and carries on. It caught the rotor 0.01 Hz off, with at most 4.6 A, and the
  motor was back at 1200 rpm 0.26 s after the mains returned. Over loads of
  0.3–1 N·m and dips of 0.3–0.4 s, the worst catch was 0.26 Hz off.

The search works in four steps:

1. Hold the last output frequency for 0.1 s at a fifth of the V/f voltage.
2. Scan down at 200 Hz/s.
3. Stop where the air-gap power, v_q·i_q − Rs·|i|², turns negative. At that
   point the output has just passed below the rotor frequency.
4. Add back the 11 ms detection delay (2.2 Hz at this scan rate).

**Load jam.** At 25 Hz the load jumps from 2 to 20 N·m:

- Without the current limit, OC trips 16 ms later. Three restarts trip again,
  then the drive locks out.
- With the current limit there is no trip. The current peaks at 10.1 A, just
  under the 10.4 A OC level, and the motor stalls at the limit. At that 150 %
  current the I²t protection would trip after about a minute.

**Overload.** 1.5 × rated torque at 25 Hz draws 1.34 × rated current.
`sim_protect ol` trips on OL 85.7 s after the load goes on; the closed form
gives 86.0 s.

### What did not work first (speed search)

- **Sign of the active current:** at a fifth of the voltage the copper losses
  keep it positive well below the rotor frequency, so it never flipped.
  Subtracting Rs·|i|² gives the air-gap power, which does flip.
- **Minimum of the current:** too flat beyond a few hertz of slip. The
  switch-on transient also hid it.
- **No initial hold:** the switch-on transient made the drive lock up to 9 Hz
  too high. Holding 0.1 s at the start frequency fixed it.
- **No delay compensation:** the scan locked 2.2 Hz low. Measured at 200 and
  400 Hz/s and at several loads, the delay was 11–12 ms every time, so it is now
  a fixed correction.

### Limits

- The bus is the mean of a single-phase rectifier: no 100 Hz ripple, no
  inrush or pre-charge (it starts charged), and no resistor heating.
- OC acts on the sample of each 100 µs period. A real comparator blocks within
  a microsecond or two.
- Not covered: earth fault, output phase loss, and kinetic buffering. Kinetic
  buffering would brake the motor slightly during a dip to keep the bus up and
  ride through without a trip.
- Step 5's results are unchanged. Without `im_bench_enable_protection()` the
  bench is still the stiff 310 V bus, and `test_vfd` prints exactly what it
  did before.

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

A second page, `docs/vfd.html` with `docs/vfd_sim.js`, runs the induction motor
on the V/f drive of steps 5 and 6:
<https://atiryus.github.io/pmsm-foc-sim/vfd.html>.

- Every feature can be switched on and off live: automatic or manual boost, slip
  compensation, current limit, OV stall, brake chopper, speed search, flywheel load.
- Buttons for a 0.3 s mains dip, a load jam and a fault reset.
- Charts of speed, current and bus voltage with the trip levels.
- Presets for the scenarios in the README: stall at 5 Hz, the braking stop, and
  the mains dip with and without a speed search.

`tools/check_vfd_web.js` compares it with the C programs:

```
make plots
node tools/check_vfd_web.js build
```

Mostly the two agree point by point: within 0.04 rpm and 0.4 mA. The exceptions are
the stretches where the dynamics amplify the float/double rounding, such as the
current limit cycling around its level, the brake chopper switching inside its
hysteresis band, and the OV stall holding the bus. There the curves part and come
back together, and the script compares envelopes instead: peak current, final speed,
20 ms means of the bus voltage. Every trip and restart falls in the same millisecond.

## Code and tests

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
- **Induction motor tests** (`tests/test_induction.c`): equivalent circuit at four
  slips, nameplate, energy balance over a direct-on-line start, DC magnetisation.
- **V/f drive tests** (`tests/test_vfd.c`): stall without boost, constant stator flux
  with automatic boost, set speed and torque estimate with slip compensation (both
  directions), current peaks under the limit for fast ramps and a fast deceleration.
- **Protection tests** (`tests/test_protect.c`): DC/AC power identity of the
  inverter, the fault state machine (retries, lockout, reset, retry window), chopper
  hysteresis, I²t trip times, DC-link energy balance, the braking stop with and
  without OV stall and chopper, a load jam with and without the current limit, and
  mains dips with and without a speed search.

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
5. Induction motor and classic VFD: V/f with boost and slip compensation, current limit - **done**
6. Protection: DC link, over-current, over/under-voltage and I²t trips, OV stall,
   brake chopper, fault latch with auto-restart and speed search - **done**
