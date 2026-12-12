/* JavaScript port of pmsm-foc-sim (src/plant, src/control, src/sim/bench.c).
 * Same equations, same tuning, same one-period control delay. Works in the
 * browser (window.FocSim) and in Node (module.exports) for validation.     */
(function (root) {
  "use strict";
  const TWO_PI = 2 * Math.PI, SQRT3 = Math.sqrt(3), INV_SQRT3 = 1 / Math.sqrt(3);

  const MOTOR = { p: 4, rs: 2.0, ld: 8e-3, lq: 8e-3, psi: 0.07, j: 1e-4, b: 1e-4, vdc: 310, imax: 9 };
  const F_PWM = 10000, TS = 1 / F_PWM, SUBSTEPS = 10, SPEED_DIV = 10, N_CALIB = 1024;

  /* ---------------- plant (src/plant/pmsm.c) ---------------- */
  function Pmsm(m) {
    this.m = m; this.id = 0; this.iq = 0; this.wm = 0; this.thm = 0; this.tload = 0;
  }
  Pmsm.prototype.deriv = function (x, val, vbe, dx) {
    const m = this.m, the = m.p * x[3], we = m.p * x[2];
    const c = Math.cos(the), s = Math.sin(the);
    const vd = c * val + s * vbe, vq = -s * val + c * vbe;
    dx[0] = (vd - m.rs * x[0] + we * m.lq * x[1]) / m.ld;
    dx[1] = (vq - m.rs * x[1] - we * m.ld * x[0] - we * m.psi) / m.lq;
    const te = 1.5 * m.p * (m.psi * x[1] + (m.ld - m.lq) * x[0] * x[1]);
    const tl = x[2] > 0 ? this.tload : x[2] < 0 ? -this.tload : 0;
    if (x[2] === 0 && Math.abs(te) <= this.tload) dx[2] = 0;
    else dx[2] = (te - m.b * x[2] - tl) / m.j;
    dx[3] = x[2];
  };
  Pmsm.prototype.step = function (vabc, dt) {
    const val = (2 * vabc[0] - vabc[1] - vabc[2]) / 3, vbe = (vabc[1] - vabc[2]) / SQRT3;
    const x = [this.id, this.iq, this.wm, this.thm];
    const k1 = [0, 0, 0, 0], k2 = [0, 0, 0, 0], k3 = [0, 0, 0, 0], k4 = [0, 0, 0, 0], xt = [0, 0, 0, 0];
    this.deriv(x, val, vbe, k1);
    for (let i = 0; i < 4; i++) xt[i] = x[i] + 0.5 * dt * k1[i];
    this.deriv(xt, val, vbe, k2);
    for (let i = 0; i < 4; i++) xt[i] = x[i] + 0.5 * dt * k2[i];
    this.deriv(xt, val, vbe, k3);
    for (let i = 0; i < 4; i++) xt[i] = x[i] + dt * k3[i];
    this.deriv(xt, val, vbe, k4);
    for (let i = 0; i < 4; i++) x[i] += dt / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
    if (this.tload > 0 && ((this.wm > 0 && x[2] < 0) || (this.wm < 0 && x[2] > 0))) x[2] = 0;
    this.id = x[0]; this.iq = x[1]; this.wm = x[2];
    this.thm = ((x[3] % TWO_PI) + TWO_PI) % TWO_PI;
  };
  Pmsm.prototype.thetaE = function () { return ((this.m.p * this.thm) % TWO_PI + TWO_PI) % TWO_PI; };
  Pmsm.prototype.iabc = function () {
    const th = this.thetaE(), c = Math.cos(th), s = Math.sin(th);
    const ial = c * this.id - s * this.iq, ibe = s * this.id + c * this.iq;
    return [ial, -0.5 * ial + 0.5 * SQRT3 * ibe, -0.5 * ial - 0.5 * SQRT3 * ibe];
  };
  Pmsm.prototype.torque = function () {
    const m = this.m;
    return 1.5 * m.p * (m.psi * this.iq + (m.ld - m.lq) * this.id * this.iq);
  };

  /* average model; dead-time: each leg loses tanh(i / i0) * td / T of duty (src/plant/inverter.c) */
  function inverter(vdc, d, i, deadtime) {
    const k = deadtime / TS;
    const leg = d.map((x, ph) => {
      if (k > 0) x -= k * Math.tanh(i[ph] / 0.05);
      return Math.min(1, Math.max(0, x)) * vdc;
    });
    const cm = (leg[0] + leg[1] + leg[2]) / 3;
    return leg.map(v => v - cm);
  }

  /* measurement hardware (src/plant/sensors.c): offset, gain, noise, 12-bit ADC, encoder */
  function Sensors() {
    this.bits = 0; this.range = 12; this.offset = [0, 0]; this.gain = [1, 1]; this.noise = 0; this.enc = 0;
    this.seed = 0x2545F491;
  }
  Sensors.prototype.rand = function () {          /* mulberry32 */
    let t = (this.seed += 0x6D2B79F5);
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return (((t ^ (t >>> 14)) >>> 0) + 0.5) / 4294967296;
  };
  Sensors.prototype.gauss = function () {
    return Math.sqrt(-2 * Math.log(this.rand())) * Math.cos(TWO_PI * this.rand());
  };
  /* -> raw readings as the MCU gets them: ADC counts (or amps if bits = 0) and angle */
  Sensors.prototype.read = function (iabc, thm) {
    const raw = [0, 0];
    for (let ph = 0; ph < 2; ph++) {
      let v = this.gain[ph] * iabc[ph] + this.offset[ph];
      if (this.noise > 0) v += this.noise * this.gauss();
      if (this.bits > 0) {
        const half = 1 << (this.bits - 1), lsb = this.range / half;
        raw[ph] = Math.min(2 * half - 1, Math.max(0, Math.round(half + v / lsb)));
      } else raw[ph] = v;
    }
    const th = this.enc > 0 ? (Math.floor(thm / TWO_PI * this.enc) % this.enc) * TWO_PI / this.enc : thm;
    return { a: raw[0], b: raw[1], thm: th };
  };

  /* firmware: counts -> amps, start-up offset calibration (src/control/current_sense.c) */
  function CurrentSense(bits, range, nCalib) {
    this.bits = bits;
    if (bits > 0) { const half = 1 << (bits - 1); this.lsb = range / half; this.zero = [half, half]; }
    else { this.lsb = 1; this.zero = [0, 0]; }
    this.acc = [0, 0]; this.n = 0; this.nTarget = nCalib; this.calibrated = false;
  }
  CurrentSense.prototype.calibrate = function (a, b) {
    if (this.calibrated) return true;
    this.acc[0] += a; this.acc[1] += b;
    if (++this.n >= this.nTarget) {
      this.zero = [this.acc[0] / this.n, this.acc[1] / this.n];
      this.calibrated = true;
    }
    return this.calibrated;
  };
  CurrentSense.prototype.convert = function (a, b) {
    return [(a - this.zero[0]) * this.lsb, (b - this.zero[1]) * this.lsb];
  };

  /* ---------------- control (src/control) ---------------- */
  const clamp = (x, lo, hi) => (x < lo ? lo : x > hi ? hi : x);
  const wrap2pi = x => ((x % TWO_PI) + TWO_PI) % TWO_PI;

  function Pi(kp, ki, ts, lo, hi) { this.kp = kp; this.ki = ki; this.ts = ts; this.lo = lo; this.hi = hi; this.integ = 0; }
  Pi.prototype.step = function (e, ff) {
    let u = this.kp * e + this.integ + ff;
    if (u > this.hi) { if (e < 0) this.integ += this.ki * this.ts * e; u = this.hi; }
    else if (u < this.lo) { if (e > 0) this.integ += this.ki * this.ts * e; u = this.lo; }
    else this.integ += this.ki * this.ts * e;
    return u;
  };

  function svpwm(val, vbe, vdc) {
    const va = val, vb = -0.5 * val + 0.5 * SQRT3 * vbe, vc = -0.5 * val - 0.5 * SQRT3 * vbe;
    const cm = -0.5 * (Math.max(va, vb, vc) + Math.min(va, vb, vc));
    return [va, vb, vc].map(v => clamp(0.5 + (v + cm) / vdc, 0, 1));
  }

  /* sliding-mode observer + PLL (src/control/observer.c) */
  function Observer(m, wMaxElec, pllBw) {
    this.rs = m.rs; this.ls = m.ld;
    this.k = 1.3 * m.psi * wMaxElec;
    this.phi = this.k / (0.6 * this.ls / TS);
    const wn = TWO_PI * pllBw;
    this.kp = 2 * 0.7 * wn; this.ki = wn * wn;
    this.dir = 1;
    this.iaHat = this.ibHat = this.za = this.zb = 0;
    this.theta = this.w = this.integ = this.wFilt = 0;
  }
  Observer.prototype.update = function (ia, ib, va, vb) {
    const ial = ia, ibe = (ia + 2 * ib) * INV_SQRT3, g = TS / this.ls;
    this.iaHat += g * (va - this.rs * this.iaHat - this.za);
    this.ibHat += g * (vb - this.rs * this.ibHat - this.zb);
    this.za = this.k * clamp((this.iaHat - ial) / this.phi, -1, 1);
    this.zb = this.k * clamp((this.ibHat - ibe) / this.phi, -1, 1);
    const mag = Math.hypot(this.za, this.zb);
    if (mag > 1e-3) {
      const err = this.dir * (-this.za * Math.cos(this.theta) - this.zb * Math.sin(this.theta)) / mag;
      this.integ += this.ki * TS * err;
      this.w = this.kp * err + this.integ;
    }
    this.theta = wrap2pi(this.theta + this.w * TS);
    this.wFilt += 0.05 * (this.w - this.wFilt);
  };
  /* filter lag added back, half a period taken off (see observer.c) */
  Observer.prototype.angle = function () {
    const K = this.k / this.phi;
    return wrap2pi(this.theta + Math.atan(this.w * this.ls / (this.rs + K)) - 0.5 * this.w * TS);
  };

  /* sensorless start-up states (src/control/foc.h) */
  const SL = { ALIGN: 0, IF: 1, MERGE: 2, CLOSED: 3, STOP: 4 };

  function Foc(m, cfg) {
    this.m = m; this.cfg = cfg;
    this.tune(cfg.bwCurrent, cfg.bwSpeed);
    this.idRef = 0; this.iqRef = 0; this.wTarget = 0; this.wRef = 0; this.off = false;
    this.wm = 0; this.thPrev = 0; this.cnt = 0; this.started = false;
    this.id = 0; this.iq = 0; this.vd = 0; this.vq = 0; this.thetaE = 0;
    this.obs = new Observer(m, m.p * cfg.wMax, cfg.pllBw);
    this.sl = SL.ALIGN; this.thOl = 0; this.wOl = 0; this.alignT = 0; this.mergeT = 0;
    this.mergeId0 = 0; this.lockT = 0; this.wLock = 0;
    this.emf = 0; this.ifHoldT = 0; this.stallT = 0; this.fault = false;
    this.vHist = [[0, 0], [0, 0]];
    this.ial = 0; this.ibe = 0;
  }
  /* Kp = L wc, Ki = R wc for the current loops; speed loop from J and Kt. Keeps integrators. */
  Foc.prototype.tune = function (bwCurrent, bwSpeed) {
    const m = this.m, wc = TWO_PI * bwCurrent, kt = 1.5 * m.p * m.psi, ws = TWO_PI * bwSpeed;
    const kpw = m.j * ws / kt;
    const keep = this.pd ? [this.pd.integ, this.pq.integ, this.pw.integ] : [0, 0, 0];
    this.pd = new Pi(m.ld * wc, m.rs * wc, TS, -1, 1);
    this.pq = new Pi(m.lq * wc, m.rs * wc, TS, -1, 1);
    this.pw = new Pi(kpw, kpw * ws / 5, TS * SPEED_DIV, -m.imax, m.imax);
    [this.pd.integ, this.pq.integ, this.pw.integ] = keep;
    this.cfg.bwCurrent = bwCurrent; this.cfg.bwSpeed = bwSpeed;
  };
  Foc.prototype.resetLoops = function () { this.pd.integ = this.pq.integ = this.pw.integ = 0; };
  Foc.prototype.speedUpdate = function (thm) {
    if (!this.started) { this.thPrev = thm; this.started = true; return; }
    let d = thm - this.thPrev;
    if (d > Math.PI) d -= TWO_PI;
    if (d < -Math.PI) d += TWO_PI;
    this.thPrev = thm;
    this.wm += 0.5 * (d / (TS * SPEED_DIV) - this.wm);
  };
  /* align, I/f, switch-over (sensorless_angle in foc.c) */
  Foc.prototype.sensorlessAngle = function () {
    const c = this.cfg, m = this.m, thObs = this.obs.angle();
    const dir = this.wTarget < 0 ? -1 : 1, wCmd = Math.abs(this.wTarget);
    if (this.sl === SL.ALIGN) {
      this.alignT += TS;
      const half = 0.5 * c.alignTime, s = this.alignT / (0.5 * half);
      const slide = clamp((this.alignT - half) / (0.5 * half), 0, 1);
      this.thOl = wrap2pi(-dir * 0.5 * Math.PI * (1 - slide));
      this.idRef = 0;
      this.iqRef = dir * c.ifCurrent * Math.min(s, 1);
      if (this.alignT >= c.alignTime) this.sl = SL.IF;
      return this.thOl;
    }
    if (this.sl === SL.IF) {
      const target = dir * Math.min(wCmd, c.wHandover), step = c.ifAccel * TS;
      this.wOl += clamp(target - this.wOl, -step, step);
      this.thOl = wrap2pi(this.thOl + m.p * this.wOl * TS);
      this.idRef = 0; this.iqRef = dir * c.ifCurrent;
      const weOl = m.p * this.wOl;
      const fast = wCmd >= 0.999 * c.wHandover && Math.abs(this.wOl) >= 0.999 * c.wHandover;
      const agrees = Math.abs(this.wLock - weOl) < 0.1 * Math.abs(weOl);
      const hasEmf = this.emf > 0.5 * m.psi * Math.abs(weOl);      /* a stalled rotor makes none */
      this.lockT = fast && agrees && hasEmf ? this.lockT + TS : 0;
      this.ifHoldT = fast ? this.ifHoldT + TS : 0;
      if (this.ifHoldT >= 1) { this.sl = SL.STOP; this.fault = true; return this.thOl; }
      if (this.lockT >= c.lockTime) {
        const so = Math.sin(thObs), co = Math.cos(thObs);
        const iD = co * this.ial + so * this.ibe, iQ = -so * this.ial + co * this.ibe;
        this.sl = SL.MERGE; this.mergeT = 0; this.mergeId0 = iD;
        this.pw.integ = iQ; this.iqRef = iQ; this.idRef = iD;
        this.wm = this.obs.wFilt / m.p; this.wRef = this.wm;
        return thObs;
      }
      return this.thOl;
    }
    if (this.sl === SL.MERGE) {
      this.mergeT += TS;
      const s = this.mergeT / c.mergeTime;
      if (s >= 1) { this.sl = SL.CLOSED; this.idRef = 0; }
      else this.idRef = this.mergeId0 * (1 - s);
    } else if (this.sl === SL.CLOSED) {
      /* stall: speed reported, but under a quarter of the back-EMF it should make */
      const wo = Math.abs(this.obs.wFilt);
      const stall = wo > m.p * 0.5 * c.wHandover && this.emf < 0.25 * m.psi * wo;
      this.stallT = stall ? this.stallT + TS : 0;
      if (this.stallT >= 0.05) { this.sl = SL.STOP; this.fault = true; }
    }
    return thObs;
  };
  /* one PWM interrupt: ia, ib, encoder angle -> duties (foc_step in foc.c) */
  Foc.prototype.step = function (ia, ib, thm, vdc) {
    const m = this.m, c = this.cfg, sens = c.sensorless;
    if (sens) {
      this.obs.dir = this.wTarget < 0 ? -1 : 1;
      this.obs.update(ia, ib, this.vHist[1][0], this.vHist[1][1]);
      this.wLock += (TS / 0.02) * (this.obs.w - this.wLock);
      this.emf += (TS / 0.02) * (Math.hypot(this.obs.za, this.obs.zb) - this.emf);
    }
    const wMin = 0.5 * c.wHandover, dir = this.wTarget < 0 ? -1 : 1;
    const below = Math.abs(this.wTarget) < wMin;
    if (sens && !this.off && below &&
        (this.sl === SL.ALIGN || (this.sl === SL.IF && Math.abs(this.wOl) <= wMin))) this.sl = SL.STOP;
    if (below) this.fault = false;                   /* a stop command acknowledges a fault */
    if (sens && !this.off && this.sl === SL.STOP && !below && !this.fault) {
      this.sl = SL.ALIGN; this.alignT = this.lockT = this.wOl = this.thOl = this.ifHoldT = this.stallT = 0;
      this.resetLoops();
    }
    if (++this.cnt >= SPEED_DIV) {
      this.cnt = 0;
      if (sens) this.wm = this.obs.wFilt / m.p; else this.speedUpdate(thm);
      if (!this.off && (!sens || this.sl === SL.MERGE || this.sl === SL.CLOSED)) {
        const tw = TS * SPEED_DIV, stepMax = c.accel * tw;
        const target = sens && below ? dir * wMin : this.wTarget;
        const dw = clamp(target - this.wRef, -stepMax, stepMax);
        this.wRef += dw;
        const kt = 1.5 * m.p * m.psi;
        this.iqRef = this.pw.step(this.wRef - this.wm, m.j * (dw / tw) / kt);
        this.idRef = 0;
        if (sens && this.sl === SL.CLOSED && below && Math.abs(this.wRef) <= 1.001 * wMin) this.sl = SL.STOP;
      }
    }
    const openLoop = sens && !this.off && this.sl < SL.MERGE;
    this.ial = ia; this.ibe = (ia + 2 * ib) * INV_SQRT3;
    if (!sens) this.thetaE = wrap2pi(m.p * thm);
    else if (!this.off) this.thetaE = this.sensorlessAngle();
    else this.thetaE = this.obs.angle();
    const s = Math.sin(this.thetaE), co = Math.cos(this.thetaE);
    this.id = co * this.ial + s * this.ibe; this.iq = -s * this.ial + co * this.ibe;

    if (this.off || (sens && this.sl === SL.STOP)) {   /* PWM off: zero voltage, loops reset */
      if (this.off) this.resetLoops();
      this.vd = this.vq = 0;
      this.vHist[1] = this.vHist[0]; this.vHist[0] = [0, 0];
      return [0.5, 0.5, 0.5];
    }

    const we = openLoop ? m.p * this.wOl : m.p * this.wm, vmax = 0.95 * vdc * INV_SQRT3;
    const ffd = -we * m.lq * this.iq, ffq = we * (m.ld * this.id + m.psi);
    this.pd.lo = -vmax; this.pd.hi = vmax;
    this.vd = this.pd.step(this.idRef - this.id, ffd);
    const vqmax = Math.sqrt(vmax * vmax - this.vd * this.vd);
    this.pq.lo = -vqmax; this.pq.hi = vqmax;
    this.vq = this.pq.step(this.iqRef - this.iq, ffq);

    const th = this.thetaE + 1.5 * we * TS, sv = Math.sin(th), cv = Math.cos(th);
    const val = cv * this.vd - sv * this.vq, vbe = sv * this.vd + cv * this.vq;
    const d = svpwm(val, vbe, vdc);
    this.vHist[1] = this.vHist[0]; this.vHist[0] = [val, vbe];
    if (c.dtComp > 0) {
      /* add back sign(i) * td/T per leg; the sign comes from the reference current */
      const ra = cv * this.idRef - sv * this.iqRef, rb = sv * this.idRef + cv * this.iqRef;
      const ia = ra, ib = -0.5 * ra + 0.5 * SQRT3 * rb, ic = -ia - ib;
      [ia, ib, ic].forEach((i, k) => { d[k] = clamp(d[k] + c.dtComp * Math.tanh(i / 0.1), 0, 1); });
    }
    return d;
  };

  /* open-loop V/f (src/sim/sim_vf.c): 0.5 V/Hz + 5 V boost, frequency ramps at accel */
  function Vf(m, cfg) { this.m = m; this.cfg = cfg; this.f = 0; this.fTarget = 0; this.theta = 0; this.v = 0; }
  Vf.prototype.step = function (vdc) {
    const stepMax = this.cfg.accel / TWO_PI * this.m.p * TS;      /* Hz per period */
    this.f += clamp(this.fTarget - this.f, -stepMax, stepMax);
    this.v = Math.min(5 + 0.5 * Math.abs(this.f), vdc / 2);
    this.theta = ((this.theta + TWO_PI * this.f * TS) % TWO_PI + TWO_PI) % TWO_PI;
    const d = [];
    for (let k = 0; k < 3; k++) d.push(0.5 + this.v * Math.cos(this.theta - k * TWO_PI / 3) / vdc);
    return d;
  };

  /* ---------------- bench (src/sim/bench.c) ---------------- */
  function Sim(opts) {
    opts = opts || {};
    this.m = Object.assign({}, MOTOR);
    const rpm = x => x / 60 * TWO_PI;
    this.cfg = { bwCurrent: opts.bwCurrent || 500, bwSpeed: opts.bwSpeed || 40,
                 accel: opts.accel || (3000 / 60 * TWO_PI / 0.2), dtComp: 0,
                 /* sensorless defaults (src/sim/bench.c) */
                 sensorless: false, alignTime: 0.2, ifCurrent: 2, ifAccel: rpm(1000),
                 wHandover: rpm(300), mergeTime: 0.05, lockTime: 0.1, pllBw: 50, wMax: rpm(3300) };
    this.sens = new Sensors();
    this.deadtime = 0;
    this.calibrate = false;
    this.reset(opts.mode || "foc");
  }
  /* power-up: fresh motor and controllers; with calibration on, the firmware first
   * reads N_CALIB samples with the PWM off (src/sim/bench.c, bench_set_sensing) */
  Sim.prototype.reset = function (mode) {
    this.mode = mode || this.mode;
    /* sensorless: speed loop 20 Hz, well inside the 50 Hz PLL (README, step 4) */
    this.cfg.sensorless = this.mode === "sl";
    this.cfg.bwSpeed = this.cfg.sensorless ? 20 : 40;
    this.plant = new Pmsm(this.m);
    this.foc = new Foc(this.m, this.cfg);
    this.vf = new Vf(this.m, this.cfg);
    this.duty = [0.5, 0.5, 0.5];
    this.t = 0;
    this.cs = new CurrentSense(this.sens.bits, this.sens.range, N_CALIB);
    if (!this.calibrate) this.cs.calibrated = true;
    this.calibrating = this.calibrate;
  };
  /* new sensor hardware; bits changes need a new converter, so the drive restarts */
  Sim.prototype.setSensors = function (p) {
    const bitsChanged = p.bits !== undefined && p.bits !== this.sens.bits;
    Object.assign(this.sens, p);
    if (bitsChanged) return true;
    return false;
  };
  Sim.prototype.setTarget = function (rpm) {
    const w = rpm / 60 * TWO_PI;
    this.foc.wTarget = w;
    this.vf.fTarget = w / TWO_PI * this.m.p;
  };
  Sim.prototype.setLoad = function (nm) { this.plant.tload = nm; };
  /* switch controllers without a jump: each starts from what the motor is doing now */
  Sim.prototype.setMode = function (mode) {
    if (mode === this.mode) return;
    if (mode === "sl") { this.reset("sl"); return; }   /* sensorless always starts from rest */
    if (this.mode === "sl") { this.cfg.sensorless = false; this.foc.tune(this.cfg.bwCurrent, 40); }
    if (mode === "foc") {
      this.foc.resetLoops();
      this.foc.wm = this.plant.wm; this.foc.wRef = this.plant.wm;
      this.foc.thPrev = this.plant.thm; this.foc.started = true;
    } else {
      this.vf.f = this.plant.wm / TWO_PI * this.m.p;
      this.vf.theta = this.plant.thetaE() + Math.PI / 2;   /* voltage near the back-EMF axis */
    }
    this.mode = mode;
  };
  Sim.prototype.period = function () {
    const i = this.plant.iabc();
    const r = this.sens.read(i, this.plant.thm);
    let next;
    if (this.calibrating) {
      /* PWM off while the offsets are measured */
      if (this.cs.calibrate(r.a, r.b)) { this.calibrating = false; this.foc.wRef = this.foc.wm; }
      next = [0.5, 0.5, 0.5];
    } else if (this.mode === "foc" || this.mode === "sl") {
      const ic = this.cs.convert(r.a, r.b);
      next = this.foc.step(ic[0], ic[1], r.thm, this.m.vdc);
    } else {
      next = this.vf.step(this.m.vdc);
    }
    const v = inverter(this.m.vdc, this.duty, i, this.deadtime);
    for (let s = 0; s < SUBSTEPS; s++) this.plant.step(v, TS / SUBSTEPS);
    this.duty = next;
    this.t += TS;
  };
  /* values for display, all from the plant (what the motor really does) */
  Sim.prototype.snapshot = function () {
    const p = this.plant, i = p.iabc();
    const th = p.thetaE(), c = Math.cos(th), s = Math.sin(th);
    const out = {
      t: this.t, rpm: p.wm * 60 / TWO_PI,
      refRpm: this.mode === "vf" ? this.vf.f / this.m.p * 60
            : (this.mode === "sl" && this.foc.sl < SL.MERGE ? this.foc.wOl : this.foc.wRef) * 60 / TWO_PI,
      id: p.id, iq: p.iq, ia: i[0], ib: i[1], ic: i[2],
      ialpha: c * p.id - s * p.iq, ibeta: s * p.id + c * p.iq,
      thetaE: th, thetaM: p.thm, torque: p.torque(), load: p.tload,
    };
    if (this.mode === "sl") {
      const f = this.foc, dz = a => { let e = a - th; e = ((e + Math.PI) % TWO_PI + TWO_PI) % TWO_PI - Math.PI; return e; };
      out.sl = f.sl; out.fault = f.fault; out.emf = f.emf;
      out.estRpm = f.obs.wFilt / this.m.p * 60 / TWO_PI;
      out.thetaObs = f.obs.angle();
      out.thetaCtrl = f.thetaE;
      out.obsErr = dz(out.thetaObs) * 180 / Math.PI;
      out.ctrlErr = dz(out.thetaCtrl) * 180 / Math.PI;
    }
    return out;
  };

  const api = { Sim, MOTOR, F_PWM, TS, N_CALIB, SL };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.FocSim = api;
})(typeof window !== "undefined" ? window : this);
