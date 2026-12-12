/* JavaScript port of the induction-motor part of pmsm-foc-sim: the motor
 * (src/plant/induction.c), the DC link (src/plant/dcbus.c), the V/f drive
 * (src/control/vfd.c), the protections (src/control/protect.c) and the bench
 * that ties them together (src/sim/im_bench.c). Same equations, same
 * tuning, same one-period control delay. Browser (window.VfdSim) and Node
 * (module.exports, used by tools/check_vfd_web.js).                       */
(function (root) {
  "use strict";
  const TWO_PI = 2 * Math.PI, SQRT3 = Math.sqrt(3), INV_SQRT3 = 1 / SQRT3;
  const F_PWM = 10000, TS = 1 / F_PWM, SUBSTEPS = 10;
  const clamp = (x, lo, hi) => (x < lo ? lo : x > hi ? hi : x);
  const sign = x => (x > 0 ? 1 : x < 0 ? -1 : 0);
  const wrap2pi = x => ((x % TWO_PI) + TWO_PI) % TWO_PI;
  const lpf = fc => 1 - Math.exp(-TWO_PI * fc * TS);

  /* 0.75 kW, 4-pole, 230 V / 50 Hz (src/plant/induction_params.h) */
  const IM = { p: 2, rs: 3.0, rr: 2.6, lls: 0.015, llr: 0.015, lm: 0.22, j: 5e-3, b: 1e-3,
               fRated: 50, vRated: 230, rpmRated: 1424, tRated: 5.03, iRated: 2.94, cosPhi: 0.74 };

  /* ---------------- motor (src/plant/induction.c) ---------------- */
  function Induction(par) {
    this.m = Object.assign({}, par);
    this.psa = this.psb = this.pra = this.prb = 0; this.wm = 0; this.thm = 0;
    this.tload = 0; this.open = false;
  }
  Induction.prototype.cur = function (x) {
    const m = this.m, ls = m.lls + m.lm, lr = m.llr + m.lm, d = ls * lr - m.lm * m.lm;
    return [(lr * x[0] - m.lm * x[2]) / d, (lr * x[1] - m.lm * x[3]) / d,
            (ls * x[2] - m.lm * x[0]) / d, (ls * x[3] - m.lm * x[1]) / d];
  };
  Induction.prototype.tl = function (w) { return w > 0 ? this.tload : w < 0 ? -this.tload : 0; };
  Induction.prototype.deriv = function (x, va, vb, dx) {
    const m = this.m, i = this.cur(x), we = m.p * x[4];
    dx[0] = va - m.rs * i[0];
    dx[1] = vb - m.rs * i[1];
    dx[2] = -m.rr * i[2] - we * x[3];
    dx[3] = -m.rr * i[3] + we * x[2];
    const te = 1.5 * m.p * (x[0] * i[1] - x[1] * i[0]);
    if (x[4] === 0 && Math.abs(te) <= this.tload) dx[4] = 0;
    else dx[4] = (te - m.b * x[4] - this.tl(x[4])) / m.j;
    dx[5] = x[4];
  };
  Induction.prototype.derivOpen = function (x, dx) {
    const m = this.m, lr = m.llr + m.lm, we = m.p * x[4];
    dx[0] = dx[1] = 0;
    dx[2] = -m.rr / lr * x[2] - we * x[3];
    dx[3] = -m.rr / lr * x[3] + we * x[2];
    dx[4] = x[4] === 0 ? 0 : (-m.b * x[4] - this.tl(x[4])) / m.j;
    dx[5] = x[4];
  };
  Induction.prototype.step = function (v, dt) {
    const open = this.open;
    const va = (2 * v[0] - v[1] - v[2]) / 3, vb = (v[1] - v[2]) / SQRT3;
    const x = open ? [0, 0, this.pra, this.prb, this.wm, this.thm]
                   : [this.psa, this.psb, this.pra, this.prb, this.wm, this.thm];
    const f = (y, d) => (open ? this.derivOpen(y, d) : this.deriv(y, va, vb, d));
    const k1 = new Array(6), k2 = new Array(6), k3 = new Array(6), k4 = new Array(6), xt = new Array(6);
    f(x, k1);
    for (let n = 0; n < 6; n++) xt[n] = x[n] + 0.5 * dt * k1[n];
    f(xt, k2);
    for (let n = 0; n < 6; n++) xt[n] = x[n] + 0.5 * dt * k2[n];
    f(xt, k3);
    for (let n = 0; n < 6; n++) xt[n] = x[n] + dt * k3[n];
    f(xt, k4);
    for (let n = 0; n < 6; n++) x[n] += dt / 6 * (k1[n] + 2 * k2[n] + 2 * k3[n] + k4[n]);
    if (open) {
      if (this.wm * x[4] < 0) x[4] = 0;
      const kr = this.m.lm / (this.m.llr + this.m.lm);
      this.pra = x[2]; this.prb = x[3]; this.psa = kr * x[2]; this.psb = kr * x[3];
    } else {
      if (this.tload > 0 && this.wm * x[4] < 0) x[4] = 0;
      this.psa = x[0]; this.psb = x[1]; this.pra = x[2]; this.prb = x[3];
    }
    this.wm = x[4];
    this.thm = wrap2pi(x[5]);
  };
  Induction.prototype.isab = function () {
    const i = this.cur([this.psa, this.psb, this.pra, this.prb]);
    return [i[0], i[1]];
  };
  Induction.prototype.iabc = function () {
    const [a, b] = this.isab();
    return [a, -0.5 * a + 0.5 * SQRT3 * b, -0.5 * a - 0.5 * SQRT3 * b];
  };
  Induction.prototype.torque = function () {
    const [a, b] = this.isab();
    return 1.5 * this.m.p * (this.psa * b - this.psb * a);
  };

  function inverter(vdc, d) {
    const leg = d.map(x => clamp(x, 0, 1) * vdc), cm = (leg[0] + leg[1] + leg[2]) / 3;
    return leg.map(v => v - cm);
  }

  /* ---------------- DC link (src/plant/dcbus.c) ---------------- */
  function DcBus() {
    this.v = 310; this.c = 680e-6; this.vSrc = 310; this.rSrc = 1.0; this.rBrake = 150;
    this.mains = true; this.brake = false; this.eBrake = 0;
  }
  DcBus.prototype.step = function (iInv, dt) {
    const iRect = this.mains && this.v < this.vSrc ? (this.vSrc - this.v) / this.rSrc : 0;
    const iBr = this.brake ? this.v / this.rBrake : 0;
    this.eBrake += this.v * iBr * dt;
    this.v = Math.max(0, this.v + (iRect - iInv - iBr) / this.c * dt);
  };
  const invCurrent = (d, i) => d.reduce((s, x, k) => s + clamp(x, 0, 1) * i[k], 0);

  /* ---------------- V/f drive (src/control/vfd.c) ---------------- */
  const MODE = { RUN: 0, SEARCH: 1 };
  function defaultConfig() {
    const c = {
      p: IM.p, fBase: IM.fRated, vBase: IM.vRated * Math.sqrt(2 / 3), fMax: 100, tAccel: 1, tDecel: 1,
      boostV: 0, autoBoost: false, rsEst: IM.rs, irGain: 1, iFilterHz: 200,
      slipComp: false, tRated: IM.tRated, iRated: IM.iRated, cosPhi: IM.cosPhi, slipMax: 2, tFilterHz: 5,
      iLimitOn: false, iLimit: 1.5 * IM.iRated * Math.SQRT2, iLimKp: 2, iLimKi: 100,
      ovStallOn: false, vOvStall: 370, ovKp: 0.2, ovKi: 20,
      searchV: 0.2, searchRate: 200, searchSettle: 0.1, searchLag: 0.011, remagTime: 0.2,
    };
    c.slipRatedHz = (1 - IM.rpmRated / (60 * IM.fRated / IM.p)) * IM.fRated;
    return c;
  }
  function Vfd(c) {
    this.c = c;
    this.fSet = this.fRef = this.fSlip = this.fOut = 0; this.theta = 0;
    this.psiRated = c.vBase / (TWO_PI * c.fBase);
    const ip = c.iRated * Math.SQRT2, sphi = Math.sqrt(1 - c.cosPhi * c.cosPhi);
    const er = c.vBase - c.rsEst * ip * c.cosPhi, ei = c.rsEst * ip * sphi;
    this.psiNameplate = Math.hypot(er, ei) / (TWO_PI * c.fBase);
    this.psiEst = this.psiRated;
    this.id = this.iq = this.idF = this.iqF = this.iMag = 0;
    this.tEst = this.tFast = 0;
    this.vd = this.vq = 0; this.va = this.vb = 0; this.vaApp = this.vbApp = 0;
    this.psA = this.psB = 0; this.iaPrev = this.ibPrev = 0;
    this.limiting = false; this.ovLimiting = false;
    this.mode = MODE.RUN; this.tMode = 0; this.vScale = 1; this.fLast = 0; this.srch = 0;
  }
  Vfd.prototype.setFrequency = function (f) { this.fSet = clamp(f, -this.c.fMax, this.c.fMax); };
  Vfd.prototype.off = function () {
    this.fLast = this.fOut;
    this.idF = this.iqF = 0; this.psA = this.psB = 0; this.iaPrev = this.ibPrev = 0;
    this.va = this.vb = this.vaApp = this.vbApp = 0; this.vd = this.vq = 0;
    this.tFast = this.tEst = 0; this.psiEst = this.psiRated; this.fSlip = 0;
    this.limiting = this.ovLimiting = false;
  };
  Vfd.prototype.start = function (search) {
    this.tMode = 0;
    if (search && Math.abs(this.fLast) > 1) {
      this.mode = MODE.SEARCH; this.fOut = this.fRef = this.fLast; this.vScale = this.c.searchV; this.srch = 0;
    } else {
      this.mode = MODE.RUN; this.fOut = this.fRef = 0; this.vScale = 1;
    }
  };
  Vfd.prototype.step = function (ia, ib, vdc) {
    const c = this.c;
    /* measurement in the frame of the applied angle */
    const s = Math.sin(this.theta), co = Math.cos(this.theta);
    const ial = ia, ibe = (ia + 2 * ib) * INV_SQRT3;
    this.id = co * ial + s * ibe; this.iq = -s * ial + co * ibe;
    this.iMag = Math.hypot(this.id, this.iq);
    const a = lpf(c.iFilterHz);
    this.idF += a * (this.id - this.idF); this.iqF += a * (this.iq - this.iqF);

    /* stator flux (leaky integrator, gain and phase put back) and torque */
    const wc = TWO_PI;
    this.psA += TS * (this.vaApp - c.rsEst * 0.5 * (ial + this.iaPrev) - wc * this.psA);
    this.psB += TS * (this.vbApp - c.rsEst * 0.5 * (ibe + this.ibPrev) - wc * this.psB);
    this.iaPrev = ial; this.ibPrev = ibe;
    this.vaApp = this.va; this.vbApp = this.vb;
    let pa = this.psA, pb = this.psB, w = TWO_PI * this.fOut;
    if (Math.abs(this.fOut) >= 1) { const k = wc / w; pa = this.psA + k * this.psB; pb = this.psB - k * this.psA; }
    this.tFast = 1.5 * c.p * (pa * ibe - pb * ial);
    if (Math.abs(this.fOut) >= 1.5) {
      this.psiEst += lpf(c.tFilterHz) * (Math.hypot(pa, pb) - this.psiEst);
      this.tEst += lpf(c.tFilterHz) * (this.tFast - this.tEst);
    }
    this.tMode += TS;

    /* speed search */
    if (this.mode === MODE.SEARCH) {
      const sref = this.fRef >= 0 ? 1 : -1;
      const pag = this.vq * this.iqF - c.rsEst * (this.idF * this.idF + this.iqF * this.iqF);
      this.srch += lpf(100) * (pag * sref - this.srch);
      const found = this.tMode > c.searchSettle && this.srch < 0;
      if (found || Math.abs(this.fRef) < 0.5) {
        if (found) this.fRef += sref * c.searchRate * c.searchLag;
        this.mode = MODE.RUN; this.tMode = 0;
      } else if (this.tMode > c.searchSettle) {
        this.fRef -= sref * c.searchRate * TS;
      }
      this.fOut = this.fRef;
    }
    if (this.mode === MODE.RUN && this.vScale < 1)
      this.vScale = Math.min(1, this.vScale + (1 - c.searchV) / c.remagTime * TS);

    /* current limit, OV stall, ramp */
    const over = this.iMag - c.iLimit, dir = this.tFast * this.fOut >= 0 ? 1 : -1;
    const sref = this.fRef >= 0 ? 1 : -1, overV = vdc - c.vOvStall;
    this.limiting = c.iLimitOn && over > 0 && this.mode === MODE.RUN;
    this.ovLimiting = c.ovStallOn && overV > 0 && dir < 0 && this.mode === MODE.RUN;
    let pull = 0;
    if (this.limiting || this.ovLimiting) {
      if (this.limiting) { this.fRef -= dir * sref * c.iLimKi * over * TS; pull += dir * sref * c.iLimKp * over; }
      if (this.ovLimiting) { this.fRef += sref * c.ovKi * overV * TS; pull -= sref * c.ovKp * overV; }
      if (this.fRef * sref < 0) this.fRef = 0;
      if (Math.abs(this.fRef) > c.fMax) this.fRef = sref * c.fMax;
    } else if (this.mode === MODE.RUN) {
      const up = c.fBase / c.tAccel * TS, dn = c.fBase / c.tDecel * TS, df = this.fSet - this.fRef;
      const accel = this.fRef >= 0 ? df > 0 : df < 0, st = accel ? up : dn;
      this.fRef += clamp(df, -st, st);
    }

    /* slip compensation */
    if (!c.slipComp || this.fRef === 0 || this.mode !== MODE.RUN) this.fSlip = 0;
    else if (!this.limiting && !this.ovLimiting) {
      const sm = c.slipMax * c.slipRatedHz, k = this.psiNameplate / this.psiEst;
      this.fSlip = clamp(c.slipRatedHz * this.tEst / c.tRated * k * k, -sm, sm);
    }
    this.fOut = clamp(this.fRef + this.fSlip - pull, -c.fMax, c.fMax);
    if (this.fOut * this.fRef < 0) this.fOut = 0;

    /* voltage */
    const fa = Math.abs(this.fOut);
    w = TWO_PI * this.fOut;
    if (c.autoBoost && this.mode === MODE.RUN) {
      const emf = clamp(w * this.psiRated, -c.vBase, c.vBase), rd = c.irGain * c.rsEst * this.idF;
      const e2 = emf * emf - rd * rd;
      this.vd = 0; this.vq = c.irGain * c.rsEst * this.iqF + Math.sqrt(Math.max(e2, 0)) * sign(this.fOut);
    } else {
      const vm = fa < c.fBase ? c.vBase * fa / c.fBase + c.boostV * (1 - fa / c.fBase) : c.vBase;
      this.vd = 0; this.vq = vm * sign(this.fOut);
      if (this.fOut === 0) this.vq = c.boostV * sign(this.fRef);
    }
    this.vd *= this.vScale; this.vq *= this.vScale;
    const vl = vdc * INV_SQRT3, vmag = Math.hypot(this.vd, this.vq);
    if (vmag > vl) { this.vd *= vl / vmag; this.vq *= vl / vmag; }

    this.theta = wrap2pi(this.theta + w * TS);
    const th = this.theta + 0.5 * w * TS, sv = Math.sin(th), cv = Math.cos(th);
    this.va = cv * this.vd - sv * this.vq; this.vb = sv * this.vd + cv * this.vq;
    const va = this.va, vb = -0.5 * this.va + 0.5 * SQRT3 * this.vb, vc = -0.5 * this.va - 0.5 * SQRT3 * this.vb;
    const cm = -0.5 * (Math.max(va, vb, vc) + Math.min(va, vb, vc));
    return [va, vb, vc].map(x => clamp(0.5 + (x + cm) / vdc, 0, 1));
  };

  /* ---------------- protections (src/control/protect.c) ---------------- */
  const PR = { CHARGING: 0, READY: 1, RUN: 2, FAULT: 3, LOCKOUT: 4 };
  const FAULT = { NONE: 0, OC: 1, OV: 2, UV: 3, OL: 4 };
  function Protect() {
    this.c = { iOc: 10.4, vOv: 400, vUv: 200, vReady: 270, iRated: IM.iRated, olTau: 77, olTrip: 1.21,
               brakeOn: false, vBrOn: 380, vBrOff: 370, restartMask: (1 << FAULT.OC) | (1 << FAULT.UV),
               restartDelay: 0.1, maxRetries: 3, retryWindow: 10 };
    this.state = PR.CHARGING; this.fault = FAULT.NONE; this.tFault = 0; this.tRunning = 0;
    this.retries = 0; this.run = true; this.theta = 0; this.brake = false; this.restart = false; this.trips = 0;
  }
  Protect.prototype.reset = function () {
    if (this.state === PR.LOCKOUT || this.state === PR.FAULT) { this.state = PR.READY; this.retries = 0; this.fault = FAULT.NONE; }
  };
  Protect.prototype.trip = function (f) {
    this.fault = f; this.tFault = 0; this.trips++;
    const may = (this.c.restartMask >> f) & 1;
    this.state = may && this.retries < this.c.maxRetries ? PR.FAULT : PR.LOCKOUT;
  };
  Protect.prototype.step = function (iMag, vdc) {
    const c = this.c;
    this.restart = false;
    if (c.brakeOn) { if (vdc > c.vBrOn) this.brake = true; else if (vdc < c.vBrOff) this.brake = false; }
    else this.brake = false;
    const x = iMag / (Math.SQRT2 * c.iRated);
    this.theta += TS / c.olTau * (x * x - this.theta);
    switch (this.state) {
      case PR.CHARGING:
        if (vdc >= c.vReady) this.state = PR.READY;
        return false;
      case PR.READY:
        if (this.run && vdc >= c.vReady) { this.state = PR.RUN; this.tRunning = 0; this.restart = true; }
        return this.state === PR.RUN;
      case PR.RUN:
        if (!this.run) { this.state = PR.READY; return false; }
        if (iMag > c.iOc) { this.trip(FAULT.OC); return false; }
        if (vdc > c.vOv) { this.trip(FAULT.OV); return false; }
        if (vdc < c.vUv) { this.trip(FAULT.UV); return false; }
        if (this.theta > c.olTrip) { this.trip(FAULT.OL); return false; }
        this.tRunning += TS;
        if (this.tRunning > c.retryWindow) this.retries = 0;
        return true;
      case PR.FAULT:
        this.tFault += TS;
        if (!this.run) { this.state = PR.READY; this.retries = 0; return false; }
        if (this.tFault >= c.restartDelay && vdc >= c.vReady) {
          this.retries++; this.state = PR.RUN; this.tRunning = 0; this.restart = true; return true;
        }
        return false;
      default:
        this.tFault += TS;
        return false;
    }
  };

  /* ---------------- bench (src/sim/im_bench.c) ---------------- */
  function Sim(opts) {
    opts = opts || {};
    this.cfg = Object.assign(defaultConfig(), opts.vfd || {});
    this.m = new Induction(IM);
    this.vfd = new Vfd(this.cfg);
    this.bus = new DcBus();
    this.prot = new Protect();
    this.useProtect = !!opts.protect;
    this.speedSearch = false;
    this.gates = !this.useProtect;
    this.m.open = this.useProtect;
    this.duty = [0.5, 0.5, 0.5];
    this.t = 0;
  }
  Sim.prototype.period = function () {
    const i = this.m.iabc();
    const vdc = this.useProtect ? this.bus.v : 310;
    if (this.useProtect) {
      const imag = Math.hypot(i[0], (i[0] + 2 * i[1]) / SQRT3), was = this.gates;
      this.gates = this.prot.step(imag, vdc);
      this.bus.brake = this.prot.brake;
      if (was && !this.gates) this.vfd.off();
      if (this.prot.restart) this.vfd.start(this.speedSearch && this.prot.trips > 0);
      this.m.open = !this.gates;
    }
    const next = this.gates ? this.vfd.step(i[0], i[1], vdc) : [0.5, 0.5, 0.5];
    const d = this.duty, dt = TS / SUBSTEPS;
    for (let s = 0; s < SUBSTEPS; s++) {
      const is = this.m.iabc();
      const v = inverter(this.useProtect ? this.bus.v : 310, d);
      this.m.step(v, dt);
      if (this.useProtect) this.bus.step(this.m.open ? 0 : invCurrent(d, is), dt);
    }
    this.duty = this.gates ? next : [0.5, 0.5, 0.5];
    this.t += TS;
  };
  Sim.prototype.rpm = function () { return this.m.wm * 60 / TWO_PI; };
  Sim.prototype.snapshot = function () {
    const m = this.m, [a, b] = m.isab(), v = this.vfd;
    return {
      t: this.t, rpm: this.rpm(), syncRpm: (this.gates ? v.fOut : 0) * 60 / IM.p,
      refRpm: v.fRef * 60 / IM.p, fOut: this.gates ? v.fOut : 0,
      ia: a, ib: b, iMag: Math.hypot(a, b), torque: m.torque(), load: m.tload,
      psa: m.psa, psb: m.psb, thetaE: wrap2pi(IM.p * m.thm),
      vdc: this.useProtect ? this.bus.v : 310, state: this.prot.state, fault: this.prot.fault,
      brake: this.bus.brake, theta: this.prot.theta, mains: this.bus.mains,
      search: this.gates && v.mode === MODE.SEARCH, limiting: v.limiting, ovLimiting: v.ovLimiting,
      gates: this.gates,
    };
  };

  const api = { Sim, IM, F_PWM, TS, PR, FAULT, MODE };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.VfdSim = api;
})(typeof window !== "undefined" ? window : this);
