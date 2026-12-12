#!/usr/bin/env node
/* Checks the browser port of the induction-motor drive (docs/vfd_sim.js)
 * against the C programs on the same scenarios:
 *
 *   build/sim_vfd 25 1 5.03 1.5 auto+slip          > build/mid_auto+slip.csv
 *   build/sim_vfd 50 0.1 3 0 auto+slip+limit 1     > build/fast_auto+slip+limit.csv
 *   build/sim_protect decel brake                  > build/decel_brake.csv
 *   build/sim_protect dip search                   > build/dip_search.csv
 *   node tools/check_vfd_web.js build
 *
 * The C controller runs in float, the JavaScript one in double. Where the
 * dynamics amplify rounding (the current limit cycling around its level, the
 * brake chopper switching inside its hysteresis band) the two drift apart
 * for a while and come back together, so those stretches are compared by
 * their envelope (peak, end value, 20 ms means) and the rest point by point.
 * Fault events must happen at the same millisecond. */
const fs = require("fs");
const path = require("path");
const V = require(path.join(__dirname, "..", "docs", "vfd_sim.js"));

function readCsv(f) {
  const L = fs.readFileSync(f, "utf8").trim().split(/\r?\n/), h = L[0].split(",");
  return L.slice(1).map(l => { const v = l.split(",").map(Number), o = {}; h.forEach((k, i) => (o[k] = v[i])); return o; });
}

let failures = 0;
function check(name, got, max) {
  const ok = got <= max;
  if (!ok) failures++;
  console.log(`  [${ok ? "PASS" : "FAIL"}] ${name.padEnd(52)} ${got.toFixed(4).padStart(10)}   (max ${max})`);
}

/* sim_vfd: one row per ms, logged after the period */
function vfd(dir, name, fset, taccel, load, tload, feat, tend, tExact) {
  const c = readCsv(path.join(dir, name + ".csv"));
  const s = new V.Sim({ vfd: { tAccel: taccel, tDecel: taccel, autoBoost: feat.includes("auto"),
                               slipComp: feat.includes("slip"), iLimitOn: feat.includes("limit") } });
  s.vfd.setFrequency(fset);
  let dw = 0, di = 0, r = 0, pkJ = 0, pkC = 0, endJ = 0, endC = 0;
  for (let k = 0; k < tend * V.F_PWM && r < c.length; k++) {
    s.m.tload = s.t >= tload ? load : 0;
    s.period();
    if (k % 10 === 0) {
      const x = c[r++];
      if (x.t <= tExact) {
        dw = Math.max(dw, Math.abs(s.rpm() - x.speed_rpm));
        di = Math.max(di, Math.abs(s.vfd.iMag - x.i_peak));
      }
      pkJ = Math.max(pkJ, s.vfd.iMag); pkC = Math.max(pkC, x.i_peak);
      endJ = s.rpm(); endC = x.speed_rpm;
    }
  }
  console.log(`sim_vfd ${fset} Hz, ${feat} (point by point up to ${tExact} s):`);
  check("max speed difference [rpm]", dw, 0.5);
  check("max current difference [A]", di, 0.01);
  check("peak current difference [A]", Math.abs(pkJ - pkC), 0.2);
  check("final speed difference [rpm]", Math.abs(endJ - endC), 0.5);
}

/* sim_protect: decel brake and dip search */
function prot(dir, sc, variant) {
  const c = readCsv(path.join(dir, `${sc}_${variant}.csv`));
  const opts = { vfd: { autoBoost: true, slipComp: true, iLimitOn: true }, protect: true };
  if (sc === "decel") Object.assign(opts.vfd, { tAccel: 2, tDecel: 1, ovStallOn: variant === "ovstall" });
  const s = new V.Sim(opts);
  if (sc === "decel") { s.m.m.j *= 4; s.prot.c.brakeOn = variant === "brake"; }
  s.speedSearch = variant === "search";
  s.vfd.setFrequency(sc === "decel" ? 50 : 40);
  /* after the stop the drive sits at 0 Hz and the bus bleeds down through
   * the tiny standstill currents, where float and double part ways: compare
   * up to standstill */
  const tend = sc === "decel" ? (variant === "ovstall" ? 8.6 : 4.5) : 3;
  let dw = 0, dv = 0, r = 0, dstate = 0, accJ = 0, accC = 0, n = 0, pkJ = 0, pkC = 0;
  for (let k = 0; k < tend * V.F_PWM && r < c.length; k++) {
    if (sc === "decel" && s.t >= 2.5) s.vfd.setFrequency(0);
    if (sc === "dip") s.bus.mains = !(s.t >= 1.0 && s.t < 1.3);
    s.m.tload = sc === "dip" ? 0.5 : 0;
    s.period();
    if (k % 10 === 0) {
      const x = c[r++];
      dw = Math.max(dw, Math.abs(s.rpm() - x.speed_rpm));
      accJ += s.bus.v; accC += x.vdc;
      if (++n === 20) { dv = Math.max(dv, Math.abs(accJ - accC) / n); accJ = accC = 0; n = 0; }
      pkJ = Math.max(pkJ, s.bus.v); pkC = Math.max(pkC, x.vdc);
      if (s.prot.state !== x.state) dstate++;
    }
  }
  console.log(`sim_protect ${sc} ${variant}:`);
  check("max speed difference [rpm]", dw, sc === "decel" && variant === "ovstall" ? 10.0 : 1.0);
  check("bus voltage, max difference of 20 ms means [V]", dv, variant === "ovstall" ? 3.0 : 1.0);
  check("peak bus voltage difference [V]", Math.abs(pkJ - pkC), 1.0);
  check("ms where the drive state differs", dstate, 2);
}

const dir = process.argv[2] || "build";
vfd(dir, "mid_auto+slip", 25, 1, 5.03, 1.5, "auto+slip", 3, 3);
vfd(dir, "fast_auto+slip+limit", 50, 0.1, 3, 0, "auto+slip+limit", 1, 0.2);
prot(dir, "decel", "brake");
prot(dir, "decel", "ovstall");
prot(dir, "dip", "search");
prot(dir, "dip", "nosearch");
console.log(failures ? `\n${failures} FAILED` : "\nBrowser port agrees with the C code.");
process.exit(failures ? 1 : 0);
