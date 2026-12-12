#!/usr/bin/env node
/* Checks that the browser simulator (docs/sim.js) computes what the C code does.
 *
 *   build/sim_foc 1500                > build/foc_1500.csv
 *   build/sim_sensorless 1500 0.2 0.6 > build/sensorless_ideal.csv
 *   node tools/check_web.js build/foc_1500.csv build/sensorless_ideal.csv
 *
 * Same scenarios as the C programs, exact sensors. The C controller runs in float,
 * the JavaScript one in double, so small differences are expected. */
const fs = require("fs");
const path = require("path");
const S = require(path.join(__dirname, "..", "docs", "sim.js"));
const TWO_PI = 2 * Math.PI;

function readCsv(f) {
  const L = fs.readFileSync(f, "utf8").trim().split(/\r?\n/), h = L[0].split(",");
  return L.slice(1).map(l => { const v = l.split(",").map(Number), o = {}; h.forEach((k, i) => (o[k] = v[i])); return o; });
}

let failures = 0;
function check(name, got, max) {
  const ok = got <= max;
  if (!ok) failures++;
  console.log(`  [${ok ? "PASS" : "FAIL"}] ${name.padEnd(48)} ${got.toFixed(4).padStart(10)}   (max ${max})`);
}

/* encoder FOC, as sim_foc.c: 1 s ramp, 0.6 N m at 1.5 s */
function foc(csv) {
  const c = readCsv(csv), sim = new S.Sim({ mode: "foc", accel: 1500 / 60 * TWO_PI });
  sim.setTarget(1500);
  let dw = 0, di = 0;
  for (let k = 0, r = 0; k < 2.5 * S.F_PWM && r < c.length; k++) {
    sim.setLoad(sim.t >= 1.5 ? 0.6 : 0);
    if (k % 10 === 0) {
      const s = sim.snapshot(), x = c[r++];
      dw = Math.max(dw, Math.abs(s.rpm - x.speed_rpm));
      di = Math.max(di, Math.abs(s.iq - x.iq));
    }
    sim.period();
  }
  console.log("Encoder FOC, 1500 rpm:");
  check("max speed difference [rpm]", dw, 0.02);
  check("max iq difference [A]", di, 0.001);
}

/* sensorless, as sim_sensorless.c: 0.2 N m, 0.6 N m at 1.5 s */
function sensorless(csv) {
  const c = readCsv(csv), sim = new S.Sim({ mode: "sl", accel: 1500 / 60 * TWO_PI });
  sim.setTarget(1500);
  let dw = 0, de = 0, tC = -1, tJ = -1;
  for (let k = 0, r = 0; k < 2.5 * S.F_PWM && r < c.length; k++) {
    sim.setLoad(sim.t >= 1.5 ? 0.6 : 0.2);
    if (k % 10 === 0) {
      const s = sim.snapshot(), x = c[r++];
      dw = Math.max(dw, Math.abs(s.rpm - x.speed_rpm));
      if (s.t > 0.7) de = Math.max(de, Math.abs(s.estRpm - x.speed_est_rpm));
      if (tC < 0 && x.state >= 2) tC = x.t;
      if (tJ < 0 && s.sl >= 2) tJ = s.t;
    }
    sim.period();
  }
  console.log("Sensorless start, 1500 rpm:");
  check("switch-over instant difference [s]", Math.abs(tC - tJ), 0.001);
  check("max speed difference [rpm]", dw, 1);
  check("max estimated-speed difference after 0.7 s [rpm]", de, 0.1);
}

if (process.argv.length !== 4) { console.log("usage: node tools/check_web.js foc_1500.csv sensorless_ideal.csv"); process.exit(2); }
foc(process.argv[2]);
sensorless(process.argv[3]);
console.log(failures ? `\nFAILED (${failures})` : "\nALL PASSED (0 failures)");
process.exit(failures ? 1 : 0);
