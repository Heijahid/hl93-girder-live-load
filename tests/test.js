// Run: node tests/test.js — hand calculations, closed-form beam results and a brute-force search.
const assert = require('assert'); const H = require('../hl93.js');
const near = (a, b, tol = 1e-6) => assert.ok(Math.abs(a - b) <= tol * Math.max(1, Math.abs(b)), a + ' vs ' + b);

// --- Influence lines against classical results ---
near(H.supportMoments([20, 20], 10)[1], -3 * 20 / 32, 1e-12);           // P at midspan of span 1: M_B = -3PL/32
near(H.il([20, 20], { type: 'R', i: 1 }, 10), 11 / 16, 1e-12);          // middle reaction 11/16
for (const p of [0, 7.3, 20, 33.1, 50, 61]) { const sp = [20, 30, 15]; let t = 0; for (let i = 0; i <= 3; i++) t += H.il(sp, { type: 'R', i }, p); near(t, 1, 1e-12); } // reactions sum to the load
near(H.il([20], { type: 'M', x: 10 }, 10), 5, 1e-12); near(H.il([20], { type: 'V', x: 5 }, 12), (20 - 12) / 20, 1e-12); near(H.il([20], { type: 'V', x: 15 }, 12), -12 / 20, 1e-12);

// --- Simple span L = 20 m, moment at midspan ---
const L = 20;
// truck centre axle at midspan, 4.3 m spacing: M = 145*5 + (145 + 35)*(10*5.7/20)
const e = H.envelope([L], { type: 'M', x: 10 });
near(e.truck.max, 145 * 5 + 180 * (10 * 5.7 / 20), 1e-9); near(e.truck.max, 1238, 1e-9);
near(e.tandem.max, 110 * 5 + 110 * (10 * 8.8 / 20), 1e-9);              // 1034 kN·m
near(e.lane.pos, 9.3 * L * L / 8, 1e-8);                                  // 465 kN·m
near(e.max, 1.33 * 1238 + 465, 1e-8); assert.strictEqual(e.govMax, 'truck');

// absolute maximum truck moment: centre axle and resultant equidistant from midspan
const xbar = (145 * 4.3 + 145 * 8.6) / 325, ecc = xbar - 4.3, xc = L / 2 - ecc / 2; // front 35 kN axle at xc - 4.3, rear at xc + 4.3
const RA = (35 * (L - (xc - 4.3)) + 145 * (L - xc) + 145 * (L - xc - 4.3)) / L, Mabs = RA * xc - 35 * 4.3;
near(H.envelope([L], { type: 'M', x: xc }).truck.max, Mabs, 1e-6); assert.ok(Mabs > 1238);

// --- Shear at the support of a simple span ---
const v = H.envelope([L], { type: 'V', x: 0 });
near(v.truck.max, 145 + 145 * (L - 4.3) / L + 35 * (L - 8.6) / L, 1e-9);
near(v.tandem.max, 110 + 110 * (L - 1.2) / L, 1e-9); near(v.lane.pos, 9.3 * L / 2, 1e-8);

// --- Two equal continuous spans: lane load over both gives M_B = -wL^2/8 ---
const e2 = H.envelope([30, 30], { type: 'M', x: 30 }); near(e2.lane.neg, -9.3 * 900 / 8, 1e-8); near(e2.lane.pos, 0, 1e-12);

// --- Two-truck case against a brute-force search over every pair of positions ---
function brute(spans, resp) {
  const Lt = spans.reduce((a, b) => a + b, 0), N = Math.round(Lt / 0.05), off = [0, 4.3, 8.6], P = [35, 145, 145]; let best = 0;
  const one = (lead, dir) => { let t = 0; for (let k = 0; k < 3; k++) { const p = dir === 1 ? lead - off[k] : Lt - lead + off[k]; if (p < -1e-9 || p > Lt + 1e-9) continue; const v = P[k] * H.il(spans, resp, Math.min(Math.max(p, 0), Lt)); if (v < 0) t += v; } return t; };
  for (const dir of [1, -1]) { const vals = []; for (let i = 0; i <= N + 172; i++) vals.push(one(i * 0.05, dir));
    for (let a = 0; a < vals.length; a++) for (let b = 0; b <= a - 172 - 300; b++) best = Math.min(best, vals[a] + vals[b]); }
  return best;
}
const sp = [20, 20], rs = { type: 'M', x: 20 }; near(H.twoTrucks(sp, rs, -1), brute(sp, rs), 1e-9);

// --- Distribution factors, interior girder (AASHTO LRFD, SI form) ---
const S = 2400, Lm = 25000, ts = 200, Kg = 4e11, k = Math.pow(Kg / (Lm * ts ** 3), 0.1);
const df = H.distributionFactors(S, Lm, ts, Kg);
near(df.moment1, 0.06 + Math.pow(2400 / 4300, 0.4) * Math.pow(2400 / 25000, 0.3) * k);
near(df.moment2, 0.075 + Math.pow(2400 / 2900, 0.6) * Math.pow(2400 / 25000, 0.2) * k);
near(df.shear1, 0.36 + 2400 / 7600); near(df.shear2, 0.2 + 2400 / 3600 - (2400 / 10700) ** 2);
assert.strictEqual(df.outOfRange.length, 0); assert.ok(H.distributionFactors(5000, Lm, ts, Kg).outOfRange.length === 1);

assert.throws(() => H.envelope([], { type: 'M', x: 0 })); assert.throws(() => H.envelope([20, -5], { type: 'M', x: 0 }));
console.log('all hl93 tests passed');
