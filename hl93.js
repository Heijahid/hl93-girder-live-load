/* HL-93 live load (AASHTO LRFD) on simple or continuous girders by influence lines.
   Units: m, kN, kN·m. Continuous beams have constant EI and simple supports. */
(function (root) {
  const TRUCK = [35, 145, 145], TANDEM = [110, 110], LANE = 9.3, IM = 0.33, DX = 0.05;
  function check(spans) { if (!Array.isArray(spans) || !spans.length || spans.some(L => !(L > 0))) throw new Error('Give one or more positive span lengths'); }
  const supports = spans => spans.reduce((a, L) => (a.push(a[a.length - 1] + L), a), [0]);
  // Support moments for a unit load at global position p (three-moment equation, Thomas algorithm).
  function supportMoments(spans, p) {
    const n = spans.length, x = supports(spans), M = new Array(n + 1).fill(0); if (n === 1) return M;
    const a = [], b = [], c = [], d = [];
    for (let i = 1; i < n; i++) { // equation at interior support i: spans i (left) and i+1 (right), 1-based
      const Ll = spans[i - 1], Lr = spans[i]; a.push(Ll); b.push(2 * (Ll + Lr)); c.push(Lr); let r = 0;
      if (p >= x[i - 1] && p <= x[i]) { const s = p - x[i - 1]; r += s * (Ll * Ll - s * s) / Ll; }
      if (p >= x[i] && p <= x[i + 1]) { const s = x[i + 1] - p; r += s * (Lr * Lr - s * s) / Lr; }
      d.push(-r);
    }
    const m = b.length; for (let i = 1; i < m; i++) { const w = a[i] / b[i - 1]; b[i] -= w * c[i - 1]; d[i] -= w * d[i - 1]; }
    const sol = new Array(m); sol[m - 1] = d[m - 1] / b[m - 1]; for (let i = m - 2; i >= 0; i--) sol[i] = (d[i] - c[i] * sol[i + 1]) / b[i];
    for (let i = 1; i < n; i++) M[i] = sol[i - 1]; return M;
  }
  function locate(spans, x) { const s = supports(spans); for (let k = 0; k < spans.length; k++) if (x <= s[k + 1] + 1e-12 || k === spans.length - 1) return { k, xi: Math.min(Math.max(x - s[k], 0), spans[k]), x0: s[k] }; }
  // Influence value at load position p for: {type:'M'|'V', x} (section) or {type:'R', i} (support index from 0).
  function il(spans, resp, p) {
    const s = supports(spans), Mo = supportMoments(spans, p);
    if (resp.type === 'R') {
      const i = resp.i, n = spans.length; let R = 0;
      // a load standing exactly on support i goes to that support once (half-open intervals)
      if (i < n) { const L = spans[i], a = p - s[i]; R += (a >= 0 && a < L ? (L - a) / L : 0) + (Mo[i + 1] - Mo[i]) / L; }
      if (i > 0) { const L = spans[i - 1], a = p - s[i - 1]; R += (a > 0 && (a < L || (i === n && a <= L)) ? a / L : 0) - (Mo[i] - Mo[i - 1]) / L; }
      return R;
    }
    const { k, xi } = locate(spans, resp.x), L = spans[k], a = p - s[k], inSpan = a >= 0 && a <= L, Ml = Mo[k], Mr = Mo[k + 1];
    if (resp.type === 'M') return (inSpan ? (xi <= a ? (L - a) * xi / L : a * (L - xi) / L) : 0) + Ml * (1 - xi / L) + Mr * xi / L;
    if (resp.type === 'V') return (inSpan ? (xi < a ? (L - a) / L : -a / L) : 0) + (Mr - Ml) / L;
    throw new Error('Unknown response');
  }
  // Lane load: integrate the positive and the negative parts of the influence line (Gauss-Legendre, split at kinks).
  const GL = [[-0.9061798459, 0.2369268851], [-0.5384693101, 0.4786286705], [0, 0.5688888889], [0.5384693101, 0.4786286705], [0.9061798459, 0.2369268851]];
  function laneEffect(spans, resp, w) {
    const s = supports(spans), br = new Set(s); if (resp.x !== undefined) br.add(resp.x);
    const pts = [...br].sort((p, q) => p - q); let pos = 0, neg = 0;
    for (let j = 0; j < pts.length - 1; j++) {
      const A = pts[j], B = pts[j + 1], nsub = Math.max(1, Math.ceil((B - A) / 0.5)), h = (B - A) / nsub;
      for (let t = 0; t < nsub; t++) { const a = A + t * h, m = a + h / 2; for (const [g, wt] of GL) { const v = il(spans, resp, m + g * h / 2) * wt * h / 2; if (v > 0) pos += v; else neg += v; } }
    }
    return { pos: (w ?? LANE) * pos, neg: (w ?? LANE) * neg };
  }
  // Influence line on a 0.05 m grid (cached: the truck search reuses it for every rear-axle spacing).
  const cache = new Map();
  function ilGrid(spans, resp) {
    const key = spans.join(',') + '|' + resp.type + '|' + (resp.x ?? resp.i); if (cache.has(key)) return cache.get(key);
    const s = supports(spans), N = Math.round(s[s.length - 1] / DX), grid = new Float64Array(N + 1);
    for (let i = 0; i <= N; i++) grid[i] = il(spans, resp, i * DX);
    if (cache.size > 400) cache.clear(); const r = { grid, N }; cache.set(key, r); return r;
  }
  // Moving axle group: offsets (m) behind the lead axle. Axles on the wrong sign of the line are neglected.
  function vehicleExtremes(spans, resp, loads, offsets) {
    const s = supports(spans), Lt = s[s.length - 1], { grid, N } = ilGrid(spans, resp);
    const ext = { max: { v: 0, pos: null }, min: { v: 0, pos: null } }, span = Math.round(offsets[offsets.length - 1] / DX);
    for (const dir of [1, -1]) for (let lead = 0; lead <= N + span; lead++) { // dir 1: lead axle at the right, moving right
      let up = 0, dn = 0; for (let k = 0; k < loads.length; k++) { const idx = dir === 1 ? lead - Math.round(offsets[k] / DX) : N - lead + Math.round(offsets[k] / DX); if (idx < 0 || idx > N) continue; const v = loads[k] * grid[idx]; if (v > 0) up += v; else dn += v; }
      if (up > ext.max.v) ext.max = { v: up, lead: lead * DX, dir }; if (dn < ext.min.v) ext.min = { v: dn, lead: lead * DX, dir };
    }
    // refine with exact influence values around the best grid position
    const exact = (lead, dir, sign) => { let t = 0; for (let k = 0; k < loads.length; k++) { const p = dir === 1 ? lead - offsets[k] : Lt - lead + offsets[k]; if (p < 0 || p > Lt) continue; const v = loads[k] * il(spans, resp, p); if (v * sign > 0) t += v; } return t; };
    for (const [key, sign] of [['max', 1], ['min', -1]]) {
      const e = ext[key]; if (e.lead === undefined) continue;
      for (let j = -100; j <= 100; j++) { const v = exact(e.lead + j * DX / 100, e.dir, sign); if (v * sign > e.v * sign) e.v = v; }
      if (resp.x !== undefined) for (const dir of [1, -1]) for (const o of offsets) { // an axle exactly over the section (peak of the line)
        for (const eps of [-1e-9, 1e-9]) { const v = exact((dir === 1 ? resp.x : Lt - resp.x) + o + eps, dir, sign); if (v * sign > e.v * sign) e.v = v; }
      }
    }
    return { max: ext.max.v, min: ext.min.v, grid, N };
  }
  function truckExtremes(spans, resp) { // variable rear spacing 4.3 to 9.0 m
    let best = { max: 0, min: 0, s2max: 4.3, s2min: 4.3 };
    for (let s2 = 4.3; s2 <= 9.0 + 1e-9; s2 = Math.round((s2 + 0.1) * 10) / 10) {
      const r = vehicleExtremes(spans, resp, TRUCK, [0, 4.3, 4.3 + s2]);
      if (r.max > best.max) { best.max = r.max; best.s2max = s2; } if (r.min < best.min) { best.min = r.min; best.s2min = s2; }
      if (spans.length === 1 && resp.type !== 'R' && s2 > 4.3) break; // simple span: 4.3 m governs
    }
    return best;
  }
  // Two design trucks (4.3 m axle spacing), at least 15 m from the lead axle of one to the rear axle of the other.
  // sign = -1: most negative effect (negative moment); sign = +1: most positive (interior reaction). Unfactored, before the 90 %.
  function twoTrucks(spans, resp, sign) {
    const one = ilGrid(spans, resp), g = one.grid, N = one.N, off = [0, 86, 172], gap = 300, M = N + 173; let best = 0;
    for (const dir of [1, -1]) {
      const val = new Float64Array(M); // one truck with its lead axle at index L (axles of the wrong sign neglected)
      for (let L = 0; L < M; L++) { let t = 0; for (let k = 0; k < 3; k++) { const i = dir === 1 ? L - off[k] : N - L + off[k]; if (i < 0 || i > N) continue; const v = TRUCK[k] * g[i]; if (v * sign > 0) t += v; } val[L] = t; }
      let pre = null; // best truck behind, whose lead axle index is at most (rear axle of the front truck) - gap
      for (let L = 0; L < M; L++) { const j = L - 172 - gap; if (j >= 0 && (pre === null || val[j] * sign > pre * sign)) pre = val[j]; if (pre !== null && (pre + val[L]) * sign > best * sign) best = pre + val[L]; }
    }
    return best;
  }
  // Envelope of LL+IM per lane at one response.
  function envelope(spans, resp, opt) {
    check(spans); const im = 1 + (opt && opt.IM !== undefined ? opt.IM : IM);
    const tr = truckExtremes(spans, resp), td = vehicleExtremes(spans, resp, TANDEM, [0, 1.2]), ln = laneEffect(spans, resp);
    let maxV = Math.max(im * tr.max, im * td.max) + ln.pos;
    let minV = Math.min(im * tr.min, im * td.min) + ln.neg, gov = tr.min * im < td.min * im ? 'truck' : 'tandem';
    const interiorR = resp.type === 'R' && resp.i > 0 && resp.i < spans.length; let govMax = im * tr.max >= im * td.max ? 'truck' : 'tandem';
    if (spans.length > 1 && resp.type === 'M') { const two = 0.9 * (im * twoTrucks(spans, resp, -1) + ln.neg); if (two < minV) { minV = two; gov = 'two trucks (90 %)'; } }
    if (interiorR) { const two = 0.9 * (im * twoTrucks(spans, resp, 1) + ln.pos); if (two > maxV) { maxV = two; govMax = 'two trucks (90 %)'; } }
    return { max: maxV, min: minV, govMax, govMin: gov, truck: tr, tandem: td, lane: ln };
  }
  // Envelopes of moment and shear at sections (nPer per span) and of support reactions.
  function envelopes(spans, nPer, opt) {
    check(spans); nPer = nPer || 10; const s = supports(spans), M = [], V = [], R = [];
    spans.forEach((L, k) => { for (let j = 0; j <= nPer; j++) { const x = s[k] + L * j / nPer; const em = envelope(spans, { type: 'M', x }, opt), ev = envelope(spans, { type: 'V', x }, opt); M.push({ x, span: k, ...em }); V.push({ x, span: k, ...ev }); } });
    for (let i = 0; i <= spans.length; i++) R.push({ i, x: s[i], ...envelope(spans, { type: 'R', i }, opt) });
    return { M, V, R };
  }
  // Interior girder distribution factors, AASHTO LRFD Tables 4.6.2.2.2b-1 and 4.6.2.2.3a-1 (S, L, ts in mm; Kg in mm^4).
  function distributionFactors(S, L, ts, Kg) {
    if (!(S > 0 && L > 0 && ts > 0 && Kg > 0)) throw new Error('Give S, L, ts and Kg as positive numbers');
    const k = Math.pow(Kg / (L * ts ** 3), 0.1);
    const m1 = 0.06 + Math.pow(S / 4300, 0.4) * Math.pow(S / L, 0.3) * k, m2 = 0.075 + Math.pow(S / 2900, 0.6) * Math.pow(S / L, 0.2) * k;
    const v1 = 0.36 + S / 7600, v2 = 0.2 + S / 3600 - Math.pow(S / 10700, 2);
    const range = [[S >= 1100 && S <= 4900, '1100 ≤ S ≤ 4900 mm'], [ts >= 110 && ts <= 300, '110 ≤ ts ≤ 300 mm'], [L >= 6000 && L <= 73000, '6000 ≤ L ≤ 73000 mm'], [Kg >= 4e9 && Kg <= 3e12, '4×10⁹ ≤ Kg ≤ 3×10¹² mm⁴']].filter(r => !r[0]).map(r => r[1]);
    return { moment1: m1, moment2: m2, moment: Math.max(m1, m2), shear1: v1, shear2: v2, shear: Math.max(v1, v2), outOfRange: range };
  }
  const api = { TRUCK, TANDEM, LANE, IM, DX, supports, supportMoments, il, laneEffect, vehicleExtremes, truckExtremes, twoTrucks, envelope, envelopes, distributionFactors };
  if (typeof module !== 'undefined') module.exports = api; else root.HL93 = api;
})(typeof window !== 'undefined' ? window : globalThis);
