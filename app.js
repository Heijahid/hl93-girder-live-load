(function () {
  const $ = id => document.getElementById(id), v = id => parseFloat($(id).value), f = (x, d = 1) => x.toFixed(d);
  function plot(series, yl, marks) {
    const W = 680, H = 300, m = { l: 62, r: 14, t: 12, b: 40 }; const xs = [], ys = [0];
    series.forEach(s => s.data.forEach(p => { xs.push(p[0]); ys.push(p[1]); }));
    const x0 = Math.min(...xs), x1 = Math.max(...xs); let y0 = Math.min(...ys), y1 = Math.max(...ys); const py = (y1 - y0) * 0.08 || 1; y0 -= py; y1 += py;
    const X = x => m.l + (x - x0) / (x1 - x0) * (W - m.l - m.r), Y = y => H - m.b - (y - y0) / (y1 - y0) * (H - m.t - m.b);
    const tick = (a, b) => { const r = (b - a) / 6, p = Math.pow(10, Math.floor(Math.log10(r))), s = [1, 2, 5, 10].map(k => k * p).find(k => k >= r); const o = []; for (let t = Math.ceil(a / s) * s; t <= b + 1e-9; t += s) o.push(t); return o; };
    let g = '';
    tick(x0, x1).forEach(t => { g += `<line x1="${X(t)}" x2="${X(t)}" y1="${m.t}" y2="${H - m.b}" stroke="#eef"/><text x="${X(t)}" y="${H - m.b + 14}" text-anchor="middle">${+t.toFixed(3)}</text>`; });
    tick(y0, y1).forEach(t => { g += `<line x1="${m.l}" x2="${W - m.r}" y1="${Y(t)}" y2="${Y(t)}" stroke="#eef"/><text x="${m.l - 6}" y="${Y(t) + 4}" text-anchor="end">${+t.toFixed(3)}</text>`; });
    g += `<line x1="${m.l}" x2="${W - m.r}" y1="${Y(0)}" y2="${Y(0)}" stroke="#889"/>`;
    (marks || []).forEach(x => { g += `<polygon points="${X(x)},${Y(0)} ${X(x) - 6},${Y(0) + 10} ${X(x) + 6},${Y(0) + 10}" fill="#556"/>`; });
    series.forEach(s => { g += `<polyline fill="none" stroke="${s.color}" stroke-width="2" points="${s.data.map(p => X(p[0]) + ',' + Y(p[1])).join(' ')}"/>`; });
    g += `<text x="${(W + m.l) / 2}" y="${H - 6}" text-anchor="middle">Distance along the girder (m)</text><text transform="translate(14 ${H / 2}) rotate(-90)" text-anchor="middle">${yl}</text>`;
    return `<svg class="plot" viewBox="0 0 ${W} ${H}" role="img" aria-label="${yl} envelope">${g}</svg>`;
  }
  function run() {
    $('err').textContent = '';
    try {
      const spans = $('spans').value.split(/[ ,;]+/).filter(Boolean).map(Number); if (spans.some(x => !(x > 0)) || !spans.length) throw new Error('Spans must be positive numbers');
      if (spans.reduce((a, b) => a + b, 0) > 400) throw new Error('Keep the total length under 400 m');
      const im = v('im'), env = HL93.envelopes(spans, Math.max(2, Math.round(v('nper'))), { IM: isFinite(im) ? im : 0.33 }), sup = HL93.supports(spans);
      $('pm').innerHTML = plot([{ data: env.M.map(p => [p.x, p.max]), color: '#1d4e89' }, { data: env.M.map(p => [p.x, p.min]), color: '#c0392b' }], 'Moment per lane (kN·m)', sup);
      $('pv').innerHTML = plot([{ data: env.V.map(p => [p.x, p.max]), color: '#1d4e89' }, { data: env.V.map(p => [p.x, p.min]), color: '#c0392b' }], 'Shear per lane (kN)', sup);
      const mp = env.M.reduce((a, b) => b.max > a.max ? b : a), mn = env.M.reduce((a, b) => b.min < a.min ? b : a), vx = env.V.reduce((a, b) => Math.max(b.max, -b.min) > Math.max(a.max, -a.min) ? b : a);
      let dfm = null, dfv = null, dfNote = '';
      if (v('S') > 0) { const d = HL93.distributionFactors(v('S'), Math.max(...spans) * 1000, v('ts'), v('Kg')), two = $('lanes').value === '2'; dfm = two ? d.moment : d.moment1; dfv = two ? d.shear : d.shear1;
        dfNote = `<p>Distribution factors: moment ${f(dfm, 3)}, shear ${f(dfv, 3)} lanes per girder (multiple presence is already inside these formulas).</p>` + (d.outOfRange.length ? `<p class="bad">Outside the range of applicability: ${d.outOfRange.join(', ')}. Use the lever rule or a refined analysis.</p>` : ''); }
      const g = (x, df) => df ? ` → <b>${f(x * df)}</b> per girder` : '';
      $('res').innerHTML = `<table><tbody>
<tr><td>Max positive moment</td><td>${f(mp.max)} kN·m per lane at x = ${f(mp.x, 2)} m (${mp.govMax} + lane)${g(mp.max, dfm)}</td></tr>
${mn.min < -0.05 ? `<tr><td>Max negative moment</td><td>${f(mn.min)} kN·m per lane at x = ${f(mn.x, 2)} m (${mn.govMin} + lane)${g(mn.min, dfm)}</td></tr>` : ''}
<tr><td>Max shear</td><td>${f(Math.max(vx.max, -vx.min))} kN per lane at x = ${f(vx.x, 2)} m${g(Math.max(vx.max, -vx.min), dfv)}</td></tr></tbody></table>${dfNote}
<h3>Support reactions (LL + IM, per lane)</h3><table><thead><tr><th>Support</th><th>x (m)</th><th>Max (kN)</th><th>Governing</th><th>Uplift (kN)</th></tr></thead><tbody>${env.R.map(r => `<tr><td>${r.i + 1}</td><td>${f(r.x, 2)}</td><td>${f(r.max)}</td><td>${r.govMax} + lane</td><td>${f(r.min)}</td></tr>`).join('')}</tbody></table>
<p class="hint">Envelope sections are at ${Math.max(2, Math.round(v('nper')))} equal divisions of each span. The absolute maximum of a simple span lies a little off midspan; add sections to find it.</p>`;
    } catch (e) { $('err').textContent = e.message; }
  }
  $('go').onclick = run; run();
})();
