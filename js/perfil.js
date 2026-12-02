/* GeoIAN · Clasificador LiDAR — eje, perfil longitudinal, rasante y perfiles transversales
   Autor: Ian Arias Carrasco (GeoIAN) · Licencia MIT */

export const km = s => { const k = Math.floor(s / 1000 + 1e-9), m = s - k * 1000; return k + '+' + m.toFixed(m % 1 ? 1 : 0).padStart(m % 1 ? 5 : 3, '0'); };

/* Eje como polilínea: kilometraje acumulado, punto a una distancia y proyección de un punto */
export function alignment(v) {
  const cum = [0]; for (let k = 1; k < v.length; k++) cum.push(cum[k - 1] + Math.hypot(v[k][0] - v[k - 1][0], v[k][1] - v[k - 1][1]));
  const L = cum[cum.length - 1];
  function at(s) {
    s = Math.max(0, Math.min(L, s)); let k = 0; while (k < v.length - 2 && cum[k + 1] < s) k++;
    const l = cum[k + 1] - cum[k] || 1, t = (s - cum[k]) / l, ux = (v[k + 1][0] - v[k][0]) / l, uy = (v[k + 1][1] - v[k][1]) / l;
    return { x: v[k][0] + ux * (s - cum[k]), y: v[k][1] + uy * (s - cum[k]), ux, uy, k, t };
  }
  function project(x, y) { // -> {s, o} o > 0 a la izquierda del avance
    let best = Infinity, bs = 0, bo = 0;
    for (let k = 0; k < v.length - 1; k++) {
      const ax = v[k][0], ay = v[k][1], dx = v[k + 1][0] - ax, dy = v[k + 1][1] - ay, l2 = dx * dx + dy * dy || 1e-12;
      let t = ((x - ax) * dx + (y - ay) * dy) / l2; const out = t < 0 || t > 1; t = Math.max(0, Math.min(1, t));
      const px = ax + t * dx, py = ay + t * dy, d2 = (x - px) ** 2 + (y - py) ** 2;
      if (d2 < best) { best = d2; const l = Math.sqrt(l2); bs = cum[k] + t * l; bo = ((x - ax) * -dy + (y - ay) * dx) / l; if (out && (k === 0 && t === 0 || k === v.length - 2 && t === 1)) bo = Infinity; }
    }
    return { s: bs, o: bo };
  }
  return { v, cum, L, at, project };
}

/* Puntos del corredor y perfil del terreno por estaciones */
export function longProfile(D, cls, visible, al, opt) {
  const hw = opt.width / 2, step = Math.max(0.5, opt.step), isG = new Uint8Array(256); (opt.ground || [2, 40]).forEach(c => isG[c] = 1);
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity; for (const p of al.v) { x0 = Math.min(x0, p[0]); x1 = Math.max(x1, p[0]); y0 = Math.min(y0, p[1]); y1 = Math.max(y1, p[1]); }
  x0 -= hw; y0 -= hw; x1 += hw; y1 += hw;
  const idx = [], S = [], O = [];
  for (let i = 0; i < D.n; i++) {
    const x = D.X[i], y = D.Y[i]; if (x < x0 || x > x1 || y < y0 || y > y1) continue;
    const pr = al.project(x, y); if (Math.abs(pr.o) > hw) continue;
    idx.push(i); S.push(pr.s); O.push(pr.o);
  }
  const nb = Math.max(1, Math.ceil(al.L / step) + 1), gz = Array.from({ length: nb }, () => []), top = new Float64Array(nb).fill(-Infinity);
  for (let k = 0; k < idx.length; k++) { const i = idx[k], c = cls[i]; if (c === 7 || c === 18) continue; const b = Math.min(nb - 1, Math.round(S[k] / step)); if (isG[c]) gz[b].push(D.Z[i]); if (D.Z[i] > top[b] && visible(i)) top[b] = D.Z[i]; }
  const st = [];
  for (let b = 0; b < nb; b++) {
    const s = Math.min(al.L, b * step), a = gz[b].sort((p, q) => p - q), p = al.at(s);
    st.push({ s, x: p.x, y: p.y, zt: a.length ? a[a.length >> 1] : NaN, zs: isFinite(top[b]) ? top[b] : NaN, n: a.length });
  }
  // completar estaciones sin suelo por interpolación lineal
  for (let b = 0; b < nb; b++) if (!isFinite(st[b].zt)) {
    let l = b - 1, r = b + 1; while (l >= 0 && !isFinite(st[l].zt)) l--; while (r < nb && !isFinite(st[r].zt)) r++;
    if (l >= 0 && r < nb) { st[b].zt = st[l].zt + (st[r].zt - st[l].zt) * (st[b].s - st[l].s) / (st[r].s - st[l].s); st[b].interp = true; }
    else if (l >= 0) { st[b].zt = st[l].zt; st[b].interp = true; } else if (r < nb) { st[b].zt = st[r].zt; st[b].interp = true; }
  }
  return { idx, S, O, st, step };
}

/* Rasante por vértices (PVI): cota a una distancia y pendientes por tramo */
export function rasanteAt(pvi, s) {
  if (!pvi || pvi.length < 2) return NaN;
  if (s <= pvi[0].s) return pvi[0].z; if (s >= pvi[pvi.length - 1].s) return pvi[pvi.length - 1].z;
  for (let k = 0; k < pvi.length - 1; k++) if (s >= pvi[k].s && s <= pvi[k + 1].s) return pvi[k].z + (pvi[k + 1].z - pvi[k].z) * (s - pvi[k].s) / ((pvi[k + 1].s - pvi[k].s) || 1);
  return NaN;
}
export function slopes(pvi) { const out = []; for (let k = 0; k < (pvi ? pvi.length - 1 : 0); k++) out.push({ s0: pvi[k].s, s1: pvi[k + 1].s, i: 100 * (pvi[k + 1].z - pvi[k].z) / ((pvi[k + 1].s - pvi[k].s) || 1) }); return out; }
/* Áreas de corte y relleno entre terreno y rasante a lo largo del eje (m² en el perfil) */
export function cutFill(st, pvi) {
  let cut = 0, fill = 0;
  for (let k = 0; k < st.length - 1; k++) { const a = st[k], b = st[k + 1]; const da = a.zt - rasanteAt(pvi, a.s), db = b.zt - rasanteAt(pvi, b.s); if (!isFinite(da) || !isFinite(db)) continue; const l = b.s - a.s;
    if (da >= 0 && db >= 0) cut += (da + db) / 2 * l; else if (da <= 0 && db <= 0) fill -= (da + db) / 2 * l; else { const t = da / (da - db); if (da > 0) { cut += da * t * l / 2; fill -= db * (1 - t) * l / 2; } else { fill -= da * t * l / 2; cut += db * (1 - t) * l / 2; } } }
  return { cut, fill };
}

/* Perfiles transversales: secciones perpendiculares al eje cada "interval" m */
export function crossSections(D, cls, al, opt) {
  const half = opt.half, thick = Math.max(0.2, opt.thick || 1), isG = new Uint8Array(256); (opt.ground || [2, 40]).forEach(c => isG[c] = 1);
  const secs = []; for (let s = 0; s <= al.L + 1e-6; s += opt.interval) { const p = al.at(s); secs.push({ s, x: p.x, y: p.y, nx: -p.uy, ny: p.ux, ux: p.ux, uy: p.uy, idx: [], O: [] }); }
  if (!secs.length) return [];
  const R = half + thick; let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity; secs.forEach(c => { x0 = Math.min(x0, c.x); x1 = Math.max(x1, c.x); y0 = Math.min(y0, c.y); y1 = Math.max(y1, c.y); });
  // índice espacial simple por celdas para no recorrer toda la nube por sección
  const cs = Math.max(2, R), W = Math.floor((x1 - x0 + 2 * R) / cs) + 1, H = Math.floor((y1 - y0 + 2 * R) / cs) + 1, grid = new Map();
  secs.forEach((c, k) => { const gx = Math.floor((c.x - x0 + R) / cs), gy = Math.floor((c.y - y0 + R) / cs); for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const key = (gx + dx) + W * (gy + dy); (grid.get(key) || grid.set(key, []).get(key)).push(k); } });
  for (let i = 0; i < D.n; i++) {
    const x = D.X[i], y = D.Y[i]; if (x < x0 - R || x > x1 + R || y < y0 - R || y > y1 + R) continue;
    const g = grid.get(Math.floor((x - x0 + R) / cs) + W * Math.floor((y - y0 + R) / cs)); if (!g) continue;
    for (const k of g) { const c = secs[k], dx = x - c.x, dy = y - c.y, along = dx * c.ux + dy * c.uy; if (Math.abs(along) > thick / 2) continue; const o = dx * c.nx + dy * c.ny; if (Math.abs(o) > half) continue; c.idx.push(i); c.O.push(o); }
  }
  const nb = Math.max(4, Math.round(2 * half / (opt.step || 1)));
  for (const c of secs) {
    const bins = Array.from({ length: nb + 1 }, () => []);
    c.idx.forEach((i, k) => { if (isG[cls[i]]) bins[Math.round((c.O[k] + half) / (2 * half) * nb)].push(D.Z[i]); });
    c.line = bins.map((a, b) => { a.sort((p, q) => p - q); return { o: -half + b * 2 * half / nb, z: a.length ? a[a.length >> 1] : NaN }; });
    const zc = c.line.filter(q => isFinite(q.z)).sort((a, b) => Math.abs(a.o) - Math.abs(b.o))[0]; c.zEje = zc ? zc.z : NaN;
  }
  return secs;
}
