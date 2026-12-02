/* GeoIAN · Clasificador LiDAR — red eléctrica (estilo LiPowerline / LiDAR360)
   Autor: Ian Arias Carrasco (GeoIAN) · Licencia MIT
   1) Torres (15): celdas con gran extensión vertical y ocupación continua en altura, agrupadas en huellas compactas
   2) Vanos: pares de torres vecinas; candidatos a cable = puntos altos y lineales (PCA) dentro del corredor
   3) Conductores (14): RANSAC de una parábola z(t) en el plano vertical del vano + desplazamiento lateral lineal,
      un modelo por fase / cable de guardia (Awrangjeb, 2019; Melzer y Briese, 2004; Gaha et al., 2026)
   4) Sin torres detectadas: RANSAC de rectas en planta sobre los candidatos (líneas de distribución)
   5) Distancias de seguridad: distancia 3D mínima de vegetación, edificios y suelo a cada conductor
   Funciona en el Web Worker y en Node. Algoritmo didáctico: valida en terreno y con el software de diseño (PLS-CADD). */
(function (root) {
  'use strict';
  const A = root.GeoAnalysis || (typeof require !== 'undefined' ? require('./analysis.js') : null);
  const nf = v => Math.round(v).toLocaleString('es-CL');
  const DEF = { pTorreH: 15, pCelda: 2.5, pHuella: 16, pCableH: 4, pLinR: 1.5, pLin: 0.7, pCorr: 14, pTolZ: 0.35, pTolO: 0.45, pMinPts: 25, pVanMax: 650, pDist1: 3, pDist2: 6, guard: 13 };

  function rng(seed) { let s = seed >>> 0; return () => { s = (s + 0x6D2B79F5) >>> 0; let t = s; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; }; }

  /* Ajuste por mínimos cuadrados de z = a t² + b t + c */
  function fitParab(T, Zs) {
    let s0 = 0, s1 = 0, s2 = 0, s3 = 0, s4 = 0, z0 = 0, z1 = 0, z2 = 0; const n = T.length;
    for (let k = 0; k < n; k++) { const t = T[k], t2 = t * t, z = Zs[k]; s0++; s1 += t; s2 += t2; s3 += t2 * t; s4 += t2 * t2; z0 += z; z1 += z * t; z2 += z * t2; }
    const M = [[s4, s3, s2, z2], [s3, s2, s1, z1], [s2, s1, s0, z0]];
    for (let i = 0; i < 3; i++) { let p = i; for (let r = i + 1; r < 3; r++) if (Math.abs(M[r][i]) > Math.abs(M[p][i])) p = r; [M[i], M[p]] = [M[p], M[i]]; if (Math.abs(M[i][i]) < 1e-12) return null; for (let r = 0; r < 3; r++) if (r !== i) { const f = M[r][i] / M[i][i]; for (let c = i; c < 4; c++) M[r][c] -= f * M[i][c]; } }
    return [M[0][3] / M[0][0], M[1][3] / M[1][1], M[2][3] / M[2][2]];
  }
  function fitLine(T, O) { let st = 0, so = 0, stt = 0, sto = 0; const n = T.length; for (let k = 0; k < n; k++) { st += T[k]; so += O[k]; stt += T[k] * T[k]; sto += T[k] * O[k]; } const d = n * stt - st * st; if (Math.abs(d) < 1e-9) return [0, so / n]; const m = (n * sto - st * so) / d; return [m, (so - m * st) / n]; }

  /* ---------- clasificación completa de la red ---------- */
  function extract(X, Y, Z, cls, hag, prm, prog) {
    const p = Object.assign({}, DEF, prm || {}); prog = prog || function () {};
    const n = X.length, log = [], out = Uint8Array.from(cls);
    const isG = c => c === 2 || c === 40 || c === 41 || c === 9;
    // limpiar etiquetas previas de red para que el proceso sea repetible
    for (let i = 0; i < n; i++) if (out[i] === 14 || out[i] === 15 || out[i] === p.guard) out[i] = hag[i] < 0.3 ? 2 : hag[i] < 1 ? 3 : hag[i] < 3 ? 4 : 5;
    const b = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
    for (let i = 0; i < n; i++) { if (X[i] < b[0]) b[0] = X[i]; if (X[i] > b[3]) b[3] = X[i]; if (Y[i] < b[1]) b[1] = Y[i]; if (Y[i] > b[4]) b[4] = Y[i]; }
    // ---- 1) torres
    prog('Red eléctrica: torres…');
    const cs = p.pCelda, W = Math.floor((b[3] - b[0]) / cs) + 1, H = Math.floor((b[4] - b[1]) / cs) + 1, NB = 64;
    const hmax = new Float32Array(W * H), occ = new Uint8Array(W * H * NB), cell = new Int32Array(n).fill(-1);
    for (let i = 0; i < n; i++) {
      const c = out[i]; if (isG(c) || c === 7 || c === 18 || hag[i] < 1) continue;
      const k = Math.min(W - 1, Math.floor((X[i] - b[0]) / cs)) + W * Math.min(H - 1, Math.floor((Y[i] - b[1]) / cs)); cell[i] = k;
      if (hag[i] > hmax[k]) hmax[k] = hag[i]; const hb = Math.min(NB - 1, Math.floor(hag[i] / 1.0)); occ[k * NB + hb] = 1;
    }
    const tcell = new Uint8Array(W * H);
    for (let k = 0; k < W * H; k++) {
      if (hmax[k] < p.pTorreH) continue; let o = 0; const top = Math.min(NB - 1, Math.floor(hmax[k]));
      for (let h = 2; h <= top; h++) o += occ[k * NB + h];
      // ocupación continua en altura y, sobre todo, en el tercio inferior (patas): un árbol sólo tiene copa
      let lo = 0; const lt = Math.max(3, Math.floor(top * 0.4)); for (let h = 2; h <= lt; h++) lo += occ[k * NB + h];
      if (o / Math.max(1, top - 1) >= 0.45 && lo / Math.max(1, lt - 1) >= 0.5) tcell[k] = 1;
    }
    // componentes conexas de celdas de torre
    const lab = new Int32Array(W * H).fill(-1), towers = [];
    for (let k = 0; k < W * H; k++) {
      if (!tcell[k] || lab[k] >= 0) continue; const st = [k], list = []; lab[k] = towers.length;
      while (st.length) { const q = st.pop(); list.push(q); const x = q % W, y = (q / W) | 0; for (let dy = -2; dy <= 2; dy++) for (let dx = -2; dx <= 2; dx++) { const xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= W || yy >= H) continue; const r = xx + W * yy; if (tcell[r] && lab[r] < 0) { lab[r] = lab[k]; st.push(r); } } }
      let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity; for (const q of list) { const x = q % W, y = (q / W) | 0; x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
      const ext = Math.max(x1 - x0 + 1, y1 - y0 + 1) * cs;
      towers.push({ cells: list, ok: ext <= p.pHuella, ext });
    }
        const T = towers.filter(t => t.ok); const tid = new Int32Array(W * H).fill(-1); T.forEach((t, j) => { t.id = j + 1; t.cells.forEach(q => tid[q] = j); });
    // puntos de torre (dilatar 1 celda para tomar las crucetas)
    for (const t of T) Object.assign(t, { n: 0, sx: 0, sy: 0, zb: Infinity, zt: -Infinity });
    for (let i = 0; i < n; i++) {
      const k = cell[i]; if (k < 0) continue; let j = tid[k];
      if (j < 0) { const x = k % W, y = (k / W) | 0; for (let dy = -1; dy <= 1 && j < 0; dy++) for (let dx = -1; dx <= 1; dx++) { const xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= W || yy >= H) continue; const q = tid[xx + W * yy]; if (q >= 0) { j = q; break; } } if (j < 0) continue; }
      const t = T[j]; out[i] = 15; t.n++; t.sx += X[i]; t.sy += Y[i]; const zg = Z[i] - hag[i]; if (zg < t.zb) t.zb = zg; if (Z[i] > t.zt) t.zt = Z[i];
    }
    let towersOut = T.filter(t => t.n >= 10).map((t, j) => ({ id: j + 1, x: t.sx / t.n, y: t.sy / t.n, zb: t.zb, zt: t.zt, h: t.zt - t.zb, n: t.n }));
    // fusionar trozos de una misma torre (celdas separadas por huecos de la celosía)
    for (let a = 0; a < towersOut.length; a++) for (let c = towersOut.length - 1; c > a; c--) { const u = towersOut[a], v = towersOut[c]; if (Math.hypot(u.x - v.x, u.y - v.y) < p.pHuella * 0.6) { const N = u.n + v.n; u.x = (u.x * u.n + v.x * v.n) / N; u.y = (u.y * u.n + v.y * v.n) / N; u.zb = Math.min(u.zb, v.zb); u.zt = Math.max(u.zt, v.zt); u.h = u.zt - u.zb; u.n = N; towersOut.splice(c, 1); } }
    towersOut.forEach((t, j) => t.id = j + 1);
    log.push('Torres (15): ' + towersOut.length + ' detectadas (altura ≥ ' + p.pTorreH + ' m, huella ≤ ' + p.pHuella + ' m)');
    // ---- 2) candidatos a cable: altos y lineales
    prog('Red eléctrica: candidatos lineales…');
    const cand = []; for (let i = 0; i < n; i++) { const c = out[i]; if (isG(c) || c === 7 || c === 18 || hag[i] < p.pCableH) continue; cand.push(i); } // incluye 6: cables paralelos pueden parecer un plano
    const isCand = new Uint8Array(n), lin = new Float32Array(n);
    if (cand.length) {
      const V = A.voxelize(X, Y, Z, cand, p.pLinR), nb = new Int32Array(48), R2 = p.pLinR * p.pLinR;
      for (let k = 0; k < cand.length; k++) {
        const i = cand[k]; let c = 0; const xi = X[i], yi = Y[i], zi = Z[i];
        const [ix, iy, iz] = V.coords(V.cellOf[k]);
        for (let dz = -1; dz <= 1; dz++) for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const q = V.find(ix + dx, iy + dy, iz + dz); if (q < 0) continue; for (let t = V.start[q], e = V.start[q + 1]; t < e && c < 48; t++) { const j = V.items[t]; if ((X[j] - xi) ** 2 + (Y[j] - yi) ** 2 + (Z[j] - zi) ** 2 <= R2) nb[c++] = j; } }
        if (c < 3) { lin[i] = c >= 2 ? 1 : 0; isCand[i] = c >= 2 ? 1 : 0; continue; }
        let mx = 0, my = 0, mz = 0; for (let t = 0; t < c; t++) { const j = nb[t]; mx += X[j]; my += Y[j]; mz += Z[j]; } mx /= c; my /= c; mz /= c;
        let a = 0, bb = 0, cc = 0, d = 0, e = 0, f = 0; for (let t = 0; t < c; t++) { const j = nb[t], u = X[j] - mx, v = Y[j] - my, w = Z[j] - mz; a += u * u; bb += u * v; cc += u * w; d += v * v; e += v * w; f += w * w; }
        const ev = A.eig3(a / c, bb / c, cc / c, d / c, e / c, f / c), l1 = Math.max(ev[0].l, 1e-12), L = (l1 - Math.max(ev[1].l, 0)) / l1;
        lin[i] = L; if (L >= p.pLin && Math.abs(ev[0].v[2]) < 0.5) isCand[i] = 1; // lineal y casi horizontal
      }
    }
    let nCand = 0; for (const i of cand) if (isCand[i]) nCand++;
    // la ocupación vertical de la torre no debe tener huecos > 3 m (un árbol con un cable encima sí los tiene)
    { const occT = towersOut.map(() => new Uint8Array(NB));
      for (let i = 0; i < n; i++) { if (out[i] !== 15 || isCand[i]) continue; /* sin los cables que pasan por la celda */ for (let j = 0; j < towersOut.length; j++) { const t = towersOut[j]; if (Math.hypot(X[i] - t.x, Y[i] - t.y) < p.pHuella * 0.6) { occT[j][Math.min(NB - 1, Math.floor(Z[i] - t.zb))] = 1; break; } } }
      towersOut.forEach((t, j) => { let gap = 0, g = 0; const top = Math.min(NB - 1, Math.floor(t.h)); for (let h = 2; h <= top; h++) { if (occT[j][h]) g = 0; else if (++g > gap) gap = g; } t.gap = gap; }); }
    // verificación topológica: una torre debe tener cables llegando a su parte alta; si no, se devuelve a vegetación
    // (un árbol bajo el vano tiene cables pasando POR ENCIMA de su copa; una torre los sostiene bajo su cima)
    for (const t of towersOut) { let c = 0, over = 0; for (const i of cand) { if (!isCand[i]) continue; const d = Math.hypot(X[i] - t.x, Y[i] - t.y); if (d < p.pCorr * 1.5 && Z[i] > t.zb + t.h * 0.45 && Z[i] <= t.zt + 1.5) c++; if (d < 5 && Z[i] > t.zt + 2) over++; } t.cables = over >= 5 || t.gap > 3 ? 0 : c; }
    const fake = towersOut.filter(t => t.cables < 30);
    if (fake.length) { const fx = new Set(fake.map(t => t.id)); for (let i = 0; i < n; i++) if (out[i] === 15) { let best = null, bd = Infinity; for (const t of towersOut) { const d = (X[i] - t.x) ** 2 + (Y[i] - t.y) ** 2; if (d < bd) { bd = d; best = t; } } if (best && fx.has(best.id)) out[i] = hag[i] < 1 ? 3 : hag[i] < 3 ? 4 : 5; } }
    towersOut.splice(0, towersOut.length, ...towersOut.filter(t => t.cables >= 30)); towersOut.forEach((t, j) => t.id = j + 1);
    log[log.length - 1] = 'Torres (15): ' + towersOut.length + ' verificadas con cables llegando a su parte alta' + (fake.length ? ' (' + fake.length + ' descartadas: árboles u otras estructuras)' : '');
    log.push('Candidatos a cable: ' + nf(nCand) + ' pts (HAG ≥ ' + p.pCableH + ' m, linealidad ≥ ' + p.pLin + ')');
    // ---- 3) vanos entre torres vecinas (árbol de expansión mínima con largo máximo)
    const spans = [];
    if (towersOut.length >= 2) {
      const m = towersOut.length, inT = new Uint8Array(m), best = new Float64Array(m).fill(Infinity), par = new Int32Array(m).fill(-1); best[0] = 0;
      for (let it = 0; it < m; it++) { let u = -1; for (let k = 0; k < m; k++) if (!inT[k] && (u < 0 || best[k] < best[u])) u = k; inT[u] = 1; if (par[u] >= 0 && best[u] <= p.pVanMax) spans.push([par[u], u]);
        for (let k = 0; k < m; k++) if (!inT[k]) { const d = Math.hypot(towersOut[k].x - towersOut[u].x, towersOut[k].y - towersOut[u].y); if (d < best[k]) { best[k] = d; par[k] = u; } } }
    }
    const R = rng(42), wires = [];
    function ransacSpan(pts, Tt, Oo, Zz, L, spanId, ax, ay, ux, uy) {
      const alive = new Uint8Array(pts.length).fill(1); let left = pts.length, guard = 0;
      while (left >= p.pMinPts && guard++ < 14) {
        const idx = []; for (let k = 0; k < pts.length; k++) if (alive[k]) idx.push(k);
        let bestIn = null, bestN = 0;
        for (let it = 0; it < 250; it++) {
          const s = [idx[(R() * idx.length) | 0], idx[(R() * idx.length) | 0], idx[(R() * idx.length) | 0]];
          if (Math.abs(Oo[s[0]] - Oo[s[1]]) > p.pTolO * 2 || Math.abs(Oo[s[0]] - Oo[s[2]]) > p.pTolO * 2) continue;
          const tt = s.map(k => Tt[k]); if (Math.min(Math.abs(tt[0] - tt[1]), Math.abs(tt[0] - tt[2]), Math.abs(tt[1] - tt[2])) < L * 0.08) continue;
          const f = fitParab(tt, s.map(k => Zz[k])); if (!f || f[0] < -1e-4) continue; // los cables cuelgan (a ≥ 0)
          const o0 = (Oo[s[0]] + Oo[s[1]] + Oo[s[2]]) / 3; let cnt = 0;
          for (const k of idx) { const t = Tt[k]; if (Math.abs(Zz[k] - (f[0] * t * t + f[1] * t + f[2])) <= p.pTolZ && Math.abs(Oo[k] - o0) <= p.pTolO) cnt++; }
          if (cnt > bestN) { bestN = cnt; bestIn = { f, o0 }; }
        }
        if (!bestIn || bestN < p.pMinPts) break;
        // refinar: mínimos cuadrados sobre los inliers y desplazamiento lateral lineal
        let inl = idx.filter(k => { const t = Tt[k]; return Math.abs(Zz[k] - (bestIn.f[0] * t * t + bestIn.f[1] * t + bestIn.f[2])) <= p.pTolZ && Math.abs(Oo[k] - bestIn.o0) <= p.pTolO; });
        let f = fitParab(inl.map(k => Tt[k]), inl.map(k => Zz[k])) || bestIn.f, ol = fitLine(inl.map(k => Tt[k]), inl.map(k => Oo[k]));
        inl = idx.filter(k => { const t = Tt[k]; return Math.abs(Zz[k] - (f[0] * t * t + f[1] * t + f[2])) <= p.pTolZ * 1.2 && Math.abs(Oo[k] - (ol[0] * t + ol[1])) <= p.pTolO; });
        f = fitParab(inl.map(k => Tt[k]), inl.map(k => Zz[k])) || f; ol = fitLine(inl.map(k => Tt[k]), inl.map(k => Oo[k]));
        let t0 = Infinity, t1 = -Infinity, rss = 0; for (const k of inl) { alive[k] = 0; left--; t0 = Math.min(t0, Tt[k]); t1 = Math.max(t1, Tt[k]); rss += (Zz[k] - (f[0] * Tt[k] ** 2 + f[1] * Tt[k] + f[2])) ** 2; }
        if (t1 - t0 < Math.min(L * 0.25, 30)) continue; // trozos cortos: no es un conductor
        const ta = Math.max(0, Math.min(t0, 0)), tb = L; // el conductor se extiende de torre a torre
        const tv = Math.max(ta, Math.min(tb, -f[1] / (2 * f[0] || 1e-9))), zmin = f[0] * tv * tv + f[1] * tv + f[2];
        const za = f[2], zb = f[0] * tb * tb + f[1] * tb + f[2], chord = za + (zb - za) * (tv / (tb || 1));
        wires.push({ span: spanId, f, ol, ax, ay, ux, uy, t0: ta, t1: tb, cover: (t1 - t0) / L, n: inl.length, members: inl.map(k => pts[k]), rms: Math.sqrt(rss / inl.length), zmin, tv, sag: chord - zmin });
      }
    }
    prog('Red eléctrica: conductores por vano (RANSAC)…');
    for (let s = 0; s < spans.length; s++) {
      const A0 = towersOut[spans[s][0]], B0 = towersOut[spans[s][1]], L = Math.hypot(B0.x - A0.x, B0.y - A0.y), ux = (B0.x - A0.x) / L, uy = (B0.y - A0.y) / L;
      const pts = [], Tt = [], Oo = [], Zz = [];
      for (let i = 0; i < n; i++) { if (!isCand[i] || out[i] === 15) continue; const dx = X[i] - A0.x, dy = Y[i] - A0.y, t = dx * ux + dy * uy; if (t < -2 || t > L + 2) continue; const o = -dx * uy + dy * ux; if (Math.abs(o) > p.pCorr) continue; pts.push(i); Tt.push(t); Oo.push(o); Zz.push(Z[i]); }
      if (pts.length >= p.pMinPts) ransacSpan(pts, Tt, Oo, Zz, L, s + 1, A0.x, A0.y, ux, uy);
    }
    // ---- 4) líneas sin torres: RANSAC de rectas en planta
    const used = new Uint8Array(n); wires.forEach(w => w.members.forEach(i => used[i] = 1));
    const rest = []; for (let i = 0; i < n; i++) if (isCand[i] && !used[i] && out[i] !== 15) rest.push(i);
    let free = 0;
    if (rest.length >= p.pMinPts * 2) {
      prog('Red eléctrica: líneas sin torres…');
      const alive = new Uint8Array(rest.length).fill(1);
      for (let g = 0; g < 20; g++) {
        const idx = []; for (let k = 0; k < rest.length; k++) if (alive[k]) idx.push(k); if (idx.length < p.pMinPts * 2) break;
        let best = null, bn = 0;
        for (let it = 0; it < 300; it++) { const a = rest[idx[(R() * idx.length) | 0]], c = rest[idx[(R() * idx.length) | 0]]; const L = Math.hypot(X[c] - X[a], Y[c] - Y[a]); if (L < 10) continue; const ux = (X[c] - X[a]) / L, uy = (Y[c] - Y[a]) / L; let cnt = 0; for (const k of idx) { const i = rest[k]; if (Math.abs(-(X[i] - X[a]) * uy + (Y[i] - Y[a]) * ux) <= 0.6) cnt++; } if (cnt > bn) { bn = cnt; best = { a, ux, uy }; } }
        if (!best || bn < p.pMinPts * 2) break;
        const ids = idx.filter(k => { const i = rest[k]; return Math.abs(-(X[i] - X[best.a]) * best.uy + (Y[i] - Y[best.a]) * best.ux) <= 0.6; });
        let t0 = Infinity, t1 = -Infinity; const pts = [], Tt = [], Oo = [], Zz = [];
        for (const k of ids) { alive[k] = 0; const i = rest[k], t = (X[i] - X[best.a]) * best.ux + (Y[i] - Y[best.a]) * best.uy; t0 = Math.min(t0, t); t1 = Math.max(t1, t); }
        for (const k of ids) { const i = rest[k], t = (X[i] - X[best.a]) * best.ux + (Y[i] - Y[best.a]) * best.uy - t0; pts.push(i); Tt.push(t); Oo.push(-(X[i] - X[best.a]) * best.uy + (Y[i] - Y[best.a]) * best.ux); Zz.push(Z[i]); }
        const before = wires.length; ransacSpan(pts, Tt, Oo, Zz, t1 - t0, 0, X[best.a] + best.ux * t0, Y[best.a] + best.uy * t0, best.ux, best.uy); free += wires.length - before;
      }
    }
    // ---- 5) etiquetar: miembros + puntos a menos de la tolerancia del modelo (cerca de las torres)
    wires.forEach((w, k) => { w.id = k + 1; w.guard = false; });
    // cable de guardia: el más alto de cada vano
    const bySpan = {}; wires.forEach(w => { if (w.span) (bySpan[w.span] = bySpan[w.span] || []).push(w); });
    Object.values(bySpan).forEach(ws => { if (ws.length >= 3) { const top = ws.reduce((a, w) => (w.zmin > a.zmin ? w : a)); const second = ws.filter(w => w !== top).reduce((a, w) => Math.max(a, w.zmin), -Infinity); if (top.zmin - second > 1.5) top.guard = true; } });
    const wid = new Int32Array(n);
    for (const w of wires) {
      const cls14 = w.guard && p.guard ? p.guard : 14;
      for (const i of w.members) { out[i] = cls14; wid[i] = w.id; }
      // completar con todo punto no suelo cercano al modelo (incluye extremos junto a las torres)
      for (let i = 0; i < n; i++) {
        if (wid[i] || out[i] === 15 || isG(out[i]) || hag[i] < 2) continue; const dx = X[i] - w.ax, dy = Y[i] - w.ay, t = dx * w.ux + dy * w.uy; if (t < w.t0 - 1 || t > w.t1 + 1) continue;
        const o = -dx * w.uy + dy * w.ux; if (Math.abs(o - (w.ol[0] * t + w.ol[1])) > p.pTolO) continue; if (Math.abs(Z[i] - (w.f[0] * t * t + w.f[1] * t + w.f[2])) > p.pTolZ) continue;
        out[i] = cls14; wid[i] = w.id; w.n++;
      }
    }
    const nC = wires.filter(w => !w.guard).length, nG = wires.length - nC;
    log.push('Conductores (14): ' + nC + ' · cables de guardia (' + p.guard + '): ' + nG + ' en ' + spans.length + ' vanos' + (free ? ' · ' + free + ' líneas sin torres' : '') + ' (RANSAC de parábola, tolerancia ' + p.pTolZ + ' m)');
    // ---- 6) distancias de seguridad
    prog('Red eléctrica: distancias de seguridad…');
    const cl = clearance(X, Y, Z, out, hag, wires, p);
    log.push('Distancias: ' + nf(cl.n1) + ' pts a menos de ' + p.pDist1 + ' m (crítico) · ' + nf(cl.n2) + ' a menos de ' + p.pDist2 + ' m (alerta) · ' + cl.zones.length + ' zonas');
    const wiresOut = wires.map(w => ({ id: w.id, span: w.span, guard: w.guard, a: w.f[0], b: w.f[1], c: w.f[2], m: w.ol[0], o: w.ol[1], ax: w.ax, ay: w.ay, ux: w.ux, uy: w.uy, t0: w.t0, t1: w.t1, n: w.n, rms: w.rms, sag: w.sag, zmin: w.zmin, cover: w.cover, minDist: cl.perWire[w.id] ?? null, minGround: cl.ground[w.id] ?? null, line: wireLine(w) }));
    return { cls: out, wid, dist: cl.dist, towers: towersOut, wires: wiresOut, zones: cl.zones, log };
  }

  // punto 3D de un conductor en el parámetro t
  const wpt = (w, t) => { const o = (w.ol ? w.ol[0] : w.m) * t + (w.ol ? w.ol[1] : w.o), f = w.f || [w.a, w.b, w.c]; return [w.ax + w.ux * t - w.uy * o, w.ay + w.uy * t + w.ux * o, f[0] * t * t + f[1] * t + f[2]]; };

  function clearance(X, Y, Z, cls, hag, wires, p) {
    const n = X.length, dist = new Float32Array(n).fill(NaN), perWire = {}, ground = {};
    let n1 = 0, n2 = 0; const hits = [];
    for (const w of wires) {
      const step = 0.5, samp = []; for (let t = w.t0; t <= w.t1; t += step) samp.push(wpt(w, t));
      let gmin = Infinity;
      // índice de muestras por celdas
      const cs = Math.max(2, p.pDist2), grid = new Map(); samp.forEach((q, k) => { const key = Math.floor(q[0] / cs) + ',' + Math.floor(q[1] / cs); (grid.get(key) || grid.set(key, []).get(key)).push(k); });
      for (let i = 0; i < n; i++) {
        const c = cls[i]; if (c === 14 || c === 15 || c === 13 || c === 7 || c === 18) continue;
        const gx = Math.floor(X[i] / cs), gy = Math.floor(Y[i] / cs); let dmin = Infinity;
        for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const lst = grid.get((gx + dx) + ',' + (gy + dy)); if (!lst) continue; for (const k of lst) { const q = samp[k], d = (q[0] - X[i]) ** 2 + (q[1] - Y[i]) ** 2 + (q[2] - Z[i]) ** 2; if (d < dmin) dmin = d; } }
        if (!isFinite(dmin)) continue; dmin = Math.sqrt(dmin);
        if (c === 2 || c === 40) { if (dmin < gmin) gmin = dmin; continue; }
        if (!(dist[i] <= dmin)) dist[i] = dmin;
        if (dmin < (perWire[w.id] ?? Infinity)) perWire[w.id] = dmin;
      }
      ground[w.id] = isFinite(gmin) ? gmin : null;
    }
    for (let i = 0; i < n; i++) { const d = dist[i]; if (!(d < p.pDist2)) continue; if (d < p.pDist1) n1++; else n2++; hits.push(i); }
    // zonas: agrupar puntos en alerta por celdas de 3 m
    const zmap = new Map();
    for (const i of hits) { const key = Math.floor(X[i] / 3) + ',' + Math.floor(Y[i] / 3); let z = zmap.get(key); if (!z) { z = { n: 0, x: 0, y: 0, z: 0, d: Infinity, cls: {} }; zmap.set(key, z); } z.n++; z.x += X[i]; z.y += Y[i]; z.z = Math.max(z.z, Z[i]); if (dist[i] < z.d) z.d = dist[i]; z.cls[cls[i]] = (z.cls[cls[i]] || 0) + 1; }
    // fusionar celdas vecinas
    const keys = [...zmap.keys()], seen = new Set(), zones = [];
    for (const k0 of keys) {
      if (seen.has(k0)) continue; const st = [k0]; seen.add(k0); const Zn = { n: 0, x: 0, y: 0, z: -Infinity, d: Infinity, cls: {} };
      while (st.length) { const k = st.pop(), z = zmap.get(k); Zn.n += z.n; Zn.x += z.x; Zn.y += z.y; Zn.z = Math.max(Zn.z, z.z); Zn.d = Math.min(Zn.d, z.d); for (const c in z.cls) Zn.cls[c] = (Zn.cls[c] || 0) + z.cls[c]; const [a, b] = k.split(',').map(Number); for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const q = (a + dx) + ',' + (b + dy); if (zmap.has(q) && !seen.has(q)) { seen.add(q); st.push(q); } } }
      const main = Object.entries(Zn.cls).sort((u, v) => v[1] - u[1])[0][0];
      zones.push({ id: zones.length + 1, x: Zn.x / Zn.n, y: Zn.y / Zn.n, z: Zn.z, dmin: Zn.d, n: Zn.n, cls: +main, nivel: Zn.d < p.pDist1 ? 'Crítico' : 'Alerta' });
    }
    zones.sort((a, b) => a.dmin - b.dmin); zones.forEach((z, k) => z.id = k + 1);
    return { dist, perWire, ground, n1, n2, zones };
  }

  /* Polilínea 3D muestreada de un conductor (para vectores, 3D y DXF) */
  function wireLine(w, step) { const pts = []; const st = step || Math.max(1, (w.t1 - w.t0) / 60); for (let t = w.t0; t < w.t1 + st * 0.5; t += st) { const q = wpt(w, Math.min(t, w.t1)); pts.push(q.map(v => Math.round(v * 1000) / 1000)); } return pts; }

  /* ---------- demo: línea de transmisión de 220 kV sintética con verdad de terreno ---------- */
  function demo() {
    const R = rng(23), E0 = 300000, N0 = 6290000, X = [], Y = [], Z = [], C = [];
    const push = (x, y, z, c) => { X.push(E0 + x); Y.push(N0 + y); Z.push(z); C.push(c); };
    const zg = (x, y) => 640 + 0.025 * x + 6 * Math.sin(x / 140) + 3 * Math.cos(y / 60);
    const Lx = 780, Ly = 180, yc = 90;
    for (let k = 0; k < 160000; k++) { const x = R() * Lx, y = R() * Ly; push(x, y, zg(x, y) + (R() - 0.5) * 0.08, 2); }
    // torres de celosía cada ~250 m (con un leve quiebre de alineación)
    const TW = [[30, yc], [270, yc + 4], [520, yc - 3], [750, yc + 2]], TH = 34;
    const arms = [[24, 7], [28, 6], [32, 5]]; // altura de cruceta, semiancho
    for (const [tx, ty] of TW) {
      const z0 = zg(tx, ty);
      for (let k = 0; k < 2400; k++) { const h = R() * TH, w = 3.2 * (1 - h / TH) + 0.6, leg = (k % 4); const sx = leg < 2 ? -1 : 1, sy = leg % 2 ? -1 : 1, f = R(); // patas y diagonales
        const onLeg = R() < 0.6; const x = onLeg ? tx + sx * w : tx + sx * w * (2 * f - 1), y = onLeg ? ty + sy * w : ty + sy * w; push(x + (R() - 0.5) * 0.1, y + (R() - 0.5) * 0.1, z0 + h, 15); }
      for (const [ah, aw] of arms) for (let k = 0; k < 260; k++) { const s = (2 * R() - 1) * aw; push(tx + (R() - 0.5) * 0.8, ty + s, z0 + ah + (R() - 0.5) * 0.4, 15); }
    }
    // conductores: 2 circuitos de 3 fases (izquierda/derecha) + cable de guardia en la cima
    const phases = []; for (const [ah, aw] of arms) for (const sd of [-1, 1]) phases.push({ h: ah - 1.6, o: sd * aw, g: false }); phases.push({ h: TH + 0.5, o: 0, g: true });
    for (let s = 0; s < TW.length - 1; s++) {
      const [ax, ay] = TW[s], [bx, by] = TW[s + 1], L = Math.hypot(bx - ax, by - ay), ux = (bx - ax) / L, uy = (by - ay) / L, za = zg(ax, ay), zb = zg(bx, by);
      for (const ph of phases) {
        const sag = ph.g ? 6 : 8.5;
        for (let t = 1.5; t < L - 1.5; t += 0.55 + R() * 0.25) { if (R() < 0.12) continue; const zc = za + ph.h + (zb - za) * t / L - 4 * sag * (t / L) * (1 - t / L); push(ax + ux * t - uy * ph.o + (R() - 0.5) * 0.05, ay + uy * t + ux * ph.o + (R() - 0.5) * 0.05, zc + (R() - 0.5) * 0.06, ph.g ? 13 : 14); }
      }
    }
    // vegetación: bosque disperso + árboles altos bajo el vano 2 (invasión de la franja)
    const tree = (x, y, h) => { const z0 = zg(x, y), cr = 1.2 + h * 0.16; for (let k = 0; k < 90 + h * 8; k++) { const u = R() * 6.283, r = cr * Math.sqrt(R()), zz = h * (0.35 + 0.65 * R()); push(x + Math.cos(u) * r * (1.1 - zz / h * 0.6), y + Math.sin(u) * r * (1.1 - zz / h * 0.6), z0 + zz, zz < 1 ? 3 : zz < 3 ? 4 : 5); } };
    for (let k = 0; k < 230; k++) { const x = R() * Lx, y = R() * Ly; if (Math.abs(y - yc) < 22 && R() < 0.85) continue; tree(x, y, 5 + R() * 13); }
    for (const [x, h] of [[360, 19], [372, 21], [395, 20.5], [610, 16], [150, 12]]) tree(x, yc + (R() - 0.5) * 10, h);
    // casas y un galpón
    for (const [bx, by, bw, bh, hh] of [[90, 20, 12, 9, 4], [600, 150, 25, 14, 7], [430, 30, 10, 10, 3.5]]) for (let k = 0; k < 1500; k++) push(bx + R() * bw, by + R() * bh, zg(bx, by) + hh + (R() - 0.5) * 0.05, 6);
    for (let k = 0; k < 120; k++) push(R() * Lx, R() * Ly, 700 + R() * 60, 7);
    return { nombre: 'Línea de transmisión 2×220 kV (sintética)', epsg: 5361, X: Float64Array.from(X), Y: Float64Array.from(Y), Z: Float64Array.from(Z), C: Uint8Array.from(C) };
  }

  const api = { extract, clearance, wireLine, wpt, fitParab, demo, DEF };
  if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.GeoPowerline = api;
})(typeof self !== 'undefined' ? self : this);
