/* GeoIAN · Clasificador LiDAR — módulos de análisis
   Autor: Ian Arias Carrasco (GeoIAN) · Licencia MIT
   - Batimetría (LiDAR topobatimétrico): superficie de agua, fondo, objetos sumergidos (ASPRS 40/41/43)
   - Terrestre / SLAM (TLS/MLS): ruido estadístico, suelo, muros, cielos, postes y vegetación por PCA local
   - Segmentación de objetos: componentes conexas por vóxel y árboles individuales por cuencas sobre el MAC
   - Rásters (MDT, MDS, MAC), curvas de nivel e isóbatas (marching squares)
   - Geometrías vectoriales: huellas de edificios, copas, postes, muros, cuerpos de agua
   Se usa dentro del Web Worker (importScripts) y también en Node (module.exports).
   Algoritmos didácticos y transparentes: valida con PDAL, LAStools o CloudCompare antes de producción. */
(function (root) {
  'use strict';
  const GC = root.GeoClassify || (typeof require !== 'undefined' ? require('./classify.js') : null);
  const nf = v => Math.round(v).toLocaleString('es-CL');

  /* ================= utilidades ================= */
  function bbox(X, Y, Z, idx) {
    let x0 = Infinity, y0 = Infinity, z0 = Infinity, x1 = -Infinity, y1 = -Infinity, z1 = -Infinity;
    const m = idx ? idx.length : X.length;
    for (let k = 0; k < m; k++) { const i = idx ? idx[k] : k; const x = X[i], y = Y[i], z = Z[i]; if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y; if (z < z0) z0 = z; if (z > z1) z1 = z; }
    return [x0, y0, z0, x1, y1, z1];
  }
  function subsetXYZ(X, Y, Z, idx) { const m = idx.length, a = new Float64Array(m), b = new Float64Array(m), c = new Float64Array(m); for (let k = 0; k < m; k++) { const i = idx[k]; a[k] = X[i]; b[k] = Y[i]; c[k] = Z[i]; } return [a, b, c]; }
  function median(arr) { if (!arr.length) return NaN; const s = Float64Array.from(arr).sort(); return s[s.length >> 1]; }
  function quant(sorted, q) { if (!sorted.length) return NaN; return sorted[Math.min(sorted.length - 1, Math.max(0, Math.round(q * (sorted.length - 1))))]; }

  /* Hash de vóxeles 3D: claves ordenadas + CSR. find(ix,iy,iz) -> celda o -1 */
  function voxelize(X, Y, Z, idx, size, b) {
    const m = idx ? idx.length : X.length;
    b = b || bbox(X, Y, Z, idx);
    const NX = Math.floor((b[3] - b[0]) / size) + 3, NY = Math.floor((b[4] - b[1]) / size) + 3;
    const key = new Float64Array(m), ord = new Uint32Array(m);
    for (let k = 0; k < m; k++) {
      const i = idx ? idx[k] : k;
      const ix = Math.floor((X[i] - b[0]) / size) + 1, iy = Math.floor((Y[i] - b[1]) / size) + 1, iz = Math.floor((Z[i] - b[2]) / size) + 1;
      key[k] = ix + NX * (iy + NY * iz); ord[k] = k;
    }
    ord.sort((a, c) => key[a] - key[c]);
    let nu = 0; for (let t = 0; t < m; t++) if (t === 0 || key[ord[t]] !== key[ord[t - 1]]) nu++;
    const keys = new Float64Array(nu), start = new Int32Array(nu + 1), items = new Int32Array(m), cellOf = new Int32Array(m);
    let u = -1;
    for (let t = 0; t < m; t++) { const k = ord[t]; if (t === 0 || key[k] !== key[ord[t - 1]]) { u++; keys[u] = key[k]; start[u] = t; } items[t] = idx ? idx[k] : k; cellOf[k] = u; }
    start[nu] = m;
    function findKey(kk) { let lo = 0, hi = nu - 1; while (lo <= hi) { const mid = (lo + hi) >> 1, v = keys[mid]; if (v === kk) return mid; if (v < kk) lo = mid + 1; else hi = mid - 1; } return -1; }
    function find(ix, iy, iz) { if (ix < 0 || iy < 0 || ix >= NX || iy >= NY || iz < 0) return -1; return findKey(ix + NX * (iy + NY * iz)); }
    function coords(c) { const kk = keys[c]; const ix = kk % NX, r = (kk - ix) / NX, iy = r % NY, iz = (r - iy) / NY; return [ix, iy, iz]; }
    return { size, b, NX, NY, keys, start, items, nu, find, coords, cellOf };
  }
  /* Recorre los vecinos (27 vóxeles) de la celda c */
  function forVoxNear(V, c, fn) {
    const [ix, iy, iz] = V.coords(c);
    for (let dz = -1; dz <= 1; dz++) for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      const q = V.find(ix + dx, iy + dy, iz + dz); if (q < 0) continue;
      for (let t = V.start[q], e = V.start[q + 1]; t < e; t++) if (fn(V.items[t]) === false) return;
    }
  }

  /* Valores y vectores propios de una matriz simétrica 3x3 (Jacobi) */
  function eig3(a00, a01, a02, a11, a12, a22) {
    const A = [[a00, a01, a02], [a01, a11, a12], [a02, a12, a22]], Vv = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    for (let sweep = 0; sweep < 12; sweep++) {
      const off = Math.abs(A[0][1]) + Math.abs(A[0][2]) + Math.abs(A[1][2]); if (off < 1e-12) break;
      for (let p = 0; p < 2; p++) for (let q = p + 1; q < 3; q++) {
        if (Math.abs(A[p][q]) < 1e-15) continue;
        const th = (A[q][q] - A[p][p]) / (2 * A[p][q]), t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1)), c = 1 / Math.sqrt(t * t + 1), s = t * c;
        for (let k = 0; k < 3; k++) { const akp = A[k][p], akq = A[k][q]; A[k][p] = c * akp - s * akq; A[k][q] = s * akp + c * akq; }
        for (let k = 0; k < 3; k++) { const apk = A[p][k], aqk = A[q][k]; A[p][k] = c * apk - s * aqk; A[q][k] = s * apk + c * aqk; }
        for (let k = 0; k < 3; k++) { const vkp = Vv[k][p], vkq = Vv[k][q]; Vv[k][p] = c * vkp - s * vkq; Vv[k][q] = s * vkp + c * vkq; }
      }
    }
    const ev = [0, 1, 2].map(i => ({ l: A[i][i], v: [Vv[0][i], Vv[1][i], Vv[2][i]] })).sort((x, y) => y.l - x.l);
    return ev; // l1 >= l2 >= l3
  }

  /* ================= BATIMETRÍA ================= */
  const DEF_BATI = { bCelda: 4, bTol: 0.15, bProfMin: 0.3, bNivel: NaN, bRefr: false, bDzFondo: 0.35, bObjH: 0.6 };
  function classifyBathy(X, Y, Z, prm, prog) {
    const p = Object.assign({}, GC.DEF, DEF_BATI, prm || {}); prog = prog || function () {};
    const n = X.length, cls = new Uint8Array(n), hag = new Float32Array(n), prof = new Float32Array(n).fill(NaN);
    const log = [];
    const b = bbox(X, Y, Z), cs = Math.max(0.5, p.bCelda);
    const W = Math.floor((b[3] - b[0]) / cs) + 1, H = Math.floor((b[4] - b[1]) / cs) + 1;
    const cellOf = new Int32Array(n), cnt = new Int32Array(W * H + 1);
    for (let i = 0; i < n; i++) { const c = Math.min(W - 1, Math.floor((X[i] - b[0]) / cs)) + W * Math.min(H - 1, Math.floor((Y[i] - b[1]) / cs)); cellOf[i] = c; cnt[c + 1]++; }
    for (let c = 0; c < W * H; c++) cnt[c + 1] += cnt[c];
    const fill = cnt.slice(0, W * H), items = new Int32Array(n); for (let i = 0; i < n; i++) items[fill[cellOf[i]]++] = i;
    prog('Batimetría: detectando lámina de agua…');
    const manual = isFinite(p.bNivel);
    const cand = new Uint8Array(W * H), surf = new Float32Array(W * H).fill(NaN);
    const zs = [];
    for (let c = 0; c < W * H; c++) {
      const a = cnt[c], e = cnt[c + 1]; if (e - a < 4) continue;
      zs.length = 0; for (let k = a; k < e; k++) zs.push(Z[items[k]]); zs.sort((u, v) => u - v);
      const top = quant(zs, 0.95);
      if (manual && Math.abs(top - p.bNivel) > Math.max(3 * p.bTol, 0.5)) continue;
      // lámina: puntos cerca del tope; se ajusta un plano y se exige que sea plano y casi horizontal
      let sx = 0, sy = 0, sz = 0, m = 0;
      for (let k = a; k < e; k++) { const i = items[k]; if (Math.abs(Z[i] - top) <= 2 * p.bTol) { sx += X[i]; sy += Y[i]; sz += Z[i]; m++; } }
      if (m < 3) continue;
      sx /= m; sy /= m; sz /= m;
      let rms = 0, vx = 0, vy = 0; for (let k = a; k < e; k++) { const i = items[k]; if (Math.abs(Z[i] - top) <= 2 * p.bTol) { rms += (Z[i] - sz) ** 2; vx += (X[i] - sx) ** 2; vy += (Y[i] - sy) ** 2; } }
      rms = Math.sqrt(rms / m);
      // la lámina debe cubrir la celda (en una ladera los puntos altos quedan en un solo borde)
      if (Math.sqrt(vx / m) < cs * 0.18 || Math.sqrt(vy / m) < cs * 0.18) continue;
      let below = 0, bx = 0, by = 0, bxx = 0, byy = 0; for (let k = a; k < e; k++) { const i = items[k]; if (Z[i] < sz - p.bProfMin) { below++; bx += X[i]; by += Y[i]; bxx += X[i] * X[i]; byy += Y[i] * Y[i]; } }
      // el fondo también debe repartirse en la celda (bajo un techo sólo hay suelo en el borde)
      if (!manual && below >= 3) { const qx = Math.sqrt(Math.max(0, bxx / below - (bx / below) ** 2)), qy = Math.sqrt(Math.max(0, byy / below - (by / below) ** 2)); if (qx < cs * 0.15 || qy < cs * 0.15) continue; }
      const lvl = manual ? p.bNivel : sz;
      if (rms <= p.bTol && (below >= 3 && below / (e - a) >= 0.15 || manual)) { cand[c] = 1; surf[c] = lvl; }
    }
    // limpieza: componentes pequeñas fuera, relleno de huecos
    const lab = new Int32Array(W * H).fill(-1); const comps = [];
    for (let c = 0; c < W * H; c++) {
      if (!cand[c] || lab[c] >= 0) continue;
      const st = [c]; lab[c] = comps.length; let sz = 0, list = [];
      while (st.length) { const q = st.pop(); sz++; list.push(q); const qx = q % W, qy = (q / W) | 0;
        for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const x = qx + dx, y = qy + dy; if (x < 0 || y < 0 || x >= W || y >= H) continue; const r = x + W * y; if (cand[r] && lab[r] < 0) { lab[r] = lab[c]; st.push(r); } } }
      comps.push(list);
    }
    const minC = 4; let dropped = 0;
    let big = null; for (const list of comps) if (!big || list.length > big.length) big = list;
    const lvlOf = list => median(list.map(q => surf[q])), bigL = big ? lvlOf(big) : 0;
    for (const list of comps) {
      // componentes pequeñas o aisladas a otra cota (techos planos, losas) se descartan
      if (list.length < minC || (list !== big && list.length < 0.1 * big.length && Math.abs(lvlOf(list) - bigL) > 1)) for (const q of list) { cand[q] = 0; surf[q] = NaN; dropped++; }
    }
    for (let it = 0; it < 3; it++) {
      const add = [];
      for (let c = 0; c < W * H; c++) {
        if (cand[c]) continue; const cx = c % W, cy = (c / W) | 0; let k = 0, s = 0;
        for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const x = cx + dx, y = cy + dy; if (x < 0 || y < 0 || x >= W || y >= H || (!dx && !dy)) continue; const r = x + W * y; if (cand[r]) { k++; s += surf[r]; } }
        if (k >= 5) add.push([c, s / k]);
      }
      if (!add.length) break; for (const [c, v] of add) { cand[c] = 1; surf[c] = v; }
    }
    // suavizado 3x3 de la superficie del agua (ríos con pendiente)
    const sm = surf.slice();
    for (let c = 0; c < W * H; c++) { if (!cand[c]) continue; const cx = c % W, cy = (c / W) | 0; let k = 0, s = 0; for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const x = cx + dx, y = cy + dy; if (x < 0 || y < 0 || x >= W || y >= H) continue; const r = x + W * y; if (cand[r] && Math.abs(surf[r] - surf[c]) < 0.5) { k++; s += surf[r]; } } sm[c] = s / k; }
    let nW = 0; const lv = []; for (let c = 0; c < W * H; c++) if (cand[c]) { nW++; lv.push(sm[c]); }
    if (!nW) log.push('Batimetría: no se detectó lámina de agua (prueba indicando el nivel del agua o cambiando la celda).');
    else { lv.sort((u, v) => u - v); log.push('Agua: ' + nf(nW) + ' celdas de ' + cs + ' m (' + (nW * cs * cs / 1e4).toFixed(2).replace('.', ',') + ' ha) · lámina ' + lv[0].toFixed(2) + ' a ' + lv[lv.length - 1].toFixed(2) + ' m' + (manual ? ' (nivel indicado)' : '')); }
    // superficie interpolada (bilineal sobre centros de celda) para cada punto
    const wsAt = (x, y) => {
      const fx = (x - b[0]) / cs - 0.5, fy = (y - b[1]) / cs - 0.5; const ix = Math.floor(fx), iy = Math.floor(fy);
      let s = 0, w = 0;
      for (let dy = 0; dy <= 1; dy++) for (let dx = 0; dx <= 1; dx++) { const xx = ix + dx, yy = iy + dy; if (xx < 0 || yy < 0 || xx >= W || yy >= H) continue; const c = xx + W * yy; if (!cand[c]) continue; const ww = (1 - Math.abs(fx - xx)) * (1 - Math.abs(fy - yy)); s += sm[c] * ww; w += ww; }
      return w > 0 ? s / w : NaN;
    };
    // separar agua / tierra
    const under = [], land = [], ws = new Float32Array(n).fill(NaN);
    let nSurf = 0, refr = 0;
    const Zc = p.bRefr ? Float64Array.from(Z) : Z;
    for (let i = 0; i < n; i++) {
      if (!cand[cellOf[i]]) { land.push(i); continue; }
      const w = wsAt(X[i], Y[i]); ws[i] = w;
      const d = w - Z[i];
      if (Math.abs(d) <= p.bTol) { cls[i] = 41; nSurf++; prof[i] = 0; }
      else if (d > p.bTol) {
        if (p.bRefr) { Zc[i] = w - d / 1.33; refr++; }
        under.push(i);
      } else land.push(i); // sobre la lámina (vegetación de ribera, puentes…)
    }
    log.push('Superficie de agua (41): ' + nf(nSurf) + ' pts');
    if (p.bRefr) log.push('Refracción: ' + nf(refr) + ' cotas corregidas (n = 1,33; profundidad aparente / 1,33)');
    // fondo: densificación progresiva sobre los puntos sumergidos
    if (under.length) {
      prog('Batimetría: fondo…');
      const [ux, uy, uz] = subsetXYZ(X, Y, Zc, under);
      const r = GC.classify(ux, uy, uz, { ruidoR: Math.max(2, p.ruidoR), celda: Math.max(cs * 2, 8), dz: p.bDzFondo, hBaja: p.bObjH, hMedia: p.bObjH + 0.5, hAlta: p.bObjH + 1, edifH: 99, edifR: 2.5, edifRMS: 0.25 }, m => prog('Fondo · ' + m));
      let nb = 0, no = 0, nn = 0;
      for (let k = 0; k < under.length; k++) {
        const i = under[k], c = r.cls[k];
        hag[i] = r.hag[k]; prof[i] = ws[i] - Zc[i];
        if (c === 7 || c === 18) { cls[i] = 7; nn++; } else if (c === 2) { cls[i] = 40; nb++; } else { cls[i] = 43; no++; }
      }
      // objetos sumergidos aislados = retrodispersión de la columna de agua -> ruido
      const objs = []; for (const i of under) if (cls[i] === 43) objs.push(i);
      if (objs.length) {
        const V = voxelize(X, Y, Zc, objs, 1.0); let iso = 0;
        for (let k = 0; k < objs.length; k++) { const i = objs[k]; let c = 0; forVoxNear(V, V.cellOf[k], j => { if (j !== i) c++; if (c >= 4) return false; }); if (c < 4) { cls[i] = 7; iso++; no--; nn++; } }
      }
      log.push('Fondo (40): ' + nf(nb) + ' pts · objetos sumergidos (43): ' + nf(no) + ' · ruido en la columna de agua (7): ' + nf(nn));
    }
    // tierra: flujo LiDAR aéreo normal
    if (land.length) {
      prog('Batimetría: zona terrestre…');
      const [lx, ly, lz] = subsetXYZ(X, Y, Z, land);
      const r = GC.classify(lx, ly, lz, p, m => prog('Tierra · ' + m));
      for (let k = 0; k < land.length; k++) { cls[land[k]] = r.cls[k]; hag[land[k]] = r.hag[k]; }
      log.push('Zona terrestre: ' + nf(land.length) + ' pts · ' + r.log.join(' · '));
    }
    const water = { x0: b[0], y0: b[1], cs, W, H, z: sm.map((v, c) => cand[c] ? v : NaN) };
    return { cls, hag, prof, log, water, Znew: p.bRefr ? Zc : null };
  }

  /* ================= TERRESTRE / SLAM ================= */
  const DEF_TLS = { tSorK: 8, tSorS: 2.5, tCelda: 3, tDz: 0.15, tR: 0.35, tVert: 0.3, tHoriz: 0.9, tHTecho: 2.2, tPlan: 0.45, tLin: 0.75 };
  function classifyTLS(X, Y, Z, prm, prog) {
    const p = Object.assign({}, GC.DEF, DEF_TLS, prm || {}); prog = prog || function () {};
    const n = X.length, log = [];
    // 1) ruido por filtro estadístico (SOR, Rusu et al., 2008) sobre vóxeles
    prog('SOR: vecindarios…');
    const V = voxelize(X, Y, Z, null, Math.max(0.05, p.tR));
    const md = new Float32Array(n), K = p.tSorK, bd = new Float64Array(K);
    for (let i = 0; i < n; i++) {
      if ((i & 0x3FFFF) === 0) prog('SOR ' + Math.round(100 * i / n) + ' %');
      let c = 0; const xi = X[i], yi = Y[i], zi = Z[i];
      forVoxNear(V, V.cellOf[i], j => { if (j === i) return; const d2 = (X[j] - xi) ** 2 + (Y[j] - yi) ** 2 + (Z[j] - zi) ** 2;
        if (c < K) { let t = c++; while (t > 0 && bd[t - 1] > d2) { bd[t] = bd[t - 1]; t--; } bd[t] = d2; } else if (d2 < bd[K - 1]) { let t = K - 1; while (t > 0 && bd[t - 1] > d2) { bd[t] = bd[t - 1]; t--; } bd[t] = d2; } });
      if (c < 2) { md[i] = Infinity; continue; }
      let s = 0; for (let t = 0; t < c; t++) s += Math.sqrt(bd[t]); md[i] = s / c;
    }
    let mu = 0, m = 0; for (let i = 0; i < n; i++) if (isFinite(md[i])) { mu += md[i]; m++; } mu /= Math.max(1, m);
    let sd = 0; for (let i = 0; i < n; i++) if (isFinite(md[i])) sd += (md[i] - mu) ** 2; sd = Math.sqrt(sd / Math.max(1, m));
    const thr = mu + p.tSorS * sd, keep = [];
    const cls = new Uint8Array(n), hag = new Float32Array(n);
    for (let i = 0; i < n; i++) { if (md[i] > thr) cls[i] = 7; else keep.push(i); }
    log.push('Ruido SOR (k=' + K + ', ' + p.tSorS + ' σ): ' + nf(n - keep.length) + ' pts (distancia media > ' + thr.toFixed(3) + ' m)');
    // 2) suelo y altura sobre el suelo
    prog('Suelo…');
    const [kx, ky, kz] = subsetXYZ(X, Y, Z, keep);
    const r = GC.classify(kx, ky, kz, { ruidoR: Math.max(1, p.tR * 3), celda: p.tCelda, dz: p.tDz, hBaja: 0.15, hMedia: 1.0, hAlta: 3.0, edifH: 99, edifR: 1, edifRMS: 0.1 }, mm => prog('Suelo · ' + mm));
    for (let k = 0; k < keep.length; k++) { const i = keep[k]; hag[i] = r.hag[k]; cls[i] = r.cls[k] === 2 ? 2 : (r.cls[k] === 7 || r.cls[k] === 18 ? 7 : 1); }
    let ng = 0; for (const i of keep) if (cls[i] === 2) ng++;
    log.push('Suelo / piso (2): ' + nf(ng) + ' pts (celda ' + p.tCelda + ' m, Δz ' + p.tDz + ' m)');
    // 3) geometría local por PCA: muros, cielos, postes, vegetación
    prog('Geometría local (PCA)…');
    const objs = []; for (const i of keep) if (cls[i] === 1) objs.push(i);
    const R2 = p.tR * p.tR, nb = new Int32Array(64);
    const out = new Uint8Array(objs.length);
    let nWall = 0, nCeil = 0, nPole = 0, nVeg = 0;
    for (let k = 0; k < objs.length; k++) {
      if ((k & 0x3FFFF) === 0) prog('PCA ' + Math.round(100 * k / objs.length) + ' %');
      const i = objs[k], xi = X[i], yi = Y[i], zi = Z[i]; let c = 0;
      forVoxNear(V, V.cellOf[i], j => { if ((X[j] - xi) ** 2 + (Y[j] - yi) ** 2 + (Z[j] - zi) ** 2 <= R2) { nb[c++] = j; if (c >= 64) return false; } });
      if (c < 6) { out[k] = 1; continue; }
      let mx = 0, my = 0, mz = 0; for (let t = 0; t < c; t++) { const j = nb[t]; mx += X[j]; my += Y[j]; mz += Z[j]; } mx /= c; my /= c; mz /= c;
      let a = 0, bb = 0, cc = 0, d = 0, e = 0, f = 0;
      for (let t = 0; t < c; t++) { const j = nb[t], u = X[j] - mx, v = Y[j] - my, w = Z[j] - mz; a += u * u; bb += u * v; cc += u * w; d += v * v; e += v * w; f += w * w; }
      const ev = eig3(a / c, bb / c, cc / c, d / c, e / c, f / c); const l1 = Math.max(ev[0].l, 1e-12), l2 = Math.max(ev[1].l, 0), l3 = Math.max(ev[2].l, 0);
      const lin = (l1 - l2) / l1, plan = (l2 - l3) / l1, nz = Math.abs(ev[2].v[2]), pz = Math.abs(ev[0].v[2]), h = hag[i];
      let o;
      if (lin >= p.tLin && pz > 0.85 && h > 0.3) { o = 64; nPole++; }
      else if (plan >= p.tPlan && nz < p.tVert && h > 0.25) { o = 65; nWall++; }
      else if (plan >= p.tPlan && nz > p.tHoriz && h > p.tHTecho) { o = 19; nCeil++; }
      else if (plan < p.tPlan && lin < p.tLin && h > 0.2) { o = h < 1 ? 3 : h < 3 ? 4 : 5; nVeg++; }
      else o = 1;
      out[k] = o;
    }
    // 4) filtro de moda (suaviza etiquetas sueltas)
    const tmp = Uint8Array.from(out), pos = new Int32Array(n).fill(-1); objs.forEach((i, k) => pos[i] = k);
    const hist = new Int32Array(256);
    for (let k = 0; k < objs.length; k++) {
      const i = objs[k], xi = X[i], yi = Y[i], zi = Z[i]; const touched = [];
      forVoxNear(V, V.cellOf[i], j => { const q = pos[j]; if (q < 0) return; if ((X[j] - xi) ** 2 + (Y[j] - yi) ** 2 + (Z[j] - zi) ** 2 <= R2) { const l = tmp[q]; if (!hist[l]) touched.push(l); hist[l]++; } });
      let best = tmp[k], bc = 0; for (const l of touched) { if (hist[l] > bc) { bc = hist[l]; best = l; } }
      for (const l of touched) hist[l] = 0;
      out[k] = bc >= 3 ? best : tmp[k];
    }
    const cnt = {}; for (let k = 0; k < objs.length; k++) { cls[objs[k]] = out[k]; cnt[out[k]] = (cnt[out[k]] || 0) + 1; }
    log.push('Muros / fachadas (65): ' + nf(cnt[65] || 0) + ' · Cielos / techos (19): ' + nf(cnt[19] || 0) + ' · Postes (64): ' + nf(cnt[64] || 0) + ' · Vegetación (3-5): ' + nf((cnt[3] || 0) + (cnt[4] || 0) + (cnt[5] || 0)) + ' · Otros (1): ' + nf(cnt[1] || 0));
    log.push('PCA local: radio ' + p.tR + ' m · linealidad ≥ ' + p.tLin + ' · planaridad ≥ ' + p.tPlan + ' (Weinmann et al., 2015)');
    return { cls, hag, log };
  }

  /* ================= RÁSTERS ================= */
  // kind: 'mdt' (suelo), 'mds' (superficie), 'mac' (MDS - MDT), 'fondo' (batimetría)
  function raster(X, Y, Z, cls, prm) {
    const cs = prm.cs || 1, kind = prm.kind || 'mdt', b = prm.bounds || bbox(X, Y, Z);
    const W = Math.floor((b[3] - b[0]) / cs) + 1, H = Math.floor((b[4] - b[1]) / cs) + 1;
    if (W * H > 16e6) throw new Error('Ráster demasiado grande: aumenta el tamaño de celda');
    const sum = new Float64Array(W * H), cnt = new Float32Array(W * H), mx = new Float32Array(W * H).fill(-Infinity), any = new Uint8Array(W * H);
    const gset = prm.groundSet || (kind === 'fondo' ? [40] : [2, 40]);
    const isG = new Uint8Array(256); gset.forEach(c => isG[c] = 1);
    for (let i = 0; i < X.length; i++) {
      const c = cls[i]; if (c === 7 || c === 18) continue;
      const k = Math.min(W - 1, Math.floor((X[i] - b[0]) / cs)) + W * Math.min(H - 1, Math.floor((Y[i] - b[1]) / cs));
      any[k] = 1;
      if (isG[c]) { sum[k] += Z[i]; cnt[k]++; }
      if (Z[i] > mx[k]) mx[k] = Z[i];
    }
    const mdt = new Float32Array(W * H).fill(NaN); for (let k = 0; k < W * H; k++) if (cnt[k]) mdt[k] = sum[k] / cnt[k];
    if (kind !== 'mds') inpaint(mdt, W, H, any, prm.maxFill || 60);
    let z;
    if (kind === 'mds') { z = new Float32Array(W * H).fill(NaN); for (let k = 0; k < W * H; k++) if (any[k]) z[k] = mx[k]; inpaint(z, W, H, any, 3); }
    else if (kind === 'mac') { z = new Float32Array(W * H).fill(NaN); for (let k = 0; k < W * H; k++) if (any[k] && isFinite(mdt[k])) z[k] = Math.max(0, (isFinite(mx[k]) ? mx[k] : mdt[k]) - mdt[k]); }
    else z = mdt;
    return { x0: b[0], y0: b[1], cs, W, H, z, kind };
  }
  // rellena celdas vacías (dentro de la huella de datos) promediando vecinos, iterativo
  function inpaint(z, W, H, mask, iters) {
    // dilatar la máscara 2 celdas para no dejar agujeros en el borde
    let m = Uint8Array.from(mask);
    for (let it = 0; it < 2; it++) { const n2 = Uint8Array.from(m); for (let k = 0; k < W * H; k++) if (!m[k]) { const x = k % W, y = (k / W) | 0; if ((x > 0 && m[k - 1]) || (x < W - 1 && m[k + 1]) || (y > 0 && m[k - W]) || (y < H - 1 && m[k + W])) n2[k] = 1; } m = n2; }
    for (let it = 0; it < iters; it++) {
      const upd = []; let left = 0;
      for (let k = 0; k < W * H; k++) {
        if (!m[k] || isFinite(z[k])) continue; left++;
        const x = k % W, y = (k / W) | 0; let s = 0, c = 0;
        for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= W || yy >= H) continue; const v = z[xx + W * yy]; if (isFinite(v)) { s += v; c++; } }
        if (c) upd.push(k, s / c);
      }
      for (let t = 0; t < upd.length; t += 2) z[upd[t]] = upd[t + 1];
      if (!left || !upd.length) break;
    }
  }
  function sampleRaster(R, x, y) {
    const fx = (x - R.x0) / R.cs - 0.5, fy = (y - R.y0) / R.cs - 0.5, ix = Math.floor(fx), iy = Math.floor(fy);
    let s = 0, w = 0;
    for (let dy = 0; dy <= 1; dy++) for (let dx = 0; dx <= 1; dx++) { const xx = ix + dx, yy = iy + dy; if (xx < 0 || yy < 0 || xx >= R.W || yy >= R.H) continue; const v = R.z[xx + R.W * yy]; if (!isFinite(v)) continue; const ww = (1 - Math.abs(fx - xx)) * (1 - Math.abs(fy - yy)); s += v * ww; w += ww; }
    return w > 0 ? s / w : NaN;
  }

  /* ================= CURVAS DE NIVEL (marching squares) ================= */
  function contours(R, interval, opts) {
    opts = opts || {};
    const { W, H, z, x0, y0, cs } = R; let lo = Infinity, hi = -Infinity;
    for (let k = 0; k < W * H; k++) if (isFinite(z[k])) { if (z[k] < lo) lo = z[k]; if (z[k] > hi) hi = z[k]; }
    if (!isFinite(lo)) return [];
    // suavizado ligero para curvas legibles
    const zz = new Float32Array(W * H);
    for (let k = 0; k < W * H; k++) { if (!isFinite(z[k])) { zz[k] = NaN; continue; } const x = k % W, y = (k / W) | 0; let s = 0, c = 0; for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= W || yy >= H) continue; const v = z[xx + W * yy]; if (isFinite(v)) { s += v; c++; } } zz[k] = s / c; }
    const X = i => x0 + (i + 0.5) * cs, Y = j => y0 + (j + 0.5) * cs;
    const out = [], maxLv = opts.maxLevels || 400;
    const first = Math.ceil(lo / interval) * interval;
    if ((hi - first) / interval > maxLv) interval = (hi - first) / maxLv;
    for (let lv = first; lv <= hi; lv += interval) {
      const L = Math.round(lv * 1000) / 1000;
      const segs = [];
      for (let j = 0; j < H - 1; j++) for (let i = 0; i < W - 1; i++) {
        const a = zz[i + W * j], b2 = zz[i + 1 + W * j], c = zz[i + 1 + W * (j + 1)], d = zz[i + W * (j + 1)];
        if (!(isFinite(a) && isFinite(b2) && isFinite(c) && isFinite(d))) continue;
        let idx = 0; if (a > L) idx |= 1; if (b2 > L) idx |= 2; if (c > L) idx |= 4; if (d > L) idx |= 8;
        if (idx === 0 || idx === 15) continue;
        const e = [ // bordes: 0 abajo (a-b), 1 derecha (b-c), 2 arriba (d-c), 3 izquierda (a-d)
          () => [X(i) + (L - a) / (b2 - a) * cs, Y(j)], () => [X(i + 1), Y(j) + (L - b2) / (c - b2) * cs],
          () => [X(i) + (L - d) / (c - d) * cs, Y(j + 1)], () => [X(i), Y(j) + (L - a) / (d - a) * cs]];
        const T = { 1: [[3, 0]], 2: [[0, 1]], 3: [[3, 1]], 4: [[1, 2]], 6: [[0, 2]], 7: [[3, 2]], 8: [[2, 3]], 9: [[2, 0]], 11: [[2, 1]], 12: [[1, 3]], 13: [[1, 0]], 14: [[0, 3]] };
        let pairs = T[idx];
        if (idx === 5 || idx === 10) { const ctr = (a + b2 + c + d) / 4; pairs = (idx === 5) === (ctr > L) ? [[3, 2], [1, 0]] : [[3, 0], [1, 2]]; }
        for (const [u, v] of pairs) segs.push([e[u](), e[v]()]);
      }
      // unir segmentos en polilíneas
      const key = q => Math.round(q[0] * 1000) + ',' + Math.round(q[1] * 1000);
      const ends = new Map(); segs.forEach((s, t) => { for (const q of s) { const k = key(q); (ends.get(k) || ends.set(k, []).get(k)).push(t); } });
      const used = new Uint8Array(segs.length);
      for (let t = 0; t < segs.length; t++) {
        if (used[t]) continue; used[t] = 1; const line = [segs[t][0], segs[t][1]];
        for (const dir of [1, 0]) {
          for (;;) {
            const tip = dir ? line[line.length - 1] : line[0]; const cand = ends.get(key(tip)) || []; let nx = -1;
            for (const u of cand) if (!used[u]) { nx = u; break; }
            if (nx < 0) break; used[nx] = 1; const s = segs[nx]; const nxt = key(s[0]) === key(tip) ? s[1] : s[0];
            dir ? line.push(nxt) : line.unshift(nxt);
          }
        }
        if (line.length >= (opts.minPts || 4)) out.push({ z: L, pts: simplify(line, cs * 0.25) });
      }
    }
    return out;
  }

  /* Douglas–Peucker (2D) */
  function simplify(pts, tol) {
    if (pts.length < 3) return pts;
    const keep = new Uint8Array(pts.length); keep[0] = keep[pts.length - 1] = 1; const st = [[0, pts.length - 1]], t2 = tol * tol;
    while (st.length) { const [a, b] = st.pop(); let md = -1, mi = -1; const [ax, ay] = pts[a], [bx, by] = pts[b], dx = bx - ax, dy = by - ay, L2 = dx * dx + dy * dy || 1e-12;
      for (let i = a + 1; i < b; i++) { const t = Math.max(0, Math.min(1, ((pts[i][0] - ax) * dx + (pts[i][1] - ay) * dy) / L2)); const d = (pts[i][0] - ax - t * dx) ** 2 + (pts[i][1] - ay - t * dy) ** 2; if (d > md) { md = d; mi = i; } }
      if (md > t2) { keep[mi] = 1; st.push([a, mi], [mi, b]); } }
    return pts.filter((_, i) => keep[i]);
  }
  /* Envolvente convexa (cadena monótona de Andrew) */
  function hull(P) {
    if (P.length < 3) return P.slice();
    const pts = P.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]); const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const lo = [], up = []; for (const p of pts) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], p) <= 0) lo.pop(); lo.push(p); }
    for (let i = pts.length - 1; i >= 0; i--) { const p = pts[i]; while (up.length >= 2 && cr(up[up.length - 2], up[up.length - 1], p) <= 0) up.pop(); up.push(p); }
    up.pop(); lo.pop(); return lo.concat(up);
  }
  const area = ring => { let s = 0; for (let i = 0, j = ring.length - 1; i < ring.length; j = i++) s += (ring[j][0] + ring[i][0]) * (ring[j][1] - ring[i][1]); return Math.abs(s) / 2; };

  /* Contorno exterior de una máscara binaria: aristas de borde orientadas (celda a la izquierda)
     encadenadas en anillos; se devuelve el anillo de mayor área, en coordenadas de mundo */
  function outline(mask, W, H, x0, y0, cs) {
    const at = (x, y) => x >= 0 && y >= 0 && x < W && y < H && mask[x + W * y];
    const VW = W + 1, next = new Map(); let ne = 0;
    const add = (ax, ay, bx, by) => { const k = ax + VW * ay; (next.get(k) || next.set(k, []).get(k)).push(bx + VW * by); ne++; };
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
      if (!mask[x + W * y]) continue;
      if (!at(x, y - 1)) add(x, y, x + 1, y);
      if (!at(x + 1, y)) add(x + 1, y, x + 1, y + 1);
      if (!at(x, y + 1)) add(x + 1, y + 1, x, y + 1);
      if (!at(x - 1, y)) add(x, y + 1, x, y);
    }
    if (!ne) return null;
    let best = null, ba = -1;
    for (const [k0, lst] of next) {
      while (lst.length) {
        const ring = []; let k = k0, guard = 0;
        do { const l = next.get(k); if (!l || !l.length) break; const nk = l.pop(); ring.push(k); k = nk; } while (k !== k0 && ++guard <= ne);
        if (ring.length < 3) continue;
        const pts = ring.map(v => [x0 + (v % VW) * cs, y0 + Math.floor(v / VW) * cs]);
        // quitar vértices colineales
        const cl = pts.filter((q, i) => { const a = pts[(i + pts.length - 1) % pts.length], b = pts[(i + 1) % pts.length]; return (q[0] - a[0]) * (b[1] - q[1]) - (q[1] - a[1]) * (b[0] - q[0]) !== 0; });
        const A = area(cl); if (A > ba) { ba = A; best = cl; }
      }
    }
    return best;
  }

  /* ================= SEGMENTACIÓN ================= */
  const GROUPS = { 6: 'Edificación', 65: 'Muro / fachada', 64: 'Poste / elemento vertical', 19: 'Cielo / estructura elevada', 15: 'Torre', 14: 'Cable', 43: 'Objeto sumergido', 17: 'Puente', 5: 'Árbol', 4: 'Arbusto' };
  const DEF_SEG = { segR: 1.0, segMin: 25, segArb: true, segCelda: 0.75, segHmin: 2.5, segClasses: [6, 65, 64, 19, 15, 14, 43, 17, 5] };
  function segment(X, Y, Z, cls, hag, prm, prog) {
    const p = Object.assign({}, DEF_SEG, prm || {}); prog = prog || function () {};
    const n = X.length, seg = new Int32Array(n), segs = [];
    const want = new Uint8Array(256); p.segClasses.forEach(c => want[c] = 1);
    const trees = p.segArb && want[5];
    // árboles: cuencas (watershed) sobre el modelo de altura de copas
    if (trees) {
      prog('Segmentación: árboles por cuencas en el MAC…');
      const idx = []; for (let i = 0; i < n; i++) if (cls[i] === 5) idx.push(i);
      if (idx.length) {
        const b = bbox(X, Y, Z, idx), cs = p.segCelda, W = Math.floor((b[3] - b[0]) / cs) + 1, H = Math.floor((b[4] - b[1]) / cs) + 1;
        const chm = new Float32Array(W * H).fill(-1), cell = new Int32Array(idx.length);
        idx.forEach((i, k) => { const c = Math.min(W - 1, Math.floor((X[i] - b[0]) / cs)) + W * Math.min(H - 1, Math.floor((Y[i] - b[1]) / cs)); cell[k] = c; const h = hag ? hag[i] : Z[i] - b[2]; if (h > chm[c]) chm[c] = h; });
        // suavizado gaussiano 3x3 (sólo celdas con datos)
        const g = new Float32Array(W * H).fill(-1), K3 = [1, 2, 1, 2, 4, 2, 1, 2, 1];
        for (let c = 0; c < W * H; c++) { if (chm[c] < 0) continue; const x = c % W, y = (c / W) | 0; let s = 0, w = 0, t = 0; for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++, t++) { const xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= W || yy >= H) continue; const v = chm[xx + W * yy]; if (v >= 0) { s += v * K3[t]; w += K3[t]; } } g[c] = s / w; }
        // cimas: máximos locales en ventana variable según la altura (Popescu y Wynne, 2004)
        const lab = new Int32Array(W * H).fill(0); let nt = 0; const tops = [];
        for (let c = 0; c < W * H; c++) {
          const h = g[c]; if (h < p.segHmin) continue; const x = c % W, y = (c / W) | 0;
          const rad = Math.max(1, Math.round((1.2 + 0.08 * h) / cs)); let isMax = true;
          for (let dy = -rad; dy <= rad && isMax; dy++) for (let dx = -rad; dx <= rad; dx++) { if (dx * dx + dy * dy > rad * rad || (!dx && !dy)) continue; const xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= W || yy >= H) continue; const v = g[xx + W * yy]; if (v > h || (v === h && xx + W * yy < c)) { isMax = false; break; } }
          if (isMax) { lab[c] = ++nt; tops.push(c); }
        }
        // inundación por prioridad (descendente) desde las cimas
        const order = []; for (let c = 0; c < W * H; c++) if (g[c] >= 0.5 && !lab[c]) order.push(c);
        order.sort((a, c) => g[c] - g[a]);
        for (let pass = 0; pass < 3; pass++) for (const c of order) {
          if (lab[c]) continue; const x = c % W, y = (c / W) | 0; let best = 0, bv = -1;
          for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= W || yy >= H) continue; const q = xx + W * yy; if (lab[q] && g[q] >= g[c] - 0.05 && g[q] > bv) { bv = g[q]; best = lab[q]; } }
          if (best) lab[c] = best;
        }
        const base = segs.length; for (let t = 0; t < nt; t++) segs.push({ id: base + t + 1, cls: 5, tipo: 'Árbol', n: 0 });
        idx.forEach((i, k) => { const l = lab[cell[k]]; if (l) { seg[i] = base + l; segs[base + l - 1].n++; } });
      }
    }
    // resto: componentes conexas por vóxel (unión-búsqueda), separadas por clase
    for (const c of p.segClasses) {
      if (c === 5 && trees) continue;
      const idx = []; for (let i = 0; i < n; i++) if (cls[i] === c) idx.push(i);
      if (idx.length < p.segMin) continue;
      prog('Segmentación: ' + (GROUPS[c] || 'clase ' + c) + '…');
      const V = voxelize(X, Y, Z, idx, p.segR), par = new Int32Array(V.nu); for (let t = 0; t < V.nu; t++) par[t] = t;
      const f = a => { while (par[a] !== a) { par[a] = par[par[a]]; a = par[a]; } return a; };
      for (let u = 0; u < V.nu; u++) { const [ix, iy, iz] = V.coords(u); for (let dz = -1; dz <= 1; dz++) for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const q = V.find(ix + dx, iy + dy, iz + dz); if (q > u) { const ra = f(u), rb = f(q); if (ra !== rb) par[ra] = rb; } } }
      const sizes = new Map(); for (let k = 0; k < idx.length; k++) { const r = f(V.cellOf[k]); sizes.set(r, (sizes.get(r) || 0) + 1); }
      const map = new Map(); for (const [r, s] of sizes) if (s >= p.segMin) { const id = segs.length + 1; map.set(r, id); segs.push({ id, cls: c, tipo: GROUPS[c] || 'Clase ' + c, n: 0 }); }
      for (let k = 0; k < idx.length; k++) { const id = map.get(f(V.cellOf[k])); if (id) { seg[idx[k]] = id; segs[id - 1].n++; } }
    }
    // estadísticas
    for (const s of segs) Object.assign(s, { zmin: Infinity, zmax: -Infinity, hmax: 0, cx: 0, cy: 0 });
    for (let i = 0; i < n; i++) { const id = seg[i]; if (!id) continue; const s = segs[id - 1]; s.cx += X[i]; s.cy += Y[i]; if (Z[i] < s.zmin) s.zmin = Z[i]; if (Z[i] > s.zmax) s.zmax = Z[i]; const h = hag ? hag[i] : 0; if (h > s.hmax) s.hmax = h; }
    for (const s of segs) if (s.n) { s.cx /= s.n; s.cy /= s.n; }
    // los árboles vacíos (cimas sin puntos) se descartan renumerando
    const keep = segs.filter(s => s.n > 0 && (s.cls !== 5 || s.n >= Math.min(p.segMin, 8))), remap = new Int32Array(segs.length + 1);
    keep.forEach((s, k) => { remap[s.id] = k + 1; s.id = k + 1; });
    for (let i = 0; i < n; i++) if (seg[i]) seg[i] = remap[seg[i]];
    const by = {}; keep.forEach(s => by[s.tipo] = (by[s.tipo] || 0) + 1);
    return { seg, segs: keep, log: ['Segmentación: ' + nf(keep.length) + ' objetos · ' + Object.entries(by).map(([k, v]) => k + ' ' + nf(v)).join(' · ')] };
  }

  /* ================= GEOMETRÍAS ================= */
  function geometries(X, Y, Z, cls, hag, seg, segs, opts) {
    opts = opts || {};
    const feats = [];
    const lists = segs.map(() => []); for (let i = 0; i < X.length; i++) if (seg[i]) lists[seg[i] - 1].push(i);
    const r2 = v => Math.round(v * 100) / 100, r3 = v => Math.round(v * 1000) / 1000;
    for (let s = 0; s < segs.length; s++) {
      const S = segs[s], L = lists[s]; if (!L.length) continue;
      const zs = L.map(i => Z[i]).sort((a, b) => a - b);
      const zg = median(L.map(i => Z[i] - (hag ? hag[i] : 0)));
      const ztop = quant(zs, 0.95), base = isFinite(zg) ? zg : zs[0];
      const P2 = L.map(i => [X[i], Y[i]]);
      if (S.cls === 6 || S.cls === 19 || S.cls === 17) {
        // huella por contorno de grilla + cierre morfológico + Douglas-Peucker
        const cs = opts.footCell || 0.5; const b = bbox(X, Y, Z, L);
        const W = Math.ceil((b[3] - b[0]) / cs) + 5, H = Math.ceil((b[4] - b[1]) / cs) + 5, ox = b[0] - 2 * cs, oy = b[1] - 2 * cs;
        let m = new Uint8Array(W * H); for (const i of L) m[Math.floor((X[i] - ox) / cs) + W * Math.floor((Y[i] - oy) / cs)] = 1;
        const dil = a => { const o = Uint8Array.from(a); for (let k = 0; k < W * H; k++) if (a[k]) { const x = k % W, y = (k / W) | 0; for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const xx = x + dx, yy = y + dy; if (xx >= 0 && yy >= 0 && xx < W && yy < H) o[xx + W * yy] = 1; } } return o; };
        const ero = a => { const o = Uint8Array.from(a); for (let k = 0; k < W * H; k++) if (a[k]) { const x = k % W, y = (k / W) | 0; for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= W || yy >= H || !a[xx + W * yy]) { o[k] = 0; } } } return o; };
        m = ero(ero(dil(dil(m))));
        // quedarse con la componente mayor
        const lab = new Int32Array(W * H).fill(-1); let best = -1, bs = 0, nl = 0;
        for (let k = 0; k < W * H; k++) { if (!m[k] || lab[k] >= 0) continue; const st = [k]; lab[k] = nl; let sz = 0; while (st.length) { const q = st.pop(); sz++; const x = q % W, y = (q / W) | 0; for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) { const xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= W || yy >= H) continue; const r = xx + W * yy; if (m[r] && lab[r] < 0) { lab[r] = nl; st.push(r); } } } if (sz > bs) { bs = sz; best = nl; } nl++; }
        for (let k = 0; k < W * H; k++) m[k] = lab[k] === best ? 1 : 0;
        let ring = outline(m, W, H, ox, oy, cs);
        if (!ring || ring.length < 3) ring = hull(P2);
        ring = simplify(ring.concat([ring[0]]), cs * 0.75); if (ring.length > 1 && (ring[0][0] !== ring[ring.length - 1][0] || ring[0][1] !== ring[ring.length - 1][1])) ring.push(ring[0]);
        const A = area(ring);
        feats.push({ layer: S.cls === 6 ? 'EDIFICACIONES' : S.cls === 17 ? 'PUENTES' : 'ESTRUCTURAS_ELEVADAS', geom: { type: 'Polygon', coords: [ring.map(q => [r3(q[0]), r3(q[1]), r3(base)])] },
          props: { id: S.id, tipo: S.tipo, clase: S.cls, n_pts: L.length, z_base: r2(base), z_techo: r2(ztop), altura: r2(ztop - base), area_m2: r2(A), volumen_m3: r2(A * (ztop - base)) }, extrude: { base, top: ztop } });
      } else if (S.cls === 5 || S.cls === 4) {
        let ti = L[0]; for (const i of L) if (Z[i] > Z[ti]) ti = i;
        const hl = hull(P2); if (hl.length >= 3) hl.push(hl[0]);
        const A = hl.length >= 4 ? area(hl) : 0, h = r2(Z[ti] - base);
        const pr = { id: S.id, tipo: S.tipo, n_pts: L.length, altura: h, z_base: r2(base), z_cima: r2(Z[ti]), diam_copa: r2(2 * Math.sqrt(A / Math.PI)), area_copa: r2(A) };
        feats.push({ layer: 'ARBOLES_CIMA', geom: { type: 'Point', coords: [r3(X[ti]), r3(Y[ti]), r3(Z[ti])] }, props: pr, tree: { x: X[ti], y: Y[ti], base, top: Z[ti], r: Math.max(0.6, Math.sqrt(A / Math.PI)) } });
        if (hl.length >= 4) feats.push({ layer: 'ARBOLES_COPA', geom: { type: 'Polygon', coords: [hl.map(q => [r3(q[0]), r3(q[1]), r3(Z[ti])])] }, props: pr });
      } else if (S.cls === 64 || S.cls === 15) {
        if (zs[zs.length - 1] - base < 1.0) continue;
        feats.push({ layer: S.cls === 15 ? 'TORRES' : 'POSTES', geom: { type: 'Point', coords: [r3(S.cx), r3(S.cy), r3(base)] }, props: { id: S.id, tipo: S.tipo, n_pts: L.length, altura: r2(zs[zs.length - 1] - base), z_base: r2(base) }, pole: { x: S.cx, y: S.cy, base, top: zs[zs.length - 1] } });
      } else if (S.cls === 65 || S.cls === 14) {
        // eje principal 2D por PCA; cables como polilínea 3D muestreada
        let mx = 0, my = 0; for (const [x, y] of P2) { mx += x; my += y; } mx /= P2.length; my /= P2.length;
        let a = 0, b2 = 0, c = 0; for (const [x, y] of P2) { a += (x - mx) ** 2; b2 += (x - mx) * (y - my); c += (y - my) ** 2; }
        const th = 0.5 * Math.atan2(2 * b2, a - c), ux = Math.cos(th), uy = Math.sin(th);
        let t0 = Infinity, t1 = -Infinity; for (const [x, y] of P2) { const t = (x - mx) * ux + (y - my) * uy; if (t < t0) t0 = t; if (t > t1) t1 = t; }
        if (S.cls === 65) feats.push({ layer: 'MUROS', geom: { type: 'LineString', coords: [[r3(mx + ux * t0), r3(my + uy * t0), r3(base)], [r3(mx + ux * t1), r3(my + uy * t1), r3(base)]] }, props: { id: S.id, tipo: S.tipo, n_pts: L.length, largo: r2(t1 - t0), altura: r2(ztop - base), z_base: r2(base) }, wall: { base, top: ztop } });
        else {
          const nb = Math.max(2, Math.min(60, Math.round((t1 - t0) / 2))), bins = Array.from({ length: nb }, () => []);
          for (const i of L) { const t = (X[i] - mx) * ux + (Y[i] - my) * uy; bins[Math.min(nb - 1, Math.floor((t - t0) / ((t1 - t0) || 1) * nb))].push(i); }
          const line = bins.filter(q => q.length).map(q => { let x = 0, y = 0, z = 0; for (const i of q) { x += X[i]; y += Y[i]; z += Z[i]; } return [r3(x / q.length), r3(y / q.length), r3(z / q.length)]; });
          if (line.length >= 2) feats.push({ layer: 'CABLES', geom: { type: 'LineString', coords: line }, props: { id: S.id, tipo: S.tipo, n_pts: L.length, largo: r2(t1 - t0), z_min: r2(zs[0]) } });
        }
      } else {
        const hl = hull(P2); if (hl.length < 3) continue; hl.push(hl[0]);
        feats.push({ layer: S.cls === 43 ? 'OBJETOS_SUMERGIDOS' : 'OBJETOS', geom: { type: 'Polygon', coords: [hl.map(q => [r3(q[0]), r3(q[1]), r3(zs[zs.length - 1])])] }, props: { id: S.id, tipo: S.tipo, clase: S.cls, n_pts: L.length, z_min: r2(zs[0]), z_max: r2(zs[zs.length - 1]), area_m2: r2(area(hl)) } });
      }
    }
    // cuerpos de agua (batimetría)
    if (opts.water) {
      const Wt = opts.water, M = new Uint8Array(Wt.W * Wt.H); for (let k = 0; k < M.length; k++) M[k] = isFinite(Wt.z[k]) ? 1 : 0;
      const lab = new Int32Array(M.length).fill(-1); let nl = 0;
      for (let k = 0; k < M.length; k++) {
        if (!M[k] || lab[k] >= 0) continue; const st = [k], list = []; lab[k] = nl;
        while (st.length) { const q = st.pop(); list.push(q); const x = q % Wt.W, y = (q / Wt.W) | 0; for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) { const xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= Wt.W || yy >= Wt.H) continue; const r = xx + Wt.W * yy; if (M[r] && lab[r] < 0) { lab[r] = nl; st.push(r); } } }
        if (list.length >= 4) {
          const mk = new Uint8Array(M.length); let zsum = 0; for (const q of list) { mk[q] = 1; zsum += Wt.z[q]; }
          let ring = outline(mk, Wt.W, Wt.H, Wt.x0, Wt.y0, Wt.cs); if (ring && ring.length >= 3) { ring = simplify(ring.concat([ring[0]]), Wt.cs * 0.6); if (ring[0] !== ring[ring.length - 1]) ring.push(ring[0]);
            const zw = zsum / list.length; feats.push({ layer: 'CUERPOS_AGUA', geom: { type: 'Polygon', coords: [ring.map(q => [r3(q[0]), r3(q[1]), r3(zw)])] }, props: { id: nl + 1, tipo: 'Cuerpo de agua', z_superficie: r2(zw), area_m2: r2(list.length * Wt.cs * Wt.cs) } }); }
        }
        nl++;
      }
    }
    return feats;
  }

  /* ================= DEMOS SINTÉTICAS ================= */
  function rng(seed) { let s = seed >>> 0; return () => { s = (s + 0x6D2B79F5) >>> 0; let t = s; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; }; }
  // Laguna costera con ribera, vegetación, muelle y fondo con un bloque sumergido (LiDAR topobatimétrico)
  function demoBathy() {
    const R = rng(7), E0 = 255000, N0 = 6340000, X = [], Y = [], Z = [], C = [];
    const W = 260, H = 200, ws = 2.4;
    const terrain = (x, y) => 2.2 + 0.012 * x + 1.2 * Math.sin(x / 37) * Math.cos(y / 41);
    const lake = (x, y) => { const dx = (x - 125) / 85, dy = (y - 100) / 60; return dx * dx + dy * dy; };
    const bottom = (x, y) => { const r = lake(x, y); return ws - 6.2 * Math.max(0, 1 - r) ** 0.8 - 0.3 + 0.25 * Math.sin(x / 9) * Math.sin(y / 7); };
    const zg = (x, y) => { const r = lake(x, y); return r < 1 ? Math.min(bottom(x, y), ws - 0.05) : Math.max(terrain(x, y), ws + 0.25 + (r - 1) * 6); };
    const push = (x, y, z, c) => { X.push(E0 + x); Y.push(N0 + y); Z.push(z); C.push(c); };
    for (let k = 0; k < 150000; k++) {
      const x = R() * W, y = R() * H, r = lake(x, y);
      if (r < 1) {
        push(x, y, ws + (R() - 0.5) * 0.08, 41);                       // lámina de agua
        const zb = bottom(x, y), d = ws - zb;
        if (d < 5.2 || R() < 0.35) push(x, y, zb + (R() - 0.5) * 0.08, 40); // fondo (se pierde en lo más profundo)
        if (R() < 0.05) push(x, y, zb + R() * d * 0.9, 7);              // columna de agua
      } else { push(x, y, zg(x, y) + (R() - 0.5) * 0.06, 2); }
    }
    // bloque sumergido (roca / naufragio)
    for (let k = 0; k < 1500; k++) { const x = 150 + R() * 8, y = 92 + R() * 5; push(x, y, bottom(x, y) + 1.2 + R() * 0.6, 43); }
    // muelle sobre el agua
    for (let k = 0; k < 2500; k++) { const x = 40 + R() * 40, y = 98 + R() * 3; push(x, y, ws + 1.1 + (R() - 0.5) * 0.05, 17); }
    // árboles en la ribera
    for (let t = 0; t < 70; t++) {
      let x, y; do { x = R() * W; y = R() * H; } while (lake(x, y) < 1.15);
      const h = 4 + R() * 8, cr = 1.5 + h * 0.18, z0 = zg(x, y);
      for (let k = 0; k < 160; k++) { const a = R() * 6.283, rr = cr * Math.sqrt(R()), zz = h * (0.45 + 0.55 * R()); const f = 1 - (zz - h * 0.45) / (h * 0.55) * 0.5; push(x + Math.cos(a) * rr * f, y + Math.sin(a) * rr * f, z0 + zz, 5); }
    }
    // casetas
    for (const [bx, by, bw, bh, hh] of [[10, 160, 14, 9, 3.2], [215, 20, 18, 11, 4.5], [230, 170, 10, 10, 3]]) for (let k = 0; k < 1800; k++) { const x = bx + R() * bw, y = by + R() * bh; push(x, y, zg(bx, by) + hh + (R() - 0.5) * 0.04, 6); }
    return pack(X, Y, Z, C, 5361, 'Laguna costera (topobatimetría sintética)');
  }
  // Calle urbana escaneada con láser móvil / SLAM: calzada, veredas, fachadas, postes, árboles y un pórtico
  function demoTLS() {
    const R = rng(11), E0 = 346000, N0 = 6297000, X = [], Y = [], Z = [], C = [];
    const push = (x, y, z, c) => { X.push(E0 + x); Y.push(N0 + y); Z.push(z); C.push(c); };
    const L = 80, z0 = 560, gz = (x, y) => z0 + 0.01 * x + (Math.abs(y) > 5 ? 0.15 : -0.02 * Math.abs(y));
    for (let k = 0; k < 140000; k++) { const x = R() * L, y = -9 + R() * 18; push(x, y, gz(x, y) + (R() - 0.5) * 0.02, 2); }
    // fachadas (muros verticales) a ambos lados, con alturas variables
    for (const side of [-1, 1]) for (let b = 0; b < 6; b++) {
      const x0 = b * 13.5, w = 12 + R() * 1.2, h = 6 + R() * 9;
      for (let k = 0; k < 9000; k++) { const x = x0 + R() * w, z = R() * h; push(x, side * 9 + (R() - 0.5) * 0.03, gz(x, side * 9) + z, 65); }
    }
    // postes cada 16 m
    for (let x = 6; x < L; x += 16) for (const side of [-1, 1]) { const y = side * 6.3; for (let k = 0; k < 700; k++) { const a = R() * 6.283; push(x + Math.cos(a) * 0.09, y + Math.sin(a) * 0.09, gz(x, y) + R() * 8, 64); } }
    // árboles en la vereda
    for (let x = 14; x < L; x += 16) { const y = 7.3, h = 6 + R() * 3, z = gz(x, y);
      for (let k = 0; k < 400; k++) { const a = R() * 6.283; push(x + Math.cos(a) * 0.15, y + Math.sin(a) * 0.15, z + R() * h * 0.45, 5); }
      for (let k = 0; k < 2600; k++) { const u = R() * 6.283, v = Math.acos(2 * R() - 1), r = 2.2 * Math.cbrt(R()); push(x + r * Math.sin(v) * Math.cos(u), y + r * Math.sin(v) * Math.sin(u), z + h * 0.7 + r * Math.cos(v) * 0.8, 5); } }
    // pórtico / alero (estructura elevada horizontal)
    for (let k = 0; k < 5000; k++) { const x = 40 + R() * 6, y = -9 + R() * 3.5; push(x, y, gz(x, y) + 3.1 + (R() - 0.5) * 0.03, 19); }
    // vehículos estacionados (cajas)
    for (const vx of [10, 33, 58]) for (let k = 0; k < 2500; k++) { const f = R(), x = vx + R() * 4.3, y = -4.5 + R() * 1.8, z = R() * 1.5; const face = (k % 3); push(face === 0 ? x : vx + (R() < 0.5 ? 0 : 4.3), face === 1 ? -4.5 + (R() < 0.5 ? 0 : 1.8) : y, gz(x, y) + (face === 2 ? 1.5 : z), 1); }
    // ruido de reflejos (vidrios) y personas
    for (let k = 0; k < 800; k++) push(R() * L, -14 + R() * 28, z0 + R() * 12, 7);
    return pack(X, Y, Z, C, 5361, 'Calle urbana (escaneo móvil / SLAM sintético)');
  }
  function pack(X, Y, Z, C, epsg, nombre) { return { nombre, epsg, X: Float64Array.from(X), Y: Float64Array.from(Y), Z: Float64Array.from(Z), C: Uint8Array.from(C) }; }

  const api = { classifyBathy, classifyTLS, segment, geometries, raster, sampleRaster, contours, simplify, hull, area, outline, voxelize, eig3, demoBathy, demoTLS, DEF_BATI, DEF_TLS, DEF_SEG, GROUPS };
  if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.GeoAnalysis = api;
})(typeof self !== 'undefined' ? self : this);
