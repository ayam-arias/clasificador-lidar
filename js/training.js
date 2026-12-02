/* GeoIAN · Clasificador LiDAR — entrenamiento con IA (bosque aleatorio) y evaluación
   Autor: Ian Arias Carrasco (GeoIAN) · Licencia MIT
   - Rasgos geométricos multiescala por punto (Weinmann et al., 2015): linealidad, planaridad, dispersión,
     verticalidad, eigenentropía y densidad en 3 radios, más altura sobre el suelo, rango vertical de la columna,
     intensidad y número de retorno.
   - Bosque aleatorio (Breiman, 2001) con umbrales aleatorios por nodo (árboles extremadamente aleatorizados,
     Geurts et al., 2006): rápido de entrenar en el navegador y exportable a JSON.
   - Validación espacial por teselas (las de prueba nunca se usan para entrenar) y métricas por clase:
     precisión, exhaustividad, F1, IoU, mIoU, macro-F1 y exactitud global.
   El mismo formato de modelo lo produce local/entrenar_modelo.py (scikit-learn / cuML en GPU). */
(function (root) {
  'use strict';
  const A = root.GeoAnalysis || (typeof require !== 'undefined' ? require('./analysis.js') : null);
  const ESCALAS = [1, 2, 4];
  const BASE = ['linealidad', 'planaridad', 'dispersion', 'verticalidad', 'eigenentropia', 'densidad'];
  const NOMBRES = ESCALAS.flatMap(r => BASE.map(b => b + '_r' + r)).concat(['hag', 'rango_columna', 'altura_en_columna', 'intensidad', 'retorno_rel', 'n_retornos']);
  const KMAX = 32;

  /* ---------- rasgos por punto: Float32Array n × d ---------- */
  function features(D, hag, opts, prog) {
    opts = opts || {}; prog = prog || function () {};
    const X = D.X, Y = D.Y, Z = D.Z, n = X.length, d = NOMBRES.length, F = new Float32Array(n * d);
    const nb = new Int32Array(160), dd = new Float64Array(160);
    ESCALAS.forEach((r, si) => {
      const V = A.voxelize(X, Y, Z, null, r), R2 = r * r, off = si * BASE.length, vol = 4.18879 * r * r * r;
      for (let i = 0; i < n; i++) {
        if ((i & 0x1FFFF) === 0) prog('Rasgos r = ' + r + ' m · ' + Math.round(100 * i / n) + ' %');
        const xi = X[i], yi = Y[i], zi = Z[i]; let c = 0;
        const [ix, iy, iz] = V.coords(V.cellOf[i]);
        for (let dz = -1; dz <= 1; dz++) for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
          const q = V.find(ix + dx, iy + dy, iz + dz); if (q < 0) continue;
          for (let t = V.start[q], e = V.start[q + 1]; t < e && c < 160; t++) { const j = V.items[t], d2 = (X[j] - xi) ** 2 + (Y[j] - yi) ** 2 + (Z[j] - zi) ** 2; if (d2 <= R2) { nb[c] = j; dd[c] = d2; c++; } }
        }
        let m = c;
        if (c > KMAX) { // los KMAX vecinos más cercanos (selección parcial)
          const ord = Array.from({ length: c }, (_, k) => k).sort((a, b) => dd[a] - dd[b]).slice(0, KMAX), tmp = ord.map(k => nb[k]);
          for (let k = 0; k < KMAX; k++) nb[k] = tmp[k]; m = KMAX;
        }
        const o = i * d + off;
        F[o + 5] = Math.log1p(c / vol);
        if (m < 3) { F[o + 2] = 1; continue; }
        let mx = 0, my = 0, mz = 0; for (let t = 0; t < m; t++) { const j = nb[t]; mx += X[j]; my += Y[j]; mz += Z[j]; } mx /= m; my /= m; mz /= m;
        let a = 0, b = 0, cc = 0, e = 0, f = 0, g = 0;
        for (let t = 0; t < m; t++) { const j = nb[t], u = X[j] - mx, v = Y[j] - my, w = Z[j] - mz; a += u * u; b += u * v; cc += u * w; e += v * v; f += v * w; g += w * w; }
        const ev = A.eig3(a / m, b / m, cc / m, e / m, f / m, g / m);
        const l1 = Math.max(ev[0].l, 1e-12), l2 = Math.max(ev[1].l, 0), l3 = Math.max(ev[2].l, 0), s = l1 + l2 + l3;
        F[o] = (l1 - l2) / l1; F[o + 1] = (l2 - l3) / l1; F[o + 2] = l3 / l1; F[o + 3] = 1 - Math.abs(ev[2].v[2]);
        let en = 0; for (const l of [l1, l2, l3]) { const pp = l / s; if (pp > 1e-12) en -= pp * Math.log(pp); } F[o + 4] = en;
      }
    });
    // rasgos de columna (celda de 2 m) y atributos del sensor
    prog('Rasgos de columna…');
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity; for (let i = 0; i < n; i++) { if (X[i] < x0) x0 = X[i]; if (X[i] > x1) x1 = X[i]; if (Y[i] < y0) y0 = Y[i]; if (Y[i] > y1) y1 = Y[i]; }
    const cs = 2, W = Math.floor((x1 - x0) / cs) + 1, H = Math.floor((y1 - y0) / cs) + 1, zmn = new Float32Array(W * H).fill(Infinity), zmx = new Float32Array(W * H).fill(-Infinity), cell = new Int32Array(n);
    for (let i = 0; i < n; i++) { const k = Math.min(W - 1, Math.floor((X[i] - x0) / cs)) + W * Math.min(H - 1, Math.floor((Y[i] - y0) / cs)); cell[i] = k; if (Z[i] < zmn[k]) zmn[k] = Z[i]; if (Z[i] > zmx[k]) zmx[k] = Z[i]; }
    let imax = 1; if (D.I) for (let i = 0; i < n; i++) if (D.I[i] > imax) imax = D.I[i];
    const b0 = ESCALAS.length * BASE.length;
    for (let i = 0; i < n; i++) {
      const o = i * d + b0, k = cell[i];
      F[o] = hag ? hag[i] : 0; F[o + 1] = zmx[k] - zmn[k]; F[o + 2] = Z[i] - zmn[k];
      F[o + 3] = D.I ? D.I[i] / imax : 0;
      const rn = D.RN ? D.RN[i] & 15 : 1, nr = D.RN ? D.RN[i] >> 4 : 1; F[o + 4] = nr > 0 ? rn / nr : 1; F[o + 5] = nr;
    }
    return { F, d, nombres: NOMBRES.slice() };
  }

  /* ---------- bosque aleatorio ---------- */
  function rng(seed) { let s = seed >>> 0; return () => { s = (s + 0x6D2B79F5) >>> 0; let t = s; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; }; }
  function trainForest(F, d, y, sample, classes, opts, prog) {
    const o = Object.assign({ nTrees: 40, maxDepth: 18, minLeaf: 2, nThr: 12, seed: 7 }, opts || {}); prog = prog || function () {};
    const K = classes.length, cIdx = new Int32Array(256).fill(-1); classes.forEach((c, k) => cIdx[c] = k);
    const R = rng(o.seed), mtry = Math.max(1, Math.round(Math.sqrt(d))), imp = new Float64Array(d), trees = [];
    const gini = (cnt, tot) => { if (!tot) return 0; let s = 1; for (let k = 0; k < K; k++) { const p = cnt[k] / tot; s -= p * p; } return s; };
    for (let t = 0; t < o.nTrees; t++) {
      prog('Entrenando árbol ' + (t + 1) + ' de ' + o.nTrees + '…');
      const m = sample.length, boot = new Int32Array(m); for (let k = 0; k < m; k++) boot[k] = sample[(R() * m) | 0];
      const T = { f: [], t: [], l: [], r: [], v: [] };
      const stack = [{ idx: boot, depth: 0, node: 0 }]; T.f.push(-1); T.t.push(0); T.l.push(-1); T.r.push(-1); T.v.push(null);
      while (stack.length) {
        const { idx, depth, node } = stack.pop(), cnt = new Float64Array(K); for (const i of idx) cnt[cIdx[y[i]]]++;
        const g0 = gini(cnt, idx.length); let pure = 0; for (let k = 0; k < K; k++) if (cnt[k]) pure++;
        let best = null;
        if (depth < o.maxDepth && idx.length >= 2 * o.minLeaf && pure > 1) {
          for (let a = 0; a < mtry; a++) {
            const f = (R() * d) | 0; let lo = Infinity, hi = -Infinity; for (const i of idx) { const v = F[i * d + f]; if (v < lo) lo = v; if (v > hi) hi = v; }
            if (!(hi > lo)) continue;
            for (let s = 0; s < o.nThr; s++) {
              const thr = lo + R() * (hi - lo), cl = new Float64Array(K); let nl = 0;
              for (const i of idx) if (F[i * d + f] <= thr) { cl[cIdx[y[i]]]++; nl++; }
              const nr = idx.length - nl; if (nl < o.minLeaf || nr < o.minLeaf) continue;
              const cr = new Float64Array(K); for (let k = 0; k < K; k++) cr[k] = cnt[k] - cl[k];
              const gain = g0 - (nl * gini(cl, nl) + nr * gini(cr, nr)) / idx.length;
              if (!best || gain > best.gain) best = { f, thr, gain };
            }
          }
        }
        if (!best || best.gain <= 1e-9) { const tot = idx.length || 1; T.v[node] = Array.from(cnt, c => Math.round(c / tot * 1000) / 1000); continue; }
        imp[best.f] += best.gain * idx.length;
        const L = [], Rr = []; for (const i of idx) (F[i * d + best.f] <= best.thr ? L : Rr).push(i);
        const ln = T.f.length, rn = ln + 1; T.f[node] = best.f; T.t[node] = Math.fround(best.thr); T.l[node] = ln; T.r[node] = rn;
        T.f.push(-1, -1); T.t.push(0, 0); T.l.push(-1, -1); T.r.push(-1, -1); T.v.push(null, null);
        stack.push({ idx: Int32Array.from(L), depth: depth + 1, node: ln }, { idx: Int32Array.from(Rr), depth: depth + 1, node: rn });
      }
      trees.push(T);
    }
    let s = 0; for (const v of imp) s += v; const importancia = Array.from(imp, v => s ? v / s : 0);
    return { trees, importancia };
  }
  function predict(model, F, d, prog) {
    const n = F.length / d, K = model.clases.length, out = new Uint8Array(n), conf = new Float32Array(n), acc = new Float64Array(K);
    const trees = model.arboles;
    for (let i = 0; i < n; i++) {
      if ((i & 0x3FFFF) === 0 && prog) prog('Aplicando modelo ' + Math.round(100 * i / n) + ' %');
      acc.fill(0);
      for (const T of trees) { let k = 0; while (T.f[k] >= 0) k = F[i * d + T.f[k]] <= T.t[k] ? T.l[k] : T.r[k]; const v = T.v[k]; for (let c = 0; c < K; c++) acc[c] += v[c]; }
      let b = 0; for (let c = 1; c < K; c++) if (acc[c] > acc[b]) b = c;
      out[i] = model.clases[b]; conf[i] = acc[b] / trees.length;
    }
    return { cls: out, conf };
  }
  /* regularización espacial: voto de mayoría en un vecindario de 1 m (suaviza etiquetas sueltas) */
  function smooth(X, Y, Z, cls, r) {
    const V = A.voxelize(X, Y, Z, null, r || 1), out = Uint8Array.from(cls), h = new Int32Array(256), R2 = (r || 1) ** 2;
    for (let i = 0; i < X.length; i++) {
      const touched = []; const [ix, iy, iz] = V.coords(V.cellOf[i]); let tot = 0;
      for (let dz = -1; dz <= 1; dz++) for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const q = V.find(ix + dx, iy + dy, iz + dz); if (q < 0) continue; for (let t = V.start[q], e = Math.min(V.start[q + 1], V.start[q] + 40); t < e; t++) { const j = V.items[t]; if ((X[j] - X[i]) ** 2 + (Y[j] - Y[i]) ** 2 + (Z[j] - Z[i]) ** 2 > R2) continue; const c = cls[j]; if (!h[c]) touched.push(c); h[c]++; tot++; } }
      let best = cls[i], bc = 0; for (const c of touched) if (h[c] > bc) { bc = h[c]; best = c; }
      if (bc > tot * 0.6 && tot >= 5) out[i] = best; for (const c of touched) h[c] = 0;
    }
    return out;
  }

  /* ---------- entrenamiento completo con validación espacial ---------- */
  function train(D, hag, labels, opts, prog) {
    const o = Object.assign({ perClass: 4000, testFrac: 0.3, tile: 50, nTrees: 40, maxDepth: 18, ignore: [0, 7, 18], smooth: true }, opts || {}); prog = prog || function () {};
    const t0 = Date.now(), fe = features(D, hag, o, prog), n = D.X.length, R = rng(11);
    // teselas de prueba (validación espacial)
    let x0 = Infinity, y0 = Infinity; for (let i = 0; i < n; i++) { if (D.X[i] < x0) x0 = D.X[i]; if (D.Y[i] < y0) y0 = D.Y[i]; }
    const isTest = new Uint8Array(n), hash = (a, b) => { let h = Math.imul(a, 73856093) ^ Math.imul(b, 19349663); h ^= h >>> 13; h = Math.imul(h, 0x5bd1e995); return ((h ^ (h >>> 15)) >>> 0) / 4294967296; };
    for (let i = 0; i < n; i++) isTest[i] = o.testFrac > 0 && hash(Math.floor((D.X[i] - x0) / o.tile), Math.floor((D.Y[i] - y0) / o.tile)) < o.testFrac ? 1 : 0;
    const ign = new Uint8Array(256); o.ignore.forEach(c => ign[c] = 1);
    const byC = {}; for (let i = 0; i < n; i++) { const c = labels[i]; if (ign[c] || isTest[i]) continue; (byC[c] = byC[c] || []).push(i); }
    const classes = Object.keys(byC).map(Number).filter(c => byC[c].length >= 20).sort((a, b) => a - b);
    if (classes.length < 2) throw new Error('Se necesitan al menos 2 clases con 20 puntos o más fuera de las teselas de prueba. Clasifica o corrige la nube antes de entrenar.');
    const sample = [];
    for (const c of classes) { const L = byC[c]; if (L.length <= o.perClass) sample.push(...L); else for (let k = 0; k < o.perClass; k++) sample.push(L[(R() * L.length) | 0]); }
    prog('Entrenando con ' + sample.length.toLocaleString('es-CL') + ' muestras de ' + classes.length + ' clases…');
    const rf = trainForest(fe.F, fe.d, labels, sample, classes, o, prog);
    const model = { tipo: 'GeoIAN-RF', version: 1, fecha: new Date().toISOString(), rasgos: fe.nombres, escalas: ESCALAS, clases: classes, arboles: rf.trees, importancia: rf.importancia,
      parametros: { arboles: o.nTrees, profundidad: o.maxDepth, muestras_por_clase: o.perClass, tesela_validacion_m: o.tile, fraccion_prueba: o.testFrac, suavizado: o.smooth }, muestras: sample.length };
    prog('Evaluando en las teselas de prueba…');
    let pred = predict(model, fe.F, fe.d, prog).cls; if (o.smooth) pred = smooth(D.X, D.Y, D.Z, pred, 1);
    const testIdx = []; for (let i = 0; i < n; i++) if (isTest[i] && !ign[labels[i]]) testIdx.push(i);
    model.metricas = testIdx.length ? metrics(labels, pred, testIdx) : null;
    model.segundos = (Date.now() - t0) / 1000;
    return { model, pred, isTest };
  }
  function apply(D, hag, model, opts, prog) {
    const fe = features(D, hag, {}, prog);
    if (model.rasgos && model.rasgos.join() !== fe.nombres.join()) throw new Error('El modelo usa otros rasgos (' + model.rasgos.length + '): vuelve a entrenarlo con esta versión.');
    let r = predict(model, fe.F, fe.d, prog), cls = r.cls; if (!opts || opts.smooth !== false) cls = smooth(D.X, D.Y, D.Z, cls, 1);
    return { cls, conf: r.conf };
  }

  /* ---------- métricas ---------- */
  function metrics(ref, pred, idx) {
    const set = new Set(); const m = idx ? idx.length : ref.length;
    for (let k = 0; k < m; k++) { const i = idx ? idx[k] : k; set.add(ref[i]); set.add(pred[i]); }
    const cl = [...set].sort((a, b) => a - b), K = cl.length, pos = new Int32Array(256); cl.forEach((c, k) => pos[c] = k);
    const M = Array.from({ length: K }, () => new Array(K).fill(0)); let ok = 0;
    for (let k = 0; k < m; k++) { const i = idx ? idx[k] : k; M[pos[ref[i]]][pos[pred[i]]]++; if (ref[i] === pred[i]) ok++; }
    const por = cl.map((c, k) => { const tp = M[k][k]; let fp = 0, fn = 0; for (let j = 0; j < K; j++) { if (j !== k) { fp += M[j][k]; fn += M[k][j]; } } const P = tp + fp ? tp / (tp + fp) : 0, Rr = tp + fn ? tp / (tp + fn) : 0;
      return { clase: c, ref: tp + fn, pred: tp + fp, precision: P, exhaustividad: Rr, f1: P + Rr ? 2 * P * Rr / (P + Rr) : 0, iou: tp + fp + fn ? tp / (tp + fp + fn) : 0 }; });
    const pres = por.filter(q => q.ref > 0);
    return { clases: cl, matriz: M, por_clase: por, exactitud_global: ok / Math.max(1, m), miou: pres.reduce((s, q) => s + q.iou, 0) / Math.max(1, pres.length), macro_f1: pres.reduce((s, q) => s + q.f1, 0) / Math.max(1, pres.length), n: m };
  }

  const api = { features, trainForest, predict, smooth, train, apply, metrics, NOMBRES, ESCALAS };
  if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.GeoTraining = api;
})(typeof self !== 'undefined' ? self : this);
