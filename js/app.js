/* GeoIAN · Clasificador LiDAR v2 — interfaz
   Módulos: LiDAR aéreo · Batimetría · Terrestre/SLAM · segmentación · perfiles · geometrías · puente BIM · motor local GPU
   Autor: Ian Arias Carrasco (GeoIAN) · Licencia MIT */
import { createViewer } from './viewer3d.js';
import * as G from './exportgeo.js';
import * as PF from './perfil.js';

const $ = id => document.getElementById(id);
const LasIO = window.LasIO;
const fmtN = v => Number(v).toLocaleString('es-CL');
const fmtD = (v, d = 2) => Number(v).toLocaleString('es-CL', { minimumFractionDigits: d, maximumFractionDigits: d });

// ---------- Clases ASPRS (LAS 1.4 R15, incluido el perfil topobatimétrico) + clases de usuario
const CLS = {
  0: ['Creado, nunca clasificado', 'NC', '#9AA3AF'], 1: ['No clasificado', 'NOCLAS', '#5A6478'], 2: ['Suelo', 'SUELO', '#C2A27A'],
  3: ['Vegetación baja', 'VEG_BAJA', '#A8D86E'], 4: ['Vegetación media', 'VEG_MEDIA', '#4CAF50'], 5: ['Vegetación alta', 'VEG_ALTA', '#1E6B2E'],
  6: ['Edificación', 'EDIF', '#D9443A'], 7: ['Ruido bajo', 'RUIDO_BAJO', '#E040FB'], 8: ['Punto clave del modelo', 'CLAVE', '#FFB300'],
  9: ['Agua', 'AGUA', '#2F80ED'], 10: ['Vía férrea', 'FERROVIA', '#795548'], 11: ['Superficie de camino', 'VIA', '#455A64'],
  12: ['Traslape / reservado', 'TRASLAPE', '#B0BEC5'], 13: ['Protección de cable', 'CABLE_PROT', '#80DEEA'], 14: ['Conductor (cable)', 'CABLE', '#21A9D8'],
  15: ['Torre de transmisión', 'TORRE', '#E8772A'], 16: ['Conector de cable', 'CONECTOR', '#FF8A65'], 17: ['Tablero de puente', 'PUENTE', '#8D6E63'],
  18: ['Ruido alto', 'RUIDO_ALTO', '#E040FB'], 19: ['Estructura elevada / cielo', 'ELEVADA', '#F06292'], 20: ['Suelo ignorado', 'SUELO_IGN', '#D7CCC8'],
  40: ['Fondo batimétrico', 'FONDO', '#8E6C3A'], 41: ['Superficie de agua', 'LAMINA', '#4FC3F7'], 42: ['Superficie de agua derivada', 'LAMINA_DER', '#81D4FA'],
  43: ['Objeto sumergido', 'SUMERGIDO', '#FF7043'], 44: ['Objeto IHO S-57', 'IHO_S57', '#BA68C8'], 45: ['Sin fondo detectado', 'SIN_FONDO', '#90A4AE'],
  64: ['Poste / elemento vertical', 'POSTE', '#FFCA28'], 65: ['Muro / fachada', 'MURO', '#7E57C2']
};
const name = c => CLS[c] ? CLS[c][0] : 'Clase ' + c;
const code = c => CLS[c] ? CLS[c][1] : 'C' + c;
const hex = c => CLS[c] ? CLS[c][2] : '#' + ((c * 2654435761) >>> 8 & 0xFFFFFF).toString(16).padStart(6, '0');
const CODEMAP = {}; Object.keys(CLS).forEach(k => CODEMAP[CLS[k][1]] = +k);
const pack = (r, g, b) => (255 << 24 | b << 16 | g << 8 | r) >>> 0;
const hexPack = h => pack(parseInt(h.slice(1, 3), 16), parseInt(h.slice(3, 5), 16), parseInt(h.slice(5, 7), 16));
const CCOL = new Uint32Array(256); for (let c = 0; c < 256; c++) CCOL[c] = hexPack(hex(c));
const SEL = pack(255, 212, 0);
function lut(stops) { const L = new Uint32Array(256); for (let k = 0; k < 256; k++) { const t = k / 255; let a = stops[0], b = stops[stops.length - 1]; for (let s = 0; s < stops.length - 1; s++) if (t >= stops[s][0] && t <= stops[s + 1][0]) { a = stops[s]; b = stops[s + 1]; break; } const u = (t - a[0]) / ((b[0] - a[0]) || 1); L[k] = pack(...a[1].map((v, i) => Math.round(v + u * (b[1][i] - v)))); } return L; }
const ZST = [[0, [33, 102, 172]], [0.25, [33, 169, 216]], [0.5, [120, 198, 121]], [0.75, [253, 190, 70]], [1, [215, 48, 39]]];
const ZLUT = lut(ZST), HLUT = lut([[0, [194, 162, 122]], [0.15, [168, 216, 110]], [0.45, [76, 175, 80]], [0.75, [30, 107, 46]], [1, [217, 68, 58]]]), PLUT = lut([[0, [178, 235, 242]], [0.3, [79, 195, 247]], [0.65, [21, 101, 192]], [1, [13, 27, 82]]]);
const lutCss = st => 'linear-gradient(90deg,' + st.map(([t, c]) => 'rgb(' + c.join(',') + ') ' + (t * 100) + '%').join(',') + ')';
const RNCOL = { single: pack(90, 110, 140), first: pack(33, 169, 216), mid: pack(255, 213, 74), last: pack(232, 119, 42) };
const segCol = id => { if (!id) return pack(120, 128, 140); const h = (id * 137.508) % 360, s = 0.65, l = 0.55, k = n => (n + h / 30) % 12, a = s * Math.min(l, 1 - l), f = n => Math.round(255 * (l - a * Math.max(-1, Math.min(k(n) - 3, 9 - k(n), 1)))); return pack(f(0), f(8), f(4)); };

// ---------- Módulos
const MODS = {
  als: { demo: 'Cargar demo "Los Aromos" (aéreo)', desc: 'Avión o dron: ruido, suelo, vegetación por altura y edificación por planaridad.', seg: [6, 15, 14, 17, 5], ground: '2' },
  bati: { demo: 'Cargar demo "Laguna" (topobatimetría)', desc: 'Láser verde: lámina de agua (41), fondo (40), objetos sumergidos (43), isóbatas y cuerpos de agua.', seg: [6, 17, 43, 5], ground: '2,40' },
  tls: { demo: 'Cargar demo "Calle" (escaneo móvil / SLAM)', desc: 'TLS, MLS o mochila SLAM: filtro SOR, piso, muros, cielos, postes y vegetación por PCA local.', seg: [65, 64, 19, 5, 6], ground: '2' },
  red: { demo: 'Cargar demo "Línea 2×220 kV"', desc: 'Líneas eléctricas: torres (15), conductores (14), cable de guardia, flechas y distancias de seguridad a la vegetación.', seg: [6, 5], ground: '2' }
};
let mod = 'als';

// ---------- Estado
let D = null;            // nube: {n,X,Y,Z,C,I,RGB,RN,P,recs,headerBytes,evlr,meta,name,ref,refLabel}
let cls = null, hag = null, prof = null, water = null, ran = false, manual = 0, logLines = [];
let sel = null, selN = 0, undo = [];
let order = null, vis = {}; for (let c = 0; c < 256; c++) vis[c] = true;
let zlo = 0, zhi = 1, ilo = 0, ihi = 1, hagHi = 30, profHi = 10, zc0 = -Infinity, zc1 = Infinity, shade = null;
let seg = null, segs = [], feats = [];
let eje = null, ejeTmp = null, med = null, LP = null, pvi = [], secs = [], secK = 0, rasEdit = false;
let worker = null, busy = false, engine = null;
let red = null, plFeats = [], dist = null, conf = null, model = null, lastMetrics = null;
const PRM = { als: ['ruidoR', 'celda', 'dz', 'hBaja', 'hMedia', 'hAlta', 'edifH', 'edifR', 'edifRMS'], bati: ['bCelda', 'bTol', 'bProfMin', 'bDzFondo', 'bObjH'], tls: ['tSorK', 'tSorS', 'tCelda', 'tDz', 'tR', 'tPlan', 'tLin', 'tHTecho'] };
const DEF = { ruidoR: 3.0, celda: 10, dz: 0.5, hBaja: 0.2, hMedia: 1.0, hAlta: 3.0, edifH: 2.0, edifR: 2.5, edifRMS: 0.25, bCelda: 4, bTol: 0.15, bProfMin: 0.3, bDzFondo: 0.35, bObjH: 0.6, tSorK: 8, tSorS: 2.5, tCelda: 3, tDz: 0.15, tR: 0.35, tPlan: 0.45, tLin: 0.75, tHTecho: 2.2 };
function setDef() { Object.values(PRM).flat().forEach(k => $(k).value = DEF[k]); $('bNivel').value = ''; $('bRefr').checked = false; } setDef(); $('dflt').onclick = setDef;
const V = i => vis[cls[i]] && D.Z[i] >= zc0 && D.Z[i] <= zc1;

function toast(m, ms) { const d = $('msg'); d.textContent = m; d.style.display = 'block'; clearTimeout(d._t); d._t = setTimeout(() => d.style.display = 'none', ms || 2800); }
const stamp = () => new Date().toLocaleString('es-CL');
const addLog = s => logLines.push('[' + stamp() + '] ' + s);
function busyOn(t) { busy = true; $('pbar').hidden = false; $('ptxt').textContent = t; $('run').disabled = true; $('segRun').disabled = true; }
function busyOff() { busy = false; $('pbar').hidden = true; $('run').disabled = !D; const hasCls = !!(cls && cls.some(v => v > 1)); $('segRun').disabled = !D || !ran && !hasCls; $('redRun').disabled = !D || !hasCls; $('iaTrain').disabled = !D || !hasCls && !(D && D.ref); $('iaApply').disabled = !D || !model; $('evRun').disabled = !D || !D.ref; }

// ---------- Tema
(function () {
  let t = null; try { t = localStorage.getItem('geoian-theme'); } catch (e) {}
  if (!t) t = matchMedia('(prefers-color-scheme: dark)').matches ? 'dark' : 'light';
  document.documentElement.dataset.theme = t;
  $('theme').onclick = () => { const n = document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark'; document.documentElement.dataset.theme = n; try { localStorage.setItem('geoian-theme', n); } catch (e) {} v3.bg(); draw(); drawProf(); drawLong(); drawTrans(); };
})();

// ---------- Módulo
function setMod(m, silent) {
  mod = m; document.body.dataset.mod = m;
  document.querySelectorAll('.modbar [data-mod]').forEach(b => b.classList.toggle('on', b.dataset.mod === m));
  $('demo').textContent = MODS[m].demo; $('modDesc').textContent = MODS[m].desc; $('lGround').value = MODS[m].ground;
  try { history.replaceState(null, '', '#' + m); } catch (e) {}
  if (!silent && D) toast('Módulo ' + { als: 'LiDAR aéreo', bati: 'Batimetría', tls: 'Terrestre / SLAM', red: 'Red eléctrica' }[m] + ': ajusta los parámetros y ejecuta la clasificación');
}
document.querySelectorAll('.modbar [data-mod]').forEach(b => b.onclick = () => setMod(b.dataset.mod));

// ---------- Worker y motor local
function getWorker() { if (!worker) worker = new Worker('js/worker.js'); return worker; }
function runWorker(msg, transfer) {
  return new Promise((res, rej) => {
    const w = getWorker();
    w.onmessage = ev => { const m = ev.data; if (m.type === 'progress') $('ptxt').textContent = m.msg; else if (m.type === 'error') rej(new Error(m.msg)); else res(m); };
    w.onerror = e => rej(new Error(e.message || 'Error en el proceso de fondo'));
    w.postMessage(msg, transfer || []);
  });
}
const isLocal = /^(localhost|127\.0\.0\.1|\[::1\])$/.test(location.hostname);
async function detectEngine() {
  if (!isLocal) return;
  try {
    const ctl = new AbortController(); setTimeout(() => ctl.abort(), 2500);
    const r = await fetch('/api/estado', { cache: 'no-store', signal: ctl.signal }); if (!r.ok) return;
    engine = await r.json();
    const e = $('engine'); e.textContent = 'Motor local · ' + (engine.gpu ? 'GPU ' + engine.dispositivo : 'CPU') + ' (' + engine.backend + ')'; e.classList.toggle('gpu', !!engine.gpu);
    $('gpuRow').hidden = false; $('gpuRow').querySelector('input').nextSibling.textContent = ' Procesar con el motor local (' + (engine.gpu ? 'GPU' : 'CPU') + ')';
    if (+$('maxPts').value <= 3e6) $('maxPts').value = engine.max_pts || 20000000;
  } catch (e) { /* sin motor local: se usa el navegador */ }
}
async function runLocal(mode, prm) {
  const n = D.n, body = new Float64Array(3 * n); body.set(D.X, 0); body.set(D.Y, n); body.set(D.Z, 2 * n);
  $('ptxt').textContent = 'Enviando ' + fmtN(n) + ' puntos al motor local…';
  const r = await fetch('/api/clasificar?modo=' + mode + '&prm=' + encodeURIComponent(JSON.stringify(prm)), { method: 'POST', body: body.buffer, headers: { 'Content-Type': 'application/octet-stream' } });
  if (!r.ok) throw new Error('Motor local: ' + (await r.text()).slice(0, 300));
  const buf = await r.arrayBuffer(), dv = new DataView(buf), jl = dv.getUint32(0, true), meta = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, 4, jl)));
  let o = 4 + jl; o += (8 - o % 8) % 8;
  const c = new Uint8Array(buf.slice(o, o + n)); o += n; o += (4 - o % 4) % 4;
  const h = new Float32Array(buf.slice(o, o + 4 * n)); o += 4 * n;
  const p = meta.prof ? new Float32Array(buf.slice(o, o + 4 * n)) : null; if (p) o += 4 * n;
  const zn = meta.znew ? new Float64Array(buf.slice(o + ((8 - o % 8) % 8), o + ((8 - o % 8) % 8) + 8 * n)) : null;
  return { cls: c, hag: h, prof: p, Znew: zn, water: meta.water ? Object.assign(meta.water, { z: Float32Array.from(meta.water.z, v => v === null ? NaN : v) }) : null, log: meta.log, secs: meta.secs };
}

// ---------- Carga de datos
async function loadFile(file) {
  if (busy) return;
  const nm = file.name;
  busyOn('Leyendo ' + nm + '…');
  try {
    const buf = await file.arrayBuffer();
    const isLas = String.fromCharCode(...new Uint8Array(buf, 0, Math.min(4, buf.byteLength))) === 'LASF';
    const m = await runWorker({ type: 'load', buffer: buf, name: nm, isLas, maxPts: +$('maxPts').value || 3e6, layout: $('layout').value, codeMap: CODEMAP }, [buf]);
    const d = m.data; d.name = nm.replace(/\.[^.]+$/, '');
    const hasCls = (() => { for (let i = 0; i < d.n; i++) if (d.C[i] > 1) return true; return false; })();
    d.ref = hasCls ? d.C : null; d.refLabel = 'Coincidencia con la clasificación original del archivo';
    setData(d, $('keepCls').checked && hasCls ? d.C.slice() : new Uint8Array(d.n));
    const mt = d.meta;
    $('finfo').textContent = nm + '\n' + (mt.source === 'TXT' ? 'Texto · columnas ' + mt.layout + ' · separador ' + mt.delim + (mt.bad ? ' · ' + fmtN(mt.bad) + ' líneas omitidas' : '') : mt.source + ' ' + mt.version + ' · formato de punto ' + mt.fmt + (mt.hasRGB ? ' · RGB' : '')) +
      '\nPuntos: ' + fmtN(d.n) + (mt.stride > 1 ? ' (de ' + fmtN(mt.total) + ', 1 de cada ' + mt.stride + ')' : '') +
      '\nCRS: ' + (mt.epsg ? 'EPSG:' + mt.epsg : 'no declarado') + '\nZ: ' + mt.bounds[2].toFixed(2) + ' a ' + mt.bounds[5].toFixed(2) + (mt.feet ? ' pies\n⚠ Coordenadas en pies: los parámetros están en metros (multiplícalos por 3,28).' : ' m');
    if (mt.stride > 1) toast('Nube submuestreada: se cargó 1 de cada ' + mt.stride + ' puntos. Ajusta el máximo en "Opciones de lectura".', 5000);
    addLog('ABIERTO ' + nm + ' (' + d.n + ' puntos' + (mt.stride > 1 ? ', submuestreo 1/' + mt.stride : '') + ')');
  } catch (e) { toast('No se pudo leer el archivo: ' + e.message, 6000); $('log').textContent = 'Error: ' + e.message; }
  busyOff();
}
async function loadDemo() {
  if (busy) return;
  busyOn('Preparando demo…');
  try {
    let d;
    if (mod === 'als') {
      const j = await (await fetch('data/los-aromos.json')).json(); const n = j.E.length;
      d = { n, X: Float64Array.from(j.E), Y: Float64Array.from(j.N), Z: Float64Array.from(j.Z), C: Uint8Array.from(j.C), meta: { source: 'DEMO', total: n, stride: 1, n, epsg: j.epsg, hasRGB: false, hasI: false }, name: 'LosAromos', P0: j.P0, nombre: j.nombre };
    } else {
      await new Promise(r => setTimeout(r, 30));
      const A = await analysisLib(); const j = mod === 'bati' ? A.demoBathy() : mod === 'red' ? window.GeoPowerline.demo() : A.demoTLS(); const n = j.X.length;
      d = { n, X: j.X, Y: j.Y, Z: j.Z, C: j.C, meta: { source: 'DEMO', total: n, stride: 1, n, epsg: j.epsg, hasRGB: false, hasI: false }, name: { bati: 'Laguna', red: 'Linea220kV', tls: 'Calle' }[mod], nombre: j.nombre };
    }
    Object.assign(d, { I: null, RGB: null, RN: null, P: null, recs: null, headerBytes: null, evlr: null, epsg: d.meta.epsg, ref: d.C, refLabel: 'Concordancia con la nube de referencia (verdad de terreno de la demo)' });
    setData(d, new Uint8Array(d.n));
    $('finfo').textContent = 'Demo: ' + d.nombre + '\nPuntos: ' + fmtN(d.n) + ' · todos sin clasificar (NC)\nCRS: SIRGAS-Chile 2002 / UTM 19S (EPSG:5361)\nModo práctica: tu resultado se compara con la referencia.';
    addLog('ABIERTO demo ' + d.nombre + ' (' + d.n + ' puntos)');
  } catch (e) { toast('No se pudo cargar la demo: ' + e.message, 5000); console.error(e); }
  busyOff();
}
let _A = null; async function analysisLib() { // carga perezosa de analysis.js en el hilo principal (demos)
  if (_A) return _A;
  await new Promise((res, rej) => { for (const f of ['js/classify.js', 'js/analysis.js', 'js/powerline.js']) { if (document.querySelector('script[src="' + f + '"]')) continue; const s = document.createElement('script'); s.src = f; s.async = false; s.onload = () => { if (f.endsWith('powerline.js')) res(); }; s.onerror = rej; document.head.appendChild(s); } if (window.GeoPowerline) res(); });
  return (_A = window.GeoAnalysis);
}
function setData(d, c) {
  D = d; cls = c; hag = null; prof = null; water = null; ran = false; manual = 0; undo = []; logLines = []; shade = null;
  seg = null; segs = []; feats = []; red = null; plFeats = []; dist = null; conf = null; lastMetrics = null; $('redSum').innerHTML = ''; $('redList').innerHTML = ''; $('evBox').innerHTML = ''; $('redCsv').disabled = true; $('evCsv').disabled = true; eje = null; ejeTmp = null; med = null; LP = null; pvi = []; secs = []; secK = 0;
  sel = new Uint8Array(d.n); selN = 0;
  computeOrder();
  if (d.I) { const s = Array.from(d.I.filter((_, i) => i % Math.max(1, Math.floor(d.n / 50000)) === 0)).sort((a, b) => a - b); ilo = s[Math.floor(s.length * 0.02)] || 0; ihi = s[Math.floor(s.length * 0.98)] || 1; if (ihi <= ilo) ihi = ilo + 1; }
  $('colorBy').value = d.RGB && !cls.some(v => v > 1) ? 'rgb' : (cls.some(v => v > 1) ? 'c' : 'z');
  const dis = { i: !d.I, rgb: !d.RGB, rn: !d.RN, hag: true, prof: true, seg: true, dist: true, conf: true }; Object.entries(dis).forEach(([k, v]) => $('colorBy').querySelector('[value=' + k + ']').disabled = v);
  for (let k = 0; k < 256; k++) vis[k] = true;
  sec = null; secTmp = []; setTool('nav'); zReset(true);
  $('run').disabled = false; $('segClear').disabled = true; $('log').textContent = 'Lista para clasificar. Ajusta parámetros y presiona "Ejecutar clasificación".';
  $('segSum').innerHTML = ''; $('objList').innerHTML = '';
  fillSel(); buildLeg(); buildLayers(); fit();
  // parámetros de segmentación según la densidad de la nube
  $('segR').value = Math.max(mod === 'tls' ? 0.5 : 1, Math.round(spacing * 2.5 * 4) / 4); $('segMin').value = spacing > 1 ? 8 : spacing > 0.4 ? 15 : 25; $('footCell').value = Math.max(0.5, Math.round(spacing * 1.5 * 4) / 4); $('segCelda').value = Math.max(0.75, Math.round(spacing * 4) / 4); drawProf(); drawLong(); drawTrans(); updSel(); set3D('all'); upd3DLines(); ramp();
}
function computeOrder() {
  const n = D.n; order = new Uint32Array(n); for (let i = 0; i < n; i++) order[i] = i;
  order.sort((a, b) => D.Z[a] - D.Z[b]);
  zlo = D.Z[order[Math.floor(n * 0.01)]]; zhi = D.Z[order[Math.min(n - 1, Math.floor(n * 0.99))]]; if (zhi <= zlo) zhi = zlo + 1;
  D.meta.bounds = null; bounds();
}

// ---------- Leyenda, conteo, concordancia
function counts() { const c = new Float64Array(256); for (let i = 0; i < D.n; i++) c[cls[i]]++; return c; }
function buildLeg() {
  if (!D) { $('leg').innerHTML = ''; $('tcnt').innerHTML = ''; return; }
  const cnt = counts(); const present = []; for (let c = 0; c < 256; c++) if (cnt[c]) present.push(c);
  $('leg').innerHTML = present.map(c => '<label title="' + name(c) + '"><input type="checkbox" data-c="' + c + '"' + (vis[c] ? ' checked' : '') + '><span class="sw" style="background:' + hex(c) + '"></span>' + c + ' ' + code(c) + '</label>').join('') +
    '<span class="lk" id="lkAll">todas</span><span class="lk" id="lkNone">ninguna</span>';
  $('leg').querySelectorAll('input').forEach(el => el.onchange = () => { vis[+el.dataset.c] = el.checked; redrawAll(true); });
  $('lkAll').onclick = () => { for (let k = 0; k < 256; k++) vis[k] = true; buildLeg(); redrawAll(true); };
  $('lkNone').onclick = () => { for (let k = 0; k < 256; k++) vis[k] = false; buildLeg(); redrawAll(true); };
  $('tcnt').innerHTML = present.map(c => '<tr><td><span class="sw" style="background:' + hex(c) + '"></span>' + c + ' · ' + name(c) + '</td><td>' + code(c) + '</td><td class="n">' + fmtN(cnt[c]) + '</td></tr>').join('') +
    '<tr><td><b>Total</b></td><td></td><td class="n"><b>' + fmtN(D.n) + '</b></td></tr>';
  if (D.ref && (ran || D.ref !== D.C || manual)) {
    let ok = 0; const M = new Map();
    for (let i = 0; i < D.n; i++) { if (D.ref[i] === cls[i]) ok++; else { const k = D.ref[i] * 256 + cls[i]; M.set(k, (M.get(k) || 0) + 1); } }
    const top = [...M.entries()].sort((a, b) => b[1] - a[1]).slice(0, 8);
    $('accbox').innerHTML = '<div style="margin-top:10px;font-size:12.5px">' + D.refLabel + '</div><div class="big">' + fmtD(100 * ok / D.n) + ' %</div>' +
      (top.length ? '<table style="margin-top:6px"><thead><tr><th>' + (D.meta.source === 'DEMO' ? 'Debería ser' : 'Original') + '</th><th>Quedó como</th><th class="r">Pts</th></tr></thead><tbody>' + top.map(([k, v]) => '<tr><td>' + code(k >> 8) + '</td><td>' + code(k & 255) + '</td><td class="n">' + fmtN(v) + '</td></tr>').join('') + '</tbody></table>' : '');
  } else $('accbox').innerHTML = '';
}
function fillSel() {
  const o = c => '<option value="' + c + '">' + c + ' ' + code(c) + '</option>';
  const list = Object.keys(CLS).map(Number).filter(c => c !== 0);
  $('from').innerHTML = '<option value="-1">Todas</option>' + o(0) + list.map(o).join('');
  $('to').innerHTML = list.map(o).join(''); $('to').value = 2;
}

// ---------- Color de un punto
function colorOf(i) {
  if (sel[i]) return SEL;
  const m = $('colorBy').value;
  if (m === 'z' || m === 'sh') { let t = (D.Z[i] - zlo) / (zhi - zlo); t = t < 0 ? 0 : t > 1 ? 1 : t; const c = ZLUT[(t * 255) | 0]; if (m === 'z' || !shade) return c; const s = shade[i]; return pack((c & 255) * s, ((c >> 8) & 255) * s, ((c >> 16) & 255) * s); }
  if (m === 'i' && D.I) { let t = (D.I[i] - ilo) / (ihi - ilo); t = t < 0 ? 0 : t > 1 ? 1 : t; const g = (30 + t * 225) | 0; return pack(g, g, g); }
  if (m === 'rgb' && D.RGB) return pack(D.RGB[3 * i], D.RGB[3 * i + 1], D.RGB[3 * i + 2]);
  if (m === 'rn' && D.RN) { const r = D.RN[i] & 15, nr = D.RN[i] >> 4; return nr <= 1 ? RNCOL.single : r === 1 ? RNCOL.first : r >= nr ? RNCOL.last : RNCOL.mid; }
  if (m === 'hag' && hag) { let t = hag[i] / hagHi; t = t < 0 ? 0 : t > 1 ? 1 : t; return HLUT[(t * 255) | 0]; }
  if (m === 'prof' && prof) { const p = prof[i]; if (!(p > 0)) return isNaN(p) ? pack(200, 200, 200) : PLUT[0]; let t = p / profHi; t = t > 1 ? 1 : t; return PLUT[(t * 255) | 0]; }
  if (m === 'seg' && seg) return segCol(seg[i]);
  if (m === 'dist' && dist) { const c = cls[i]; if (c === 14 || c === 13 || c === 15) return CCOL[c]; const v = dist[i]; if (!(v >= 0)) return pack(150, 158, 170); const d1 = +$('pDist1').value, d2 = +$('pDist2').value; return v < d1 ? pack(255, 77, 94) : v < d2 ? pack(255, 159, 67) : v < 2 * d2 ? pack(255, 213, 74) : pack(120, 198, 121); }
  if (m === 'conf' && conf) { let t = (conf[i] - 0.4) / 0.6; t = t < 0 ? 0 : t > 1 ? 1 : t; return pack(Math.round(255 * (1 - t)), Math.round(80 + 140 * t), 70); }
  return CCOL[cls[i]];
}
function ramp() {
  const m = $('colorBy').value, el = $('rampLeg'); const r = { z: [ZST, fmtD(zlo, 1), fmtD(zhi, 1) + ' m'], sh: [ZST, fmtD(zlo, 1), fmtD(zhi, 1) + ' m'], hag: [[[0, [194, 162, 122]], [0.15, [168, 216, 110]], [0.45, [76, 175, 80]], [0.75, [30, 107, 46]], [1, [217, 68, 58]]], '0', fmtD(hagHi, 0) + ' m s/suelo'], prof: [[[0, [178, 235, 242]], [0.3, [79, 195, 247]], [0.65, [21, 101, 192]], [1, [13, 27, 82]]], '0', fmtD(profHi, 1) + ' m prof.'] }[m];
  if (m === 'dist') { el.hidden = false; el.innerHTML = [['255,77,94', '< ' + $('pDist1').value + ' m crítico'], ['255,159,67', '< ' + $('pDist2').value + ' m alerta'], ['255,213,74', '< ' + (2 * $('pDist2').value) + ' m'], ['120,198,121', 'seguro']].map(([c, t]) => '<span class="sw" style="background:rgb(' + c + ')"></span>' + t).join(' '); return; }
  if (m === 'conf') { el.hidden = false; el.innerHTML = 'baja <i style="background:linear-gradient(90deg,rgb(255,80,70),rgb(128,150,70),rgb(0,220,70))"></i> alta confianza'; return; }
  if (m === 'rn') { el.hidden = false; el.innerHTML = ['single:Único', 'first:Primero', 'mid:Intermedio', 'last:Último'].map(s => { const [k, t] = s.split(':'), c = RNCOL[k]; return '<span class="sw" style="background:rgb(' + (c & 255) + ',' + (c >> 8 & 255) + ',' + (c >> 16 & 255) + ')"></span>' + t; }).join(' '); return; }
  if (!r) { el.hidden = true; return; }
  el.hidden = false; el.innerHTML = r[1] + ' <i style="background:' + lutCss(r[0]) + '"></i> ' + r[2];
}
function computeShade() { // sombreado de colinas (Horn) sobre un MDS rápido para "Cota sombreada"
  const b = D.meta.bounds, cs = Math.max(0.25, spacing * 1.5), W = Math.floor((b[3] - b[0]) / cs) + 1, H = Math.floor((b[4] - b[1]) / cs) + 1;
  if (W * H > 8e6) { shade = null; return; }
  const z = new Float32Array(W * H).fill(NaN), cell = new Int32Array(D.n);
  for (let i = 0; i < D.n; i++) { const c = cls[i]; if (c === 7 || c === 18) { cell[i] = -1; continue; } const k = Math.min(W - 1, Math.floor((D.X[i] - b[0]) / cs)) + W * Math.min(H - 1, Math.floor((D.Y[i] - b[1]) / cs)); cell[i] = k; if (!(z[k] >= D.Z[i])) z[k] = D.Z[i]; }
  const zz = (x, y) => { x = Math.max(0, Math.min(W - 1, x)); y = Math.max(0, Math.min(H - 1, y)); const v = z[x + W * y]; return isFinite(v) ? v : NaN; };
  const hs = new Float32Array(W * H), az = 315 * Math.PI / 180, alt = 45 * Math.PI / 180;
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    const c = zz(x, y); if (!isFinite(c)) { hs[x + W * y] = 1; continue; } const g = (dx, dy) => { const v = zz(x + dx, y + dy); return isFinite(v) ? v : c; };
    const dzdx = ((g(1, 1) + 2 * g(1, 0) + g(1, -1)) - (g(-1, 1) + 2 * g(-1, 0) + g(-1, -1))) / (8 * cs), dzdy = ((g(-1, 1) + 2 * g(0, 1) + g(1, 1)) - (g(-1, -1) + 2 * g(0, -1) + g(1, -1))) / (8 * cs);
    const sl = Math.atan(Math.hypot(dzdx, dzdy)), asp = Math.atan2(dzdy, -dzdx);
    hs[x + W * y] = Math.max(0.25, Math.min(1.15, Math.cos(alt) * Math.cos(sl) + Math.sin(alt) * Math.sin(sl) * Math.cos(az - Math.PI / 2 - asp)));
  }
  shade = new Float32Array(D.n); for (let i = 0; i < D.n; i++) shade[i] = cell[i] >= 0 ? Math.min(1, hs[cell[i]]) : 1;
}

// ---------- Planta
const cv = $('plan'), cx = cv.getContext('2d'), pv = $('prof'), px = pv.getContext('2d');
let view = { s: 1, ox: 0, oy: 0 }, tool = 'nav', sec = null, secTmp = [], drag = null, lasso = null, dpr = window.devicePixelRatio || 1, cut = null;
let spacing = 1;
function size(c) { const r = c.getBoundingClientRect(); const w = Math.max(10, Math.round(r.width * dpr)), h = Math.max(10, Math.round(r.height * dpr)); if (c.width !== w || c.height !== h) { c.width = w; c.height = h; } }
function fit() {
  size(cv); if (!D) { draw(); return; }
  const b = D.meta.bounds || bounds(); const w = cv.width, h = cv.height;
  const dx = Math.max(1, b[3] - b[0]), dy = Math.max(1, b[4] - b[1]);
  const s = Math.min(w / dx, h / dy) * 0.94;
  view = { s, ox: w / 2 - s * (b[0] + b[3]) / 2, oy: h / 2 + s * (b[1] + b[4]) / 2 };
  spacing = Math.sqrt(dx * dy / D.n);
  draw();
}
function zoomTo(x0, y0, x1, y1) { size(cv); const w = cv.width, h = cv.height, dx = Math.max(2, x1 - x0), dy = Math.max(2, y1 - y0), s = Math.min(w / dx, h / dy) * 0.7; view = { s, ox: w / 2 - s * (x0 + x1) / 2, oy: h / 2 + s * (y0 + y1) / 2 }; draw(); }
function bounds() { let x0 = Infinity, y0 = Infinity, z0 = Infinity, x1 = -Infinity, y1 = -Infinity, z1 = -Infinity; for (let i = 0; i < D.n; i++) { if (D.X[i] < x0) x0 = D.X[i]; if (D.X[i] > x1) x1 = D.X[i]; if (D.Y[i] < y0) y0 = D.Y[i]; if (D.Y[i] > y1) y1 = D.Y[i]; if (D.Z[i] < z0) z0 = D.Z[i]; if (D.Z[i] > z1) z1 = D.Z[i]; } D.meta.bounds = [x0, y0, z0, x1, y1, z1]; return D.meta.bounds; }
const W2S = (e, n) => [view.ox + view.s * e, view.oy - view.s * n], S2W = (x, y) => [(x - view.ox) / view.s, (view.oy - y) / view.s];
const css = v => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
let raf = 0; function draw() { if (!raf) raf = requestAnimationFrame(() => { raf = 0; drawNow(); }); }
function drawNow() {
  size(cv); const w = cv.width, h = cv.height;
  const img = cx.createImageData(w, h), B = new Uint32Array(img.data.buffer);
  const bgc = css('--cv') || '#F7F9FB'; B.fill(hexPack(bgc.length === 7 ? bgc : '#F7F9FB'));
  if (D) {
    const ps = +$('psize').value;
    const r = ps || Math.max(1, Math.min(4, Math.round(view.s * spacing * 0.9)));
    const s = view.s, ox = view.ox, oy = view.oy, n = D.n;
    const paint = (i, c, rr) => {
      const x = (ox + s * D.X[i]) | 0, y = (oy - s * D.Y[i]) | 0;
      if (x < -rr || y < -rr || x >= w + rr || y >= h + rr) return;
      if (rr === 1) { if (x >= 0 && y >= 0 && x < w && y < h) B[y * w + x] = c; return; }
      const a = rr >> 1, xa = Math.max(0, x - a), xb = Math.min(w - 1, x - a + rr - 1), ya = Math.max(0, y - a), yb = Math.min(h - 1, y - a + rr - 1);
      for (let yy = ya; yy <= yb; yy++) for (let xx = xa; xx <= xb; xx++) B[yy * w + xx] = c;
    };
    for (let k = 0; k < n; k++) { const i = order[k]; if (!V(i) || sel[i]) continue; const c = cls[i]; paint(i, colorOf(i), (c === 7 || c === 18) ? Math.max(3, r * 2) : r); }
    if (selN) for (let k = 0; k < n; k++) { const i = order[k]; if (sel[i] && V(i)) paint(i, SEL, r + 1); }
  }
  cx.putImageData(img, 0, 0);
  const AM = '#E8772A';
  // geometrías de la segmentación
  if (D && $('showGeo').checked && feats.length) {
    cx.lineWidth = 1.4 * dpr;
    for (const f of feats) {
      const g = f.geom;
      if (g.type === 'Polygon') { cx.strokeStyle = f.layer === 'EDIFICACIONES' ? '#ff5a4f' : f.layer === 'CUERPOS_AGUA' ? '#1e88e5' : f.layer.startsWith('ARBOLES') ? '#2e7d32' : '#ab47bc'; cx.beginPath(); g.coords[0].forEach((p, j) => { const [x, y] = W2S(p[0], p[1]); j ? cx.lineTo(x, y) : cx.moveTo(x, y); }); cx.closePath(); cx.stroke(); }
      else if (g.type === 'LineString') { cx.strokeStyle = f.layer === 'CABLES' ? '#21A9D8' : '#7E57C2'; cx.lineWidth = 2.5 * dpr; cx.beginPath(); g.coords.forEach((p, j) => { const [x, y] = W2S(p[0], p[1]); j ? cx.lineTo(x, y) : cx.moveTo(x, y); }); cx.stroke(); cx.lineWidth = 1.4 * dpr; }
      else if (f.layer === 'POSTES' || f.layer === 'TORRES') { const [x, y] = W2S(g.coords[0], g.coords[1]); cx.fillStyle = '#FFCA28'; cx.strokeStyle = '#5d4300'; cx.beginPath(); cx.arc(x, y, 4 * dpr, 0, 7); cx.fill(); cx.stroke(); }
      else if (f.layer === 'ARBOLES_CIMA') { const [x, y] = W2S(g.coords[0], g.coords[1]); cx.fillStyle = '#1b5e20'; cx.beginPath(); cx.moveTo(x, y - 4 * dpr); cx.lineTo(x + 3.5 * dpr, y + 3 * dpr); cx.lineTo(x - 3.5 * dpr, y + 3 * dpr); cx.fill(); }
    }
  }
  if (D && $('showGeo').checked && plFeats.length) {
    for (const f of plFeats) {
      const g = f.geom;
      if (g.type === 'LineString') { cx.strokeStyle = f.layer === 'CABLES_GUARDIA' ? '#80DEEA' : '#21A9D8'; cx.lineWidth = 1.6 * dpr; cx.beginPath(); g.coords.forEach((p, j) => { const [x, y] = W2S(p[0], p[1]); j ? cx.lineTo(x, y) : cx.moveTo(x, y); }); cx.stroke(); }
      else if (f.layer === 'TORRES') { const [x, y] = W2S(g.coords[0], g.coords[1]); cx.fillStyle = '#E8772A'; cx.strokeStyle = '#fff'; cx.lineWidth = 1.5 * dpr; cx.fillRect(x - 5 * dpr, y - 5 * dpr, 10 * dpr, 10 * dpr); cx.strokeRect(x - 5 * dpr, y - 5 * dpr, 10 * dpr, 10 * dpr); cx.fillStyle = css('--txt'); cx.font = 'bold ' + (10.5 * dpr) + 'px Arial'; cx.fillText('T' + f.props.id, x + 7 * dpr, y - 6 * dpr); }
      else if (f.layer === 'PELIGROS') { const [x, y] = W2S(g.coords[0], g.coords[1]); cx.strokeStyle = f.props.nivel === 'Crítico' ? '#ff4d5e' : '#ff9f43'; cx.lineWidth = 2.5 * dpr; cx.beginPath(); cx.arc(x, y, 9 * dpr, 0, 7); cx.stroke(); cx.fillStyle = cx.strokeStyle; cx.font = 'bold ' + (10 * dpr) + 'px Arial'; cx.fillText(fmtD(f.props.dist_min, 1) + ' m', x + 11 * dpr, y + 4 * dpr); }
    }
  }
  if (sec) {
    const L = Math.hypot(sec.b[0] - sec.a[0], sec.b[1] - sec.a[1]) || 1, ux = (sec.b[0] - sec.a[0]) / L, uy = (sec.b[1] - sec.a[1]) / L, hw = +$('pw').value / 2;
    cx.strokeStyle = AM; cx.lineWidth = 2 * dpr; cx.beginPath();
    [[-1, 1], [1, 1], [1, -1], [-1, -1]].forEach(([k, m], j) => { const e = (k < 0 ? sec.a[0] : sec.b[0]) - uy * hw * m, nn = (k < 0 ? sec.a[1] : sec.b[1]) + ux * hw * m; const [x, y] = W2S(e, nn); j ? cx.lineTo(x, y) : cx.moveTo(x, y); });
    cx.closePath(); cx.stroke();
    const [ax, ay] = W2S(sec.a[0], sec.a[1]), [bx, by] = W2S(sec.b[0], sec.b[1]);
    cx.fillStyle = AM; cx.font = 'bold ' + (13 * dpr) + 'px Arial'; cx.fillText('A', ax + 5 * dpr, ay - 5 * dpr); cx.fillText('B', bx + 5 * dpr, by - 5 * dpr);
  }
  if (secTmp.length === 1) { const [x, y] = W2S(secTmp[0][0], secTmp[0][1]); cx.fillStyle = AM; cx.beginPath(); cx.arc(x, y, 4 * dpr, 0, 7); cx.fill(); }
  // eje longitudinal con kilometraje
  const ev = eje ? eje.v : ejeTmp;
  if (ev && ev.length) {
    cx.strokeStyle = '#1f5fa8'; cx.lineWidth = 3 * dpr; cx.beginPath(); ev.forEach((p, j) => { const [x, y] = W2S(p[0], p[1]); j ? cx.lineTo(x, y) : cx.moveTo(x, y); }); cx.stroke();
    cx.strokeStyle = '#fff'; cx.lineWidth = 1 * dpr; cx.stroke();
    ev.forEach(p => { const [x, y] = W2S(p[0], p[1]); cx.fillStyle = '#1f5fa8'; cx.beginPath(); cx.arc(x, y, 4 * dpr, 0, 7); cx.fill(); });
    if (eje && $('showGeo').checked) {
      const hw = +$('lW').value / 2; cx.strokeStyle = 'rgba(31,95,168,.55)'; cx.setLineDash([5, 4]); cx.lineWidth = 1 * dpr;
      for (const sgn of [1, -1]) { cx.beginPath(); for (let s = 0; s <= eje.L; s += Math.max(0.5, eje.L / 200)) { const p = eje.at(s), [x, y] = W2S(p.x - p.uy * hw * sgn, p.y + p.ux * hw * sgn); s ? cx.lineTo(x, y) : cx.moveTo(x, y); } cx.stroke(); }
      cx.setLineDash([]);
      const step = niceStep(eje.L / Math.max(2, (eje.L * view.s) / (90 * dpr)));
      cx.font = (10.5 * dpr) + 'px Arial'; cx.fillStyle = css('--txt'); cx.strokeStyle = '#1f5fa8';
      for (let s = 0; s <= eje.L + 1e-6; s += step) { const p = eje.at(s), [x, y] = W2S(p.x, p.y), nx = -p.uy, ny = p.ux; cx.beginPath(); cx.moveTo(x - nx * 6 * dpr, y + ny * 6 * dpr); cx.lineTo(x + nx * 6 * dpr, y - ny * 6 * dpr); cx.stroke(); cx.fillText(PF.km(s), x + nx * 9 * dpr, y - ny * 9 * dpr); }
    }
  }
  // perfiles transversales
  if (secs.length && $('showGeo').checked) secs.forEach((c, k) => {
    const h2 = +$('tHalf').value, [x0, y0] = W2S(c.x - c.nx * h2, c.y - c.ny * h2), [x1, y1] = W2S(c.x + c.nx * h2, c.y + c.ny * h2);
    cx.strokeStyle = k === secK ? AM : 'rgba(33,169,216,.8)'; cx.lineWidth = (k === secK ? 2.5 : 1.2) * dpr; cx.beginPath(); cx.moveTo(x0, y0); cx.lineTo(x1, y1); cx.stroke();
  });
  // medición
  if (med && med.pts.length) {
    cx.strokeStyle = '#ffd54a'; cx.fillStyle = 'rgba(255,213,74,.18)'; cx.lineWidth = 2 * dpr; cx.beginPath(); med.pts.forEach((p, j) => { const [x, y] = W2S(p[0], p[1]); j ? cx.lineTo(x, y) : cx.moveTo(x, y); }); if (med.closed) { cx.closePath(); cx.fill(); } cx.stroke();
    med.pts.forEach(p => { const [x, y] = W2S(p[0], p[1]); cx.fillStyle = '#ffd54a'; cx.beginPath(); cx.arc(x, y, 3.5 * dpr, 0, 7); cx.fill(); });
  }
  if (drag && drag.rect && drag.cv === cv) { cx.strokeStyle = AM; cx.lineWidth = 1.5 * dpr; cx.setLineDash([6, 4]); cx.strokeRect(drag.x0, drag.y0, drag.x1 - drag.x0, drag.y1 - drag.y0); cx.setLineDash([]); }
  if (lasso && lasso.length > 1) { cx.strokeStyle = AM; cx.lineWidth = 1.5 * dpr; cx.setLineDash([6, 4]); cx.beginPath(); lasso.forEach(([x, y], j) => j ? cx.lineTo(x, y) : cx.moveTo(x, y)); cx.closePath(); cx.stroke(); cx.setLineDash([]); }
  if (D) {
    const m = [0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000].find(v => v * view.s > 80 * dpr) || 5000;
    cx.fillStyle = css('--txt') || '#1B2A4A'; cx.fillRect(14 * dpr, h - 16 * dpr, m * view.s, 3 * dpr); cx.font = (11 * dpr) + 'px Arial'; cx.fillText(m + ' m', 14 * dpr, h - 22 * dpr);
    cx.font = 'bold ' + (12 * dpr) + 'px Arial'; cx.fillText('N ↑', w - 36 * dpr, 22 * dpr);
  } else { cx.fillStyle = css('--muted'); cx.font = (13 * dpr) + 'px Arial'; cx.fillText('Carga un archivo LAS/LAZ/XYZ o la demo del módulo para comenzar.', 18 * dpr, 30 * dpr); }
}
const niceStep = v => { const p = Math.pow(10, Math.floor(Math.log10(Math.max(v, 1e-6)))); for (const m of [1, 2, 2.5, 5, 10]) if (m * p >= v) return m * p; return 10 * p; };
function evXY(c, ev) { const r = c.getBoundingClientRect(); return [(ev.clientX - r.left) * dpr, (ev.clientY - r.top) * dpr]; }
const HINT = { nav: 'Rueda = zoom · arrastrar = mover · clic = seleccionar un punto (Shift = sumar)', prof: 'Clic en el punto A y luego en el punto B del corte', eje: 'Clic en cada vértice del eje · doble clic o Enter = terminar · Esc = cancelar', med: 'Clic en cada vértice · doble clic = cerrar el área · Esc = borrar', rect: 'Arrastra un rectángulo para seleccionar (Shift = sumar a la selección)', lasso: 'Dibuja el contorno a mano alzada (Shift = sumar a la selección)' };
const TOOLS = { nav: 'tNav', prof: 'tProf', eje: 'tEje', med: 'tMed', rect: 'tRect', lasso: 'tLasso' };
function setTool(t) { tool = t; Object.values(TOOLS).forEach(id => $(id).classList.remove('on')); $(TOOLS[t]).classList.add('on'); secTmp = []; if (t === 'eje' && !ejeTmp) ejeTmp = null; if (t === 'med') med = { pts: [], closed: false }; draw(); $('info').textContent = HINT[t]; }
Object.entries(TOOLS).forEach(([t, id]) => $(id).onclick = () => setTool(t));
$('fit').onclick = fit; $('colorBy').onchange = () => { if ($('colorBy').value === 'sh' && !shade && D) computeShade(); ramp(); redrawAll(false); drawLong(); drawTrans(); };
$('psize').onchange = draw; $('showGeo').onchange = () => { draw(); upd3DLines(); };
$('pw').oninput = () => { draw(); drawProf(); if (mode3 === 'prof') set3D('prof', true); };
cv.addEventListener('wheel', ev => { ev.preventDefault(); const [x, y] = evXY(cv, ev); const k = ev.deltaY < 0 ? 1.25 : 0.8; view.ox = x - (x - view.ox) * k; view.oy = y - (y - view.oy) * k; view.s *= k; draw(); }, { passive: false });
cv.addEventListener('pointerdown', ev => {
  if (!D) return; const [x, y] = evXY(cv, ev); cv.setPointerCapture(ev.pointerId);
  if (tool === 'prof' && ev.button === 0) { const w = S2W(x, y); secTmp.push(w); if (secTmp.length === 2) { sec = { a: secTmp[0], b: secTmp[1] }; secTmp = []; addLog('CORTE A(' + sec.a.map(v => v.toFixed(2)).join(', ') + ') B(' + sec.b.map(v => v.toFixed(2)).join(', ') + ') ancho ' + $('pw').value + ' m'); ptab('ab'); drawProf(); if (mode3 === 'prof') set3D('prof'); } draw(); return; }
  if ((tool === 'eje' || tool === 'med') && ev.button === 0) { drag = { cv, click: tool, x0: x, y0: y, moved: false, ox: view.ox, oy: view.oy }; return; }
  if (tool === 'lasso' && ev.button === 0) { lasso = [[x, y]]; drag = { cv, lasso: true, add: ev.shiftKey }; return; }
  drag = { cv, x0: x, y0: y, x1: x, y1: y, ox: view.ox, oy: view.oy, rect: tool === 'rect' && ev.button === 0, moved: false, add: ev.shiftKey };
});
cv.addEventListener('pointermove', ev => {
  if (!D) return; const [x, y] = evXY(cv, ev);
  const [e, n] = S2W(x, y); $('planInfo').textContent = 'E ' + e.toFixed(2) + ' · N ' + n.toFixed(2);
  if (!drag || drag.cv !== cv) return;
  if (drag.lasso) { const l = lasso[lasso.length - 1]; if (Math.abs(l[0] - x) + Math.abs(l[1] - y) > 3 * dpr) lasso.push([x, y]); draw(); return; }
  drag.x1 = x; drag.y1 = y; if (Math.abs(x - drag.x0) + Math.abs(y - drag.y0) > 4 * dpr) drag.moved = true;
  if (!drag.rect && (drag.moved || !drag.click)) { view.ox = drag.ox + (x - drag.x0); view.oy = drag.oy + (y - drag.y0); } draw();
});
cv.addEventListener('pointerup', ev => {
  if (!drag || drag.cv !== cv) return; const d = drag; drag = null;
  if (d.click) { if (!d.moved) { const w = S2W(d.x0, d.y0); if (d.click === 'eje') { ejeTmp = ejeTmp || []; ejeTmp.push(w); $('info').textContent = 'Eje: ' + ejeTmp.length + ' vértices · doble clic o Enter = terminar'; } else { if (med.closed) med = { pts: [], closed: false }; med.pts.push(w); medInfo(); } } draw(); return; }
  if (d.lasso) {
    const poly = lasso; lasso = null;
    if (poly.length >= 3) {
      let ax = Infinity, ay = Infinity, bx = -Infinity, by = -Infinity; poly.forEach(([x, y]) => { ax = Math.min(ax, x); ay = Math.min(ay, y); bx = Math.max(bx, x); by = Math.max(by, y); });
      const out = [];
      for (let i = 0; i < D.n; i++) {
        if (!V(i)) continue; const [x, y] = W2S(D.X[i], D.Y[i]); if (x < ax || x > bx || y < ay || y > by) continue;
        let inside = false; for (let a = 0, b = poly.length - 1; a < poly.length; b = a++) { const [xa, ya] = poly[a], [xb, yb] = poly[b]; if ((ya > y) !== (yb > y) && x < (xb - xa) * (y - ya) / (yb - ya) + xa) inside = !inside; }
        if (inside) out.push(i);
      }
      select(out, d.add, 'lazo en planta');
    }
    draw(); return;
  }
  if (d.rect && d.moved) {
    const [e0, n0] = S2W(Math.min(d.x0, d.x1), Math.max(d.y0, d.y1)), [e1, n1] = S2W(Math.max(d.x0, d.x1), Math.min(d.y0, d.y1));
    const out = []; for (let i = 0; i < D.n; i++) if (V(i) && D.X[i] >= e0 && D.X[i] <= e1 && D.Y[i] >= n0 && D.Y[i] <= n1) out.push(i);
    select(out, d.add, 'rectángulo en planta');
  } else if (!d.moved && ev.button === 0) { const [x, y] = evXY(cv, ev); pickPlan(x, y, d.add); }
  draw();
});
cv.addEventListener('dblclick', ev => {
  if (tool === 'eje' && ejeTmp) { ev.preventDefault(); finishEje(); }
  else if (tool === 'med' && med && med.pts.length >= 3) { med.pts.pop(); med.closed = true; medInfo(); draw(); }
});
function medInfo() {
  const p = med.pts; let L = 0; for (let k = 1; k < p.length; k++) L += Math.hypot(p[k][0] - p[k - 1][0], p[k][1] - p[k - 1][1]);
  let t = 'Distancia: ' + fmtD(L) + ' m (' + Math.max(0, p.length - 1) + ' tramos)';
  if (med.closed && p.length >= 3) { let A = 0, P = L + Math.hypot(p[0][0] - p[p.length - 1][0], p[0][1] - p[p.length - 1][1]); for (let i = 0, j = p.length - 1; i < p.length; j = i++) A += (p[j][0] + p[i][0]) * (p[j][1] - p[i][1]); t = 'Área: ' + fmtD(Math.abs(A) / 2) + ' m² (' + fmtD(Math.abs(A) / 2e4, 4) + ' ha) · Perímetro: ' + fmtD(P) + ' m'; }
  if (p.length >= 2) { const a = p[p.length - 2], b = p[p.length - 1]; const az = (Math.atan2(b[0] - a[0], b[1] - a[1]) * 180 / Math.PI + 360) % 360; t += ' · último tramo: ' + fmtD(Math.hypot(b[0] - a[0], b[1] - a[1])) + ' m, azimut ' + fmtD(az, 1) + '°'; }
  $('info').textContent = t;
}
function pickPlan(x, y, add) {
  const R2 = (10 * dpr) ** 2, r2 = (3 * dpr) ** 2, s = view.s;
  let near = -1, nd = Infinity, top = -1, tz = -Infinity;
  for (let i = 0; i < D.n; i++) {
    if (!V(i)) continue;
    const dx = view.ox + s * D.X[i] - x, dy = view.oy - s * D.Y[i] - y, dd = dx * dx + dy * dy;
    if (dd > R2) continue;
    if (dd < nd) { nd = dd; near = i; }
    if (dd <= r2 && D.Z[i] > tz) { tz = D.Z[i]; top = i; }
  }
  const b = top >= 0 ? top : near;
  if (b < 0) { $('info').textContent = 'Sin punto cercano'; return; }
  select([b], add, 'punto');
}
function showPt(i) {
  const P = D.P ? D.P[i] : (D.P0 || 1) + i;
  $('info').textContent = 'Punto ' + P + ' · E ' + D.X[i].toFixed(3) + ' · N ' + D.Y[i].toFixed(3) + ' · Z ' + D.Z[i].toFixed(3) + ' · clase ' + cls[i] + ' ' + code(cls[i]) +
    (D.I ? ' · I ' + D.I[i] : '') + (D.RN ? ' · retorno ' + (D.RN[i] & 15) + '/' + (D.RN[i] >> 4) : '') + (hag ? ' · HAG ' + hag[i].toFixed(2) + ' m' : '') + (prof && prof[i] > 0 ? ' · prof. ' + prof[i].toFixed(2) + ' m' : '') + (dist && dist[i] >= 0 ? ' · dist. a conductor ' + dist[i].toFixed(2) + ' m' : '') + (conf ? ' · confianza IA ' + Math.round(conf[i] * 100) + ' %' : '') + (seg && seg[i] ? ' · objeto ' + seg[i] + ' (' + segs[seg[i] - 1].tipo + ')' : '');
}

// ---------- Selección y reclasificación
function select(list, add, where) {
  if (!add) { if (selN) sel.fill(0); selN = 0; }
  for (const i of list) if (!sel[i]) { sel[i] = 1; selN++; }
  if (list.length === 1) showPt(list[0]);
  if ($('instant').checked && list.length > 1) { applySel(where); return; }
  updSel();
  if (list.length > 1 && !/3D/.test(where)) { draw(); drawProf(); set3D('sel'); }
  else redrawAll(false);
}
function updSel() {
  const on = D && selN > 0;
  $('apply').disabled = !on; $('clearSel').disabled = !on; $('undo').disabled = !undo.length;
  if (!on) { $('selN').textContent = 'Sin selección'; $('selDet').textContent = 'Usa clic, Rectángulo, Lazo, el corte, un objeto de la lista o Shift + arrastrar en 3D.'; return; }
  const c = new Float64Array(256); for (let i = 0; i < D.n; i++) if (sel[i]) c[cls[i]]++;
  $('selN').textContent = fmtN(selN) + (selN === 1 ? ' punto seleccionado' : ' puntos seleccionados');
  const parts = []; for (let k = 0; k < 256; k++) if (c[k]) parts.push(code(k) + ' ' + fmtN(c[k]));
  $('selDet').textContent = parts.join(' · ');
}
function clearSel() { if (!D || !selN) return; sel.fill(0); selN = 0; updSel(); redrawAll(false); }
function applySel(where) {
  if (!D || !selN) return;
  const from = +$('from').value, to = +$('to').value;
  const ch = []; for (let i = 0; i < D.n; i++) if (sel[i] && (from < 0 || cls[i] === from) && cls[i] !== to) ch.push(i);
  sel.fill(0); selN = 0;
  if (!ch.length) { toast('Ningún punto de la clase "de" en la selección'); updSel(); redrawAll(false); return; }
  const idx = Int32Array.from(ch), old = new Uint8Array(ch.length); ch.forEach((i, k) => { old[k] = cls[i]; cls[i] = to; });
  undo.push({ idx, old }); manual += ch.length;
  addLog('MANUAL (' + (where || 'selección') + ') ' + ch.length + ' pts: ' + (from < 0 ? 'Todas' : code(from)) + ' -> ' + code(to));
  toast(fmtN(ch.length) + ' puntos → ' + to + ' ' + code(to));
  buildLeg(); updSel(); redrawAll(false);
}
function doUndo() {
  const u = undo.pop(); if (!u) return;
  if (u.all) { cls = u.all; hag = u.hag; prof = u.prof; water = u.water; ran = u.ran; if (u.Zold) { D.Z = u.Zold; D.zDirty = u.zDirty; computeOrder(); } addLog('DESHACER clasificación automática'); }
  else { u.idx.forEach((i, k) => cls[i] = u.old[k]); manual -= u.idx.length; addLog('DESHACER ' + u.idx.length + ' pts'); }
  buildLeg(); updSel(); redrawAll(true); toast('Deshecho');
}
$('apply').onclick = () => applySel('selección'); $('clearSel').onclick = clearSel; $('undo').onclick = doUndo;
document.addEventListener('keydown', ev => {
  if (/INPUT|SELECT|TEXTAREA/.test(document.activeElement.tagName)) return;
  if (ev.key === 'Escape') { if (tool === 'eje' && ejeTmp) { ejeTmp = null; draw(); return; } if (tool === 'med') { med = { pts: [], closed: false }; $('info').textContent = HINT.med; draw(); return; } clearSel(); }
  else if (ev.key === 'Enter' && tool === 'eje' && ejeTmp) finishEje();
  else if (ev.key === 'Enter' && selN) applySel('selección');
  else if ((ev.ctrlKey || ev.metaKey) && ev.key.toLowerCase() === 'z') { ev.preventDefault(); doUndo(); }
});

// ---------- Corte por cota
function zReset(silent) { $('zLo').value = 0; $('zHi').value = 1000; zcut(silent); }
function zcut(silent) {
  if (!D) { $('zTxt').textContent = ''; return; }
  const b = D.meta.bounds, a = +$('zLo').value, c = +$('zHi').value, lo = Math.min(a, c), hi = Math.max(a, c);
  zc0 = lo <= 0 ? -Infinity : b[2] + (b[5] - b[2]) * lo / 1000; zc1 = hi >= 1000 ? Infinity : b[2] + (b[5] - b[2]) * hi / 1000;
  $('zTxt').textContent = (isFinite(zc0) ? fmtD(zc0) : fmtD(b[2])) + ' – ' + (isFinite(zc1) ? fmtD(zc1) : fmtD(b[5])) + ' m';
  if (!silent) redrawAll(true);
}
let zT = 0; ['zLo', 'zHi'].forEach(id => $(id).oninput = () => { zcut(true); draw(); clearTimeout(zT); zT = setTimeout(() => redrawAll(true), 220); });
$('zReset').onclick = () => zReset(false);

// ---------- Corte rápido A-B
function drawProf() {
  size(pv); const w = pv.width, h = pv.height; px.clearRect(0, 0, w, h); px.fillStyle = css('--muted') || '#5A6478'; px.font = (12.5 * dpr) + 'px Arial';
  if (!D || !sec) { px.fillText(D ? 'Usa la herramienta "Corte A-B" (2 clics) en la planta para ver aquí un corte de la nube.' : 'Sin nube cargada.', 14 * dpr, 26 * dpr); cut = null; return; }
  const L = Math.hypot(sec.b[0] - sec.a[0], sec.b[1] - sec.a[1]) || 1, ux = (sec.b[0] - sec.a[0]) / L, uy = (sec.b[1] - sec.a[1]) / L, hw = +$('pw').value / 2;
  const idx = [], T = []; let z0 = Infinity, z1 = -Infinity;
  for (let i = 0; i < D.n; i++) { const dx = D.X[i] - sec.a[0], dy = D.Y[i] - sec.a[1]; const t = dx * ux + dy * uy; if (t < 0 || t > L) continue; const d = -dx * uy + dy * ux; if (Math.abs(d) > hw) continue; idx.push(i); T.push(t); if (V(i)) { if (D.Z[i] < z0) z0 = D.Z[i]; if (D.Z[i] > z1) z1 = D.Z[i]; } }
  if (!idx.length || !isFinite(z0)) { px.fillText('El corredor no contiene puntos visibles.', 14 * dpr, 26 * dpr); cut = null; return; }
  const m = 38 * dpr, sx = (w - 2 * m) / L, sz = Math.min((h - 2 * m) / Math.max(z1 - z0, 1), sx * 10), zc = (z0 + z1) / 2;
  cut = { idx, T, m, sx, sz, zc, h, L };
  const Y = z => h / 2 - (z - zc) * sz, X = t => m + t * sx;
  px.strokeStyle = css('--line') || '#DCE3EA'; px.lineWidth = 1; px.font = (10.5 * dpr) + 'px Arial';
  const step = [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100].find(v => v * sz > 28 * dpr) || 100;
  for (let z = Math.ceil((zc - h / 2 / sz) / step) * step; z < zc + h / 2 / sz; z += step) { const y = Y(z); px.beginPath(); px.moveTo(m, y); px.lineTo(w - 8 * dpr, y); px.stroke(); px.fillText(z.toFixed(step < 1 ? 1 : 0), 2 * dpr, y + 4 * dpr); }
  px.fillText('A', m - 12 * dpr, h - 8 * dpr); px.fillText('B  (' + fmtD(L, 1) + ' m · exag. vertical ×' + fmtD(sz / sx, 1) + ' · ' + fmtN(idx.length) + ' pts)', w - 300 * dpr, h - 8 * dpr);
  const r = Math.max(2 * dpr, Math.min(5 * dpr, sx * 0.5));
  const ordr = idx.map((i, k) => k).sort((a, b) => (sel[idx[a]] - sel[idx[b]]));
  for (const k of ordr) { const i = idx[k]; if (!V(i)) continue; const c = colorOf(i); px.fillStyle = 'rgb(' + (c & 255) + ',' + ((c >> 8) & 255) + ',' + ((c >> 16) & 255) + ')'; const rr = sel[i] ? r * 1.5 : r; px.fillRect(X(T[k]) - rr / 2, Y(D.Z[i]) - rr / 2, rr, rr); }
  if (drag && drag.cv === pv) { px.strokeStyle = '#E8772A'; px.setLineDash([6, 4]); px.strokeRect(drag.x0, drag.y0, drag.x1 - drag.x0, drag.y1 - drag.y0); px.setLineDash([]); }
}
pv.addEventListener('pointerdown', ev => { if (!cut) return; pv.setPointerCapture(ev.pointerId); const [x, y] = evXY(pv, ev); drag = { cv: pv, x0: x, y0: y, x1: x, y1: y, moved: false, add: ev.shiftKey }; });
pv.addEventListener('pointermove', ev => { if (!drag || drag.cv !== pv) return; const [x, y] = evXY(pv, ev); drag.x1 = x; drag.y1 = y; drag.moved = true; drawProf(); });
pv.addEventListener('pointerup', ev => {
  if (!drag || drag.cv !== pv) return; const d = drag; drag = null; if (!cut) return;
  const { idx, T, m, sx, sz, zc, h } = cut; const X = t => m + t * sx, Y = z => h / 2 - (z - zc) * sz;
  if (!d.moved || (Math.abs(d.x1 - d.x0) + Math.abs(d.y1 - d.y0)) < 4 * dpr) {
    let b = -1, bd = Infinity; idx.forEach((i, k) => { if (!V(i)) return; const dd = (X(T[k]) - d.x0) ** 2 + (Y(D.Z[i]) - d.y0) ** 2; if (dd < bd) { bd = dd; b = i; } });
    if (b >= 0 && bd < (14 * dpr) ** 2) select([b], d.add, 'punto en perfil'); else drawProf(); return;
  }
  const x0 = Math.min(d.x0, d.x1), x1 = Math.max(d.x0, d.x1), y0 = Math.min(d.y0, d.y1), y1 = Math.max(d.y0, d.y1);
  select(idx.filter((i, k) => V(i) && X(T[k]) >= x0 && X(T[k]) <= x1 && Y(D.Z[i]) >= y0 && Y(D.Z[i]) <= y1), d.add, 'perfil');
});

// ---------- Pestañas de perfiles
function ptab(t) { document.querySelectorAll('.tabs [data-pt]').forEach(b => b.classList.toggle('on', b.dataset.pt === t)); document.querySelectorAll('.ptab').forEach(p => p.classList.toggle('on', p.id === 'pt-' + t)); if (t === 'ab') drawProf(); else if (t === 'long') drawLong(); else drawTrans(); }
document.querySelectorAll('.tabs [data-pt]').forEach(b => b.onclick = () => ptab(b.dataset.pt));

// ---------- Perfil longitudinal
const lc = $('plong'), lx = lc.getContext('2d'), tc = $('ptrans'), tx = tc.getContext('2d');
let LG = null; // geometría del dibujo para la interacción con la rasante
function finishEje() {
  let v = (ejeTmp || []).filter((p, k, a) => !k || Math.hypot(p[0] - a[k - 1][0], p[1] - a[k - 1][1]) > 0.05);
  ejeTmp = null; if (v.length < 2) { toast('El eje necesita al menos 2 vértices'); draw(); return; }
  eje = PF.alignment(v); pvi = []; secs = []; secK = 0; setTool('nav');
  addLog('EJE ' + v.length + ' vértices · L = ' + eje.L.toFixed(2) + ' m'); computeLong(); genTrans(); ptab('long'); buildLayers(); upd3DLines();
  toast('Eje de ' + fmtD(eje.L, 1) + ' m: perfil longitudinal y ' + secs.length + ' transversales listos');
}
function computeLong() {
  if (!D || !eje) { LP = null; return; }
  LP = PF.longProfile(D, cls, V, eje, { width: +$('lW').value, step: +$('lStep').value, ground: $('lGround').value.split(',').map(Number) });
}
$('ejeDraw').onclick = () => { setTool('eje'); toast('Traza el eje en la planta: clic en cada vértice, doble clic para terminar'); };
$('ejeClear').onclick = () => { eje = null; LP = null; pvi = []; secs = []; ejeTmp = null; drawLong(); drawTrans(); draw(); buildLayers(); upd3DLines(); };
['lW', 'lStep', 'lGround'].forEach(id => $(id).onchange = () => { computeLong(); drawLong(); draw(); upd3DLines(); });
['lExag', 'lPts', 'lSurf'].forEach(id => $(id).onchange = drawLong);
$('rasEdit').onclick = () => { rasEdit = !rasEdit; $('rasEdit').classList.toggle('on', rasEdit); if (rasEdit && pvi.length < 2 && LP) { const a = LP.st.find(p => isFinite(p.zt)), b = [...LP.st].reverse().find(p => isFinite(p.zt)); if (a && b) pvi = [{ s: 0, z: a.zt }, { s: eje.L, z: b.zt }]; drawLong(); } toast(rasEdit ? 'Rasante: clic = agregar vértice · arrastrar = mover · clic derecho = quitar' : 'Edición de rasante terminada'); };
$('rasClear').onclick = () => { pvi = []; drawLong(); drawTrans(); };
function longLayout(w, h) {
  const rows = pvi.length >= 2 ? ['Cota rasante', 'Cota terreno', 'Corte (+) / Relleno (−)', 'Distancia'] : ['Cota terreno', 'Distancia'];
  const rh = 24 * dpr, gh = rows.length * rh, ml = 70 * dpr, mr = 16 * dpr, mt = 30 * dpr, plotH = h - mt - gh - 26 * dpr;
  const st = LP.st, zs = st.map(p => p.zt).filter(isFinite).concat(pvi.map(p => p.z)); if ($('lSurf').checked) st.forEach(p => isFinite(p.zs) && zs.push(p.zs));
  let z0 = Math.min(...zs), z1 = Math.max(...zs); if (!isFinite(z0)) { z0 = 0; z1 = 1; } const pad = Math.max(0.5, (z1 - z0) * 0.12); z0 -= pad; z1 += pad;
  const sx = (w - ml - mr) / eje.L; let sz = plotH / Math.max(z1 - z0, 0.5); const ex = +$('lExag').value; if (ex) { sz = sx * ex; const zc = (z0 + z1) / 2; z0 = zc - plotH / sz / 2; z1 = zc + plotH / sz / 2; }
  return { rows, rh, gh, ml, mr, mt, plotH, sx, sz, z0, z1, X: s => ml + s * sx, Y: z => mt + plotH - (z - z0) * sz, S: x => (x - ml) / sx, Zr: y => z0 + (mt + plotH - y) / sz };
}
function drawLong(target) {
  const c = target ? target.c : lc, g = target ? target.g : lx; if (!target) size(lc);
  const w = c.width, h = c.height; g.fillStyle = target ? '#ffffff' : (css('--cv') || '#fff'); g.fillRect(0, 0, w, h);
  const TX = target ? '#1B2A4A' : css('--txt'), MU = target ? '#5A6478' : css('--muted'), LN = target ? '#DCE3EA' : css('--line');
  g.fillStyle = MU; g.font = (12.5 * dpr) + 'px Arial';
  if (!D) { g.fillText('Sin nube cargada.', 14 * dpr, 26 * dpr); return; }
  if (!eje || !LP) { g.fillText('Traza un eje en la planta (herramienta "Eje" o botón "Trazar eje") para generar el perfil longitudinal con su guitarra.', 14 * dpr, 26 * dpr); $('lInfo').textContent = ''; return; }
  const Lg = LG = longLayout(w, h), { X, Y, ml, mt, plotH, sx, sz, rows, rh } = Lg, st = LP.st;
  // grilla
  g.strokeStyle = LN; g.lineWidth = 1; g.font = (10.5 * dpr) + 'px Arial'; g.fillStyle = MU;
  const zstep = niceStep(28 * dpr / sz * 1.2);
  for (let z = Math.ceil(Lg.z0 / zstep) * zstep; z <= Lg.z1; z += zstep) { const y = Y(z); g.beginPath(); g.moveTo(ml, y); g.lineTo(w - Lg.mr, y); g.stroke(); g.textAlign = 'right'; g.fillText(fmtD(z, zstep < 1 ? 1 : 0), ml - 6 * dpr, y + 4 * dpr); }
  const lab = Math.max(1, Math.ceil(55 * dpr / (LP.step * sx)));
  st.forEach((p, k) => { if (k % lab && k !== st.length - 1) return; const x = X(p.s); g.beginPath(); g.moveTo(x, mt); g.lineTo(x, mt + plotH); g.stroke(); });
  g.textAlign = 'left';
  // puntos del corredor
  if ($('lPts').checked) { const r = Math.max(1.2 * dpr, Math.min(3 * dpr, sx * 0.4)); for (let k = 0; k < LP.idx.length; k++) { const i = LP.idx[k]; if (!V(i)) continue; const cc = colorOf(i); g.fillStyle = 'rgba(' + (cc & 255) + ',' + ((cc >> 8) & 255) + ',' + ((cc >> 16) & 255) + ',.55)'; g.fillRect(X(LP.S[k]) - r / 2, Y(D.Z[i]) - r / 2, r, r); } }
  // relleno corte/relleno
  if (pvi.length >= 2) for (let k = 0; k < st.length - 1; k++) { const a = st[k], b = st[k + 1], ra = PF.rasanteAt(pvi, a.s), rb = PF.rasanteAt(pvi, b.s); if (!isFinite(a.zt) || !isFinite(b.zt)) continue; g.fillStyle = (a.zt + b.zt) / 2 > (ra + rb) / 2 ? 'rgba(232,119,42,.28)' : 'rgba(33,169,216,.28)'; g.beginPath(); g.moveTo(X(a.s), Y(a.zt)); g.lineTo(X(b.s), Y(b.zt)); g.lineTo(X(b.s), Y(rb)); g.lineTo(X(a.s), Y(ra)); g.closePath(); g.fill(); }
  // superficie y terreno
  const line = (arr, key, col, lw, dash) => { g.strokeStyle = col; g.lineWidth = lw; g.setLineDash(dash || []); g.beginPath(); let on = false; arr.forEach(p => { if (!isFinite(p[key])) { on = false; return; } const x = X(p.s), y = Y(p[key]); on ? g.lineTo(x, y) : g.moveTo(x, y); on = true; }); g.stroke(); g.setLineDash([]); };
  if ($('lSurf').checked) line(st, 'zs', '#2e7d32', 1.2 * dpr, [4, 3]);
  line(st, 'zt', '#8E5B2A', 2.4 * dpr);
  // rasante
  if (pvi.length >= 2) {
    g.strokeStyle = '#D9443A'; g.lineWidth = 2.2 * dpr; g.beginPath(); pvi.forEach((p, k) => { const x = X(p.s), y = Y(p.z); k ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke();
    pvi.forEach(p => { g.fillStyle = '#fff'; g.strokeStyle = '#D9443A'; g.beginPath(); g.arc(X(p.s), Y(p.z), 4.5 * dpr, 0, 7); g.fill(); g.stroke(); });
    g.font = 'bold ' + (11 * dpr) + 'px Arial'; g.fillStyle = '#D9443A';
    PF.slopes(pvi).forEach(q => { const sm = (q.s0 + q.s1) / 2, zm = PF.rasanteAt(pvi, sm); g.save(); g.translate(X(sm), Y(zm) - 8 * dpr); g.rotate(-Math.atan2((PF.rasanteAt(pvi, q.s1) - PF.rasanteAt(pvi, q.s0)) * sz, (q.s1 - q.s0) * sx)); g.textAlign = 'center'; g.fillText('i = ' + fmtD(q.i) + ' %', 0, 0); g.restore(); });
  }
  // guitarra
  const gy = mt + plotH + 18 * dpr; g.strokeStyle = TX; g.lineWidth = 1; g.font = (10 * dpr) + 'px Arial';
  rows.forEach((r, k) => { const y = gy + k * rh; g.strokeRect(4 * dpr, y, w - Lg.mr - 4 * dpr, rh); g.fillStyle = TX; g.textAlign = 'left'; g.fillText(r, 7 * dpr, y + rh / 2 + 4 * dpr); });
  g.beginPath(); g.moveTo(ml, gy); g.lineTo(ml, gy + rows.length * rh); g.stroke();
  st.forEach((p, k) => {
    if (k % lab && k !== st.length - 1) return; const x = X(p.s), zr = PF.rasanteAt(pvi, p.s);
    const vals = pvi.length >= 2 ? [fmtD(zr), fmtD(p.zt), isFinite(zr) && isFinite(p.zt) ? (p.zt - zr >= 0 ? '+' : '') + fmtD(p.zt - zr) : '', PF.km(p.s)] : [isFinite(p.zt) ? fmtD(p.zt) : '—', PF.km(p.s)];
    vals.forEach((v, r) => { const y = gy + r * rh + rh / 2; g.save(); g.translate(x, y); g.fillStyle = r === vals.length - 1 ? TX : (pvi.length >= 2 && r === 2 ? (p.zt - zr >= 0 ? '#c25e14' : '#1976d2') : (p.interp && r === (pvi.length >= 2 ? 1 : 0) ? MU : TX)); g.textAlign = 'center'; g.fillText(v, 0, 3.5 * dpr); g.restore(); });
  });
  // rótulo
  g.fillStyle = TX; g.font = 'bold ' + (12 * dpr) + 'px Arial'; g.textAlign = 'left';
  g.fillText('PERFIL LONGITUDINAL · L = ' + fmtD(eje.L) + ' m · Exag. V ×' + fmtD(sz / sx, 1) + ' · corredor ' + $('lW').value + ' m', ml, 18 * dpr);
  if (target) { g.font = (10 * dpr) + 'px Arial'; g.textAlign = 'right'; g.fillStyle = MU; g.fillText('GeoIAN · Clasificador LiDAR · ' + (D.meta.epsg ? 'EPSG:' + D.meta.epsg + ' · ' : '') + new Date().toLocaleDateString('es-CL'), w - 10 * dpr, 18 * dpr); }
  g.textAlign = 'left';
  // resumen
  if (!target) {
    const zt = st.map(p => p.zt).filter(isFinite); let t = 'L = ' + fmtD(eje.L) + ' m · cota ' + fmtD(Math.min(...zt)) + ' a ' + fmtD(Math.max(...zt)) + ' m · ' + st.length + ' estaciones';
    if (pvi.length >= 2) { const cf = PF.cutFill(st, pvi); t += ' · área de corte ' + fmtD(cf.cut, 1) + ' m² · relleno ' + fmtD(cf.fill, 1) + ' m² (en el perfil)'; }
    $('lInfo').textContent = t;
  }
}
let rasDrag = -1;
lc.addEventListener('pointerdown', ev => {
  if (!rasEdit || !LG || !eje) return; const [x, y] = evXY(lc, ev); lc.setPointerCapture(ev.pointerId);
  const near = pvi.findIndex(p => Math.hypot(LG.X(p.s) - x, LG.Y(p.z) - y) < 9 * dpr);
  if (ev.button === 2) { if (near >= 0 && pvi.length > 2) { pvi.splice(near, 1); drawLong(); drawTrans(); } return; }
  if (near >= 0) { rasDrag = near; return; }
  const s = Math.max(0, Math.min(eje.L, LG.S(x))), z = LG.Zr(y); pvi.push({ s: Math.round(s * 10) / 10, z: Math.round(z * 1000) / 1000 }); pvi.sort((a, b) => a.s - b.s); drawLong(); drawTrans();
});
lc.addEventListener('pointermove', ev => {
  if (!LG || !eje) return; const [x, y] = evXY(lc, ev);
  if (rasDrag >= 0) { const p = pvi[rasDrag], lo = rasDrag ? pvi[rasDrag - 1].s + 0.1 : 0, hi = rasDrag < pvi.length - 1 ? pvi[rasDrag + 1].s - 0.1 : eje.L; p.s = rasDrag === 0 ? 0 : rasDrag === pvi.length - 1 ? eje.L : Math.round(Math.max(lo, Math.min(hi, LG.S(x))) * 10) / 10; p.z = Math.round(LG.Zr(y) * 1000) / 1000; drawLong(); return; }
  const s = LG.S(x); if (s >= 0 && s <= eje.L) { const p = LP.st[Math.min(LP.st.length - 1, Math.round(s / LP.step))]; $('info').textContent = 'km ' + PF.km(s) + ' · cota cursor ' + fmtD(LG.Zr(y), 3) + ' m · terreno ' + (p && isFinite(p.zt) ? fmtD(p.zt, 3) : '—') + ' m' + (pvi.length >= 2 ? ' · rasante ' + fmtD(PF.rasanteAt(pvi, s), 3) + ' m' : ''); }
});
lc.addEventListener('pointerup', () => { if (rasDrag >= 0) { rasDrag = -1; drawTrans(); } });
lc.addEventListener('contextmenu', ev => { if (rasEdit) ev.preventDefault(); });

// ---------- Perfiles transversales
function genTrans() {
  if (!D || !eje) { secs = []; return; }
  secs = PF.crossSections(D, cls, eje, { interval: +$('tInt').value, half: +$('tHalf').value, thick: +$('tTh').value, ground: $('lGround').value.split(',').map(Number), step: Math.max(0.25, +$('tHalf').value / 30) });
  secK = Math.min(secK, secs.length - 1); drawTrans(); draw(); upd3DLines(); buildLayers();
}
$('tGen').onclick = () => { if (!eje) { toast('Primero traza un eje'); return; } genTrans(); ptab('trans'); };
$('tPrev').onclick = () => { if (secs.length) { secK = (secK - 1 + secs.length) % secs.length; drawTrans(); draw(); upd3DLines(); } };
$('tNext').onclick = () => { if (secs.length) { secK = (secK + 1) % secs.length; drawTrans(); draw(); upd3DLines(); } };
function drawSection(g, c, box, opt) { // box: {x,y,w,h} en px
  const half = +$('tHalf').value, zs = c.line.map(q => q.z).filter(isFinite).concat(c.idx.filter(i => V(i)).map(i => D.Z[i]));
  const zr = PF.rasanteAt(pvi, c.s); if (isFinite(zr)) zs.push(zr);
  let z0 = Math.min(...zs), z1 = Math.max(...zs); if (!isFinite(z0)) { z0 = 0; z1 = 1; } const pad = Math.max(0.5, (z1 - z0) * 0.15); z0 -= pad; z1 += pad;
  const s = Math.min(box.w / (2 * half), box.h / (z1 - z0)), X = o => box.x + box.w / 2 + o * s, Y = z => box.y + box.h - (z - z0) * s - (box.h - (z1 - z0) * s) / 2;
  g.strokeStyle = opt.line; g.lineWidth = 1; g.font = (10 * dpr) + 'px Arial'; g.fillStyle = opt.mu;
  const zst = niceStep(24 * dpr / s * 1.2); for (let z = Math.ceil(z0 / zst) * zst; z <= z1; z += zst) { const y = Y(z); if (y < box.y || y > box.y + box.h) continue; g.beginPath(); g.moveTo(box.x, y); g.lineTo(box.x + box.w, y); g.stroke(); g.textAlign = 'left'; g.fillText(fmtD(z, zst < 1 ? 1 : 0), box.x + 2 * dpr, y - 2 * dpr); }
  const ost = niceStep(half / 3); for (let o = -Math.floor(half / ost) * ost; o <= half; o += ost) { const x = X(o); g.beginPath(); g.moveTo(x, box.y); g.lineTo(x, box.y + box.h); g.stroke(); g.textAlign = 'center'; g.fillText((o > 0 ? '+' : '') + fmtD(o, 0), x, box.y + box.h - 3 * dpr); }
  if (opt.pts) { const r = Math.max(1.5 * dpr, Math.min(3.5 * dpr, s * 0.25)); c.idx.forEach((i, k) => { if (!V(i)) return; const cc = colorOf(i); g.fillStyle = 'rgb(' + (cc & 255) + ',' + ((cc >> 8) & 255) + ',' + ((cc >> 16) & 255) + ')'; g.fillRect(X(c.O[k]) - r / 2, Y(D.Z[i]) - r / 2, r, r); }); }
  g.strokeStyle = '#8E5B2A'; g.lineWidth = 2.2 * dpr; g.beginPath(); let on = false; c.line.forEach(q => { if (!isFinite(q.z)) { on = false; return; } on ? g.lineTo(X(q.o), Y(q.z)) : g.moveTo(X(q.o), Y(q.z)); on = true; }); g.stroke();
  g.strokeStyle = '#1f5fa8'; g.setLineDash([6, 4]); g.lineWidth = 1.2 * dpr; g.beginPath(); g.moveTo(X(0), box.y); g.lineTo(X(0), box.y + box.h); g.stroke(); g.setLineDash([]);
  if (isFinite(zr)) { g.strokeStyle = '#D9443A'; g.lineWidth = 2 * dpr; g.beginPath(); g.moveTo(X(-half * 0.35), Y(zr)); g.lineTo(X(half * 0.35), Y(zr)); g.stroke(); g.fillStyle = '#D9443A'; g.beginPath(); g.arc(X(0), Y(zr), 3.5 * dpr, 0, 7); g.fill(); }
  g.fillStyle = opt.tx; g.font = 'bold ' + (11.5 * dpr) + 'px Arial'; g.textAlign = 'left';
  g.fillText('km ' + PF.km(c.s) + '   terreno eje ' + (isFinite(c.zEje) ? fmtD(c.zEje) : '—') + ' m' + (isFinite(zr) ? '   rasante ' + fmtD(zr) + ' m   ' + (c.zEje - zr >= 0 ? 'corte ' : 'relleno ') + fmtD(Math.abs(c.zEje - zr)) + ' m' : ''), box.x + 4 * dpr, box.y + 13 * dpr);
  g.textAlign = 'left';
}
function drawTrans() {
  size(tc); const w = tc.width, h = tc.height; tx.fillStyle = css('--cv') || '#fff'; tx.fillRect(0, 0, w, h); tx.fillStyle = css('--muted'); tx.font = (12.5 * dpr) + 'px Arial';
  if (!D || !eje) { tx.fillText(D ? 'Traza un eje para generar perfiles transversales.' : 'Sin nube cargada.', 14 * dpr, 26 * dpr); $('tLbl').textContent = '—'; $('tInfo').textContent = ''; return; }
  if (!secs.length) { tx.fillText('Presiona "Generar".', 14 * dpr, 26 * dpr); return; }
  const c = secs[secK]; $('tLbl').textContent = (secK + 1) + '/' + secs.length + ' · km ' + PF.km(c.s); $('tInfo').textContent = fmtN(c.idx.length) + ' pts en la sección · vista sin exageración (1:1)';
  drawSection(tx, c, { x: 8 * dpr, y: 6 * dpr, w: w - 16 * dpr, h: h - 12 * dpr }, { pts: true, line: css('--line'), mu: css('--muted'), tx: css('--txt') });
}

// ---------- Exportación de perfiles
function savePng(dataUrl, fname) { const a = document.createElement('a'); a.href = dataUrl; a.download = fname; document.body.appendChild(a); a.click(); a.remove(); addLog('EXPORT ' + fname); toast('Descargado: ' + fname); }
$('lPng').onclick = () => { if (!LP) return toast('Primero traza un eje'); const c = document.createElement('canvas'); c.width = 2400 * dpr; c.height = 1100 * dpr; drawLong({ c, g: c.getContext('2d') }); drawLong(); savePng(c.toDataURL('image/png'), D.name + '_perfil_longitudinal.png'); };
$('tPng').onclick = () => { if (!secs.length) return toast('Primero genera los transversales'); savePng(tc.toDataURL('image/png'), D.name + '_transversal_' + PF.km(secs[secK].s).replace('+', '_') + '.png'); };
$('lCsv').onclick = () => {
  if (!LP) return toast('Primero traza un eje'); const sl = PF.slopes(pvi);
  const L = ['km;distancia_m;este;norte;cota_terreno;cota_rasante;corte_relleno;pendiente_rasante_pct;puntos_suelo;interpolado'];
  LP.st.forEach(p => { const zr = PF.rasanteAt(pvi, p.s), q = sl.find(t => p.s >= t.s0 && p.s <= t.s1); L.push([PF.km(p.s), p.s.toFixed(2), p.x.toFixed(3), p.y.toFixed(3), isFinite(p.zt) ? p.zt.toFixed(3) : '', isFinite(zr) ? zr.toFixed(3) : '', isFinite(zr) && isFinite(p.zt) ? (p.zt - zr).toFixed(3) : '', q ? q.i.toFixed(3) : '', p.n, p.interp ? 'si' : 'no'].join(';')); });
  save(['﻿' + L.join('\r\n') + '\r\n'], D.name + '_perfil_longitudinal.csv', 'text/csv');
};
$('lXml').onclick = () => { if (!LP) return toast('Primero traza un eje'); save([G.landxmlAlignment(eje, LP.st, pvi, D.meta.epsg, 'Eje ' + D.name)], D.name + '_eje_perfil.xml', 'application/xml'); };
$('lDxf').onclick = () => {
  if (!LP) return toast('Primero traza un eje');
  const dx = new G.DXF(), st = LP.st, ex = +$('lExag').value || Math.max(1, Math.round(LG ? LG.sz / LG.sx : 5)), zt = st.map(p => p.zt).filter(isFinite).concat(pvi.map(p => p.z));
  const zref = Math.floor(Math.min(...zt) - 1), ztop = Math.ceil(Math.max(...zt) + 1), Yd = z => (z - zref) * ex, th = Math.max(0.6, eje.L / 220);
  dx.text('PL_TEXTO', 0, Yd(ztop) + 4 * th, th * 1.6, 'PERFIL LONGITUDINAL ' + D.name + '  L=' + eje.L.toFixed(2) + ' m  EXAG. V x' + ex);
  dx.poly('PL_GRILLA', [[0, 0], [eje.L, 0], [eje.L, Yd(ztop)], [0, Yd(ztop)]], true, 8);
  const zst = niceStep((ztop - zref) / 8); for (let z = Math.ceil(zref / zst) * zst; z <= ztop; z += zst) { dx.poly('PL_GRILLA', [[0, Yd(z)], [eje.L, Yd(z)]], false, 9); dx.text('PL_TEXTO', -th, Yd(z) - th / 2, th, z.toFixed(zst < 1 ? 1 : 0), 0, 2); }
  const lab = Math.max(1, Math.ceil(th * 6 / LP.step));
  dx.poly('PERFIL_TERRENO', st.filter(p => isFinite(p.zt)).map(p => [p.s, Yd(p.zt)]), false);
  if (pvi.length >= 2) { dx.poly('RASANTE', pvi.map(p => [p.s, Yd(p.z)]), false); PF.slopes(pvi).forEach(q => { const sm = (q.s0 + q.s1) / 2; dx.text('RASANTE', sm, Yd(PF.rasanteAt(pvi, sm)) + th, th, 'i=' + q.i.toFixed(2) + '%', 0, 1); }); }
  const rows = pvi.length >= 2 ? ['COTA RASANTE', 'COTA TERRENO', 'CORTE/RELLENO', 'DISTANCIA'] : ['COTA TERRENO', 'DISTANCIA'], rh = th * 7;
  rows.forEach((r, k) => { const y = -(k + 1) * rh; dx.poly('PL_GUITARRA', [[-th * 18, y], [eje.L, y], [eje.L, y + rh], [-th * 18, y + rh]], true, 7); dx.text('PL_GUITARRA', -th * 17, y + rh / 2 - th / 2, th, r); });
  st.forEach((p, k) => { if (k % lab && k !== st.length - 1) return; dx.poly('PL_GRILLA', [[p.s, 0], [p.s, Yd(ztop)]], false, 9); const zr = PF.rasanteAt(pvi, p.s);
    const vals = pvi.length >= 2 ? [zr.toFixed(2), isFinite(p.zt) ? p.zt.toFixed(2) : '', isFinite(p.zt) ? (p.zt - zr).toFixed(2) : '', PF.km(p.s)] : [isFinite(p.zt) ? p.zt.toFixed(2) : '', PF.km(p.s)];
    vals.forEach((v, r) => dx.text('PL_GUITARRA', p.s + th / 2, -(r + 1) * rh + th, th, v, 90)); });
  save([dx.toString()], D.name + '_plano_perfil_longitudinal.dxf', 'application/dxf');
};
$('tDxf').onclick = () => {
  if (!secs.length) return toast('Primero genera los transversales');
  const dx = new G.DXF(), half = +$('tHalf').value, cols = 3, cw = 2 * half + 8, th = Math.max(0.35, half / 40);
  let rowTop = 0, rowH = 0;
  secs.forEach((c, k) => {
    const zs = c.line.map(q => q.z).filter(isFinite); if (!zs.length) return; const zr = PF.rasanteAt(pvi, c.s); if (isFinite(zr)) zs.push(zr);
    const z0 = Math.floor(Math.min(...zs) - 1), z1 = Math.ceil(Math.max(...zs) + 1), hgt = z1 - z0 + 6 * th;
    if (k % cols === 0) { rowTop -= rowH + 6; rowH = 0; } rowH = Math.max(rowH, hgt);
    const ox = (k % cols) * cw + half, oy = rowTop - hgt, Yd = z => oy + 3 * th + (z - z0);
    dx.poly('TR_MARCO', [[ox - half, oy], [ox + half, oy], [ox + half, oy + hgt], [ox - half, oy + hgt]], true, 8);
    dx.text('TR_TEXTO', ox, oy + hgt - 1.6 * th, th * 1.2, 'km ' + PF.km(c.s) + (isFinite(c.zEje) ? '  CT=' + c.zEje.toFixed(2) : '') + (isFinite(zr) ? '  CR=' + zr.toFixed(2) : ''), 0, 1);
    dx.text('TR_TEXTO', ox - half + th, oy + th, th * 0.8, 'PR ' + z0.toFixed(0));
    dx.poly('TR_EJE', [[ox, oy + 2 * th], [ox, oy + hgt - 3 * th]], false, 5);
    let run = []; c.line.forEach(q => { if (isFinite(q.z)) run.push([ox + q.o, Yd(q.z)]); else { if (run.length > 1) dx.poly('TR_TERRENO', run, false, 32); run = []; } }); if (run.length > 1) dx.poly('TR_TERRENO', run, false, 32);
    if (isFinite(zr)) dx.poly('TR_RASANTE', [[ox - half * 0.35, Yd(zr)], [ox + half * 0.35, Yd(zr)]], false, 1);
  });
  save([dx.toString()], D.name + '_lamina_transversales.dxf', 'application/dxf');
};
$('tCsv').onclick = () => {
  if (!secs.length) return toast('Primero genera los transversales');
  const L = ['km;distancia_eje_m;desplazamiento_m;este;norte;cota_terreno']; secs.forEach(c => c.line.forEach(q => { if (!isFinite(q.z)) return; L.push([PF.km(c.s), c.s.toFixed(2), q.o.toFixed(2), (c.x + c.nx * q.o).toFixed(3), (c.y + c.ny * q.o).toFixed(3), q.z.toFixed(3)].join(';')); }));
  save(['﻿' + L.join('\r\n') + '\r\n'], D.name + '_perfiles_transversales.csv', 'text/csv');
};

// ---------- 3D
const MAX3D = 2000000;
let mode3 = 'all';
const v3 = createViewer($('v3d'), {
  data: () => D, color: i => colorOf(i), visible: i => V(i),
  onPick: (i, add) => { if (i < 0) { $('info').textContent = 'Sin punto cercano en 3D'; return; } select([i], add, 'punto en 3D'); },
  onBox: (list, add) => { if (!list.length) { toast('No hay puntos en el recuadro'); return; } select(list, add, 'recuadro 3D'); }
});
v3.setEDL(true, 1);
function set3D(m, keepView) {
  mode3 = m; ['m3all', 'm3sel', 'm3prof'].forEach(id => $(id).classList.remove('on')); $({ all: 'm3all', sel: 'm3sel', prof: 'm3prof' }[m]).classList.add('on');
  if (!D) return;
  let list = [];
  if (m === 'sel') { if (!selN) { toast('Primero selecciona puntos (clic, rectángulo, lazo, corte u objeto)'); return set3D('all'); } for (let i = 0; i < D.n; i++) if (sel[i]) list.push(i);
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity; for (const i of list) { x0 = Math.min(x0, D.X[i]); x1 = Math.max(x1, D.X[i]); y0 = Math.min(y0, D.Y[i]); y1 = Math.max(y1, D.Y[i]); }
    const mx = Math.max(2, (x1 - x0) * 0.2), my = Math.max(2, (y1 - y0) * 0.2);
    for (let i = 0; i < D.n; i++) if (!sel[i] && V(i) && D.X[i] >= x0 - mx && D.X[i] <= x1 + mx && D.Y[i] >= y0 - my && D.Y[i] <= y1 + my) list.push(i);
  } else if (m === 'prof') {
    const src = LP && eje ? LP.idx : cut ? cut.idx : null;
    if (!src) { toast('Primero traza un corte A-B o un eje en la planta'); return set3D('all'); } list = src.filter(i => V(i));
  } else { for (let i = 0; i < D.n; i++) if (V(i)) list.push(i); }
  if (list.length > MAX3D) { const st = Math.ceil(list.length / MAX3D); list = list.filter((_, k) => k % st === 0 || sel[list[k]]); toast('3D: se muestra 1 de cada ' + st + ' puntos para mantener la fluidez'); }
  v3.setIndices(Int32Array.from(list), keepView);
}
function upd3DLines() {
  const L = [];
  if (D && eje && LP) L.push({ pts: LP.st.filter(p => isFinite(p.zt)).map(p => [p.x, p.y, p.zt + 0.15]), color: 0x1f5fa8, onTop: true });
  if (D && secs.length && $('showGeo').checked) secs.forEach((c, k) => { const pts = c.line.filter(q => isFinite(q.z)).map(q => [c.x + c.nx * q.o, c.y + c.ny * q.o, q.z + 0.1]); if (pts.length > 1) L.push({ pts, color: k === secK ? 0xE8772A : 0x21A9D8 }); });
  if (D && feats.length && $('showGeo').checked) feats.forEach(f => { if (f.layer === 'EDIFICACIONES') L.push({ pts: f.geom.coords[0].map(p => [p[0], p[1], f.props.z_techo + 0.2]), color: 0xff5a4f, closed: true }); else if (f.layer === 'CUERPOS_AGUA') L.push({ pts: f.geom.coords[0].map(p => [p[0], p[1], p[2]]), color: 0x1e88e5, closed: true }); });
  if (D && plFeats.length) plFeats.forEach(f => { if (f.geom.type === 'LineString') L.push({ pts: f.geom.coords, color: f.layer === 'CABLES_GUARDIA' ? 0x80DEEA : 0x21A9D8, onTop: false }); });
  v3.setLines(L);
}
$('m3all').onclick = () => set3D('all'); $('m3sel').onclick = () => set3D('sel'); $('m3prof').onclick = () => set3D('prof');
$('exag').oninput = () => { $('exagv').textContent = '×' + $('exag').value; v3.setExag(+$('exag').value); };
$('size3').oninput = () => v3.setSize(+$('size3').value);
$('fit3').onclick = () => v3.fit(); $('edl').onchange = () => v3.setEDL($('edl').checked);
document.querySelectorAll('[data-v]').forEach(b => b.onclick = () => v3.view(b.dataset.v));
$('shot3').onclick = () => { if (!D) return; savePng(v3.shot(), D.name + '_vista3D.png'); };
function redrawAll(visChanged) { draw(); drawProf(); if (!D) return; if (visChanged) { if (eje) computeLong(); drawLong(); drawTrans(); set3D(mode3 === 'sel' && !selN ? 'all' : mode3, true); } else { v3.refreshColors(); drawLong(); drawTrans(); } }

// ---------- Clasificación automática
function readPrm() {
  const keys = mod === 'als' || mod === 'red' ? PRM.als : mod === 'bati' ? PRM.als.concat(PRM.bati) : PRM.tls, prm = {};
  for (const k of keys) { const v = parseFloat(String($(k).value).replace(',', '.')); if (!(v >= 0) || (k !== 'hBaja' && !(v > 0))) { toast('Revisa el parámetro ' + k); return null; } prm[k] = v; }
  if (mod === 'red') Object.assign(prm, prmRed());
  if (mod === 'bati') { const nv = parseFloat(String($('bNivel').value).replace(',', '.')); prm.bNivel = isFinite(nv) ? nv : null; prm.bRefr = $('bRefr').checked; }
  return prm;
}
$('run').onclick = async () => {
  if (!D || busy) return;
  const prm = readPrm(); if (!prm) return;
  if (manual > 0 && !confirm('La clasificación automática reemplaza todas las clases, incluidas tus ' + fmtN(manual) + ' ediciones manuales (puedes deshacerlo). ¿Continuar?')) return;
  busyOn('Clasificando ' + fmtN(D.n) + ' puntos…'); $('log').textContent = 'Procesando…';
  try {
    const useLocal = engine && $('useGpu').checked, mode = mod === 'bati' ? 'bati' : mod === 'tls' ? 'tls' : mod === 'red' ? 'red' : 'als';
    let r;
    if (useLocal) { r = await runLocal(mode === 'red' ? 'als' : mode, prm); if (mode === 'red') { const e = await runWorker({ type: 'powerline', X: D.X, Y: D.Y, Z: D.Z, cls: r.cls, hag: r.hag, prm }); r.cls = e.cls; r.log = r.log.concat(e.log); r.red = e; } }
    else r = await runWorker({ type: 'classify', mode, X: D.X, Y: D.Y, Z: D.Z, prm: Object.assign({}, prm, { bNivel: prm.bNivel ?? NaN }) });
    undo.push({ all: cls, hag, prof, water, ran, Zold: r.Znew ? D.Z : null, zDirty: D.zDirty });
    cls = r.cls; hag = r.hag; prof = r.prof; water = r.water; ran = true; manual = 0;
    if (r.Znew) { D.Z = r.Znew; D.zDirty = true; computeOrder(); }
    seg = null; segs = []; feats = []; shade = null; red = null; plFeats = []; dist = null; conf = null; $('redSum').innerHTML = ''; $('redList').innerHTML = ''; $('segSum').innerHTML = ''; $('objList').innerHTML = ''; $('segClear').disabled = true;
    hagHi = 30; if (hag) { const s = []; for (let i = 0; i < D.n; i += Math.max(1, Math.floor(D.n / 40000))) if (hag[i] > 0) s.push(hag[i]); s.sort((a, b) => a - b); hagHi = Math.max(3, s[Math.floor(s.length * 0.99)] || 30); }
    profHi = 10; if (prof) { let mx = 0; for (let i = 0; i < D.n; i++) if (prof[i] > mx) mx = prof[i]; profHi = Math.max(1, mx); }
    $('colorBy').querySelector('[value=hag]').disabled = !hag; $('colorBy').querySelector('[value=prof]').disabled = !prof; $('colorBy').querySelector('[value=seg]').disabled = true;
    $('log').textContent = r.log.join('\n') + '\nTiempo: ' + fmtD(r.secs, 1) + ' s' + (useLocal ? ' (motor local ' + engine.backend + ')' : ' (navegador)');
    addLog('AUTO [' + mode + '] ' + JSON.stringify(prm) + ' | ' + r.log.join(' | '));
    if ($('colorBy').value !== 'c') $('colorBy').value = 'c';
    sel.fill(0); selN = 0;
    if (r.red) applyRed(r.red);
    if (eje) { computeLong(); genTrans(); }
    buildLeg(); updSel(); ramp(); buildLayers(); redrawAll(true); upd3DLines(); toast('Clasificación automática terminada');
  } catch (e) { $('log').textContent = 'Error: ' + e.message; toast('Error: ' + e.message, 6000); console.error(e); }
  busyOff();
};

// ---------- Segmentación
$('segRun').onclick = async () => {
  if (!D || busy) return;
  const prm = { segR: +$('segR').value, segMin: +$('segMin').value, segArb: $('segArb').checked, segCelda: +$('segCelda').value, segHmin: +$('segHmin').value, footCell: +$('footCell').value, segClasses: [...new Set(MODS[mod].seg.concat([6, 65, 64, 19, 15, 14, 43, 17, 5]))] };
  busyOn('Segmentando objetos…');
  try {
    const h = hag || new Float32Array(D.n);
    const r = await runWorker({ type: 'segment', X: D.X, Y: D.Y, Z: D.Z, cls, hag: h, prm, water });
    seg = r.seg; segs = r.segs; feats = r.feats;
    addLog('SEGMENTACIÓN ' + JSON.stringify(prm) + ' | ' + r.log.join(' | '));
    $('colorBy').querySelector('[value=seg]').disabled = false; $('colorBy').value = 'seg'; ramp(); $('segClear').disabled = false;
    renderSegs(); buildLayers(); redrawAll(false); upd3DLines();
    toast(fmtN(segs.length) + ' objetos segmentados en ' + fmtD(r.secs, 1) + ' s');
  } catch (e) { toast('Error: ' + e.message, 6000); console.error(e); }
  busyOff();
};
$('segClear').onclick = () => { seg = null; segs = []; feats = []; $('segSum').innerHTML = ''; $('objList').innerHTML = ''; $('segClear').disabled = true; $('colorBy').querySelector('[value=seg]').disabled = true; if ($('colorBy').value === 'seg') $('colorBy').value = 'c'; ramp(); buildLayers(); redrawAll(false); upd3DLines(); };
function renderSegs() {
  const by = {}; segs.forEach(s => { const b = by[s.tipo] = by[s.tipo] || { n: 0, pts: 0, h: 0 }; b.n++; b.pts += s.n; b.h = Math.max(b.h, s.hmax); });
  const fe = {}; feats.forEach(f => { if (f.props.id) fe[f.layer + ':' + f.props.id] = f; });
  $('segSum').innerHTML = '<table><thead><tr><th>Tipo</th><th class="r">Objetos</th><th class="r">Puntos</th><th class="r">H máx</th></tr></thead><tbody>' + Object.entries(by).map(([k, b]) => '<tr><td>' + k + '</td><td class="n">' + fmtN(b.n) + '</td><td class="n">' + fmtN(b.pts) + '</td><td class="n">' + fmtD(b.h, 1) + '</td></tr>').join('') + '</tbody></table>';
  const rows = segs.slice(0, 600).map(s => { const f = feats.find(q => q.props.id === s.id && q.layer !== 'ARBOLES_COPA'); const a = f && f.props.area_m2 != null ? fmtD(f.props.area_m2, 1) : f && f.props.diam_copa != null ? 'Ø ' + fmtD(f.props.diam_copa, 1) : f && f.props.largo != null ? fmtD(f.props.largo, 1) + ' m' : '';
    return '<tr data-id="' + s.id + '"><td>' + s.id + '</td><td><span class="sw" style="background:rgb(' + [segCol(s.id) & 255, segCol(s.id) >> 8 & 255, segCol(s.id) >> 16 & 255].join(',') + ')"></span>' + s.tipo + '</td><td class="n">' + fmtN(s.n) + '</td><td class="n">' + fmtD(f && f.props.altura != null ? f.props.altura : s.hmax, 1) + '</td><td class="n">' + a + '</td></tr>'; }).join('');
  $('objList').innerHTML = '<table><thead><tr><th>#</th><th>Objeto</th><th class="r">Pts</th><th class="r">Alto m</th><th class="r">Área/Ø/L</th></tr></thead><tbody>' + rows + '</tbody></table>' + (segs.length > 600 ? '<div class="muted">… y ' + fmtN(segs.length - 600) + ' más (todos se exportan)</div>' : '');
  $('objList').querySelectorAll('tr[data-id]').forEach(tr => tr.onclick = () => { const id = +tr.dataset.id, list = []; let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity; for (let i = 0; i < D.n; i++) if (seg[i] === id) { list.push(i); x0 = Math.min(x0, D.X[i]); x1 = Math.max(x1, D.X[i]); y0 = Math.min(y0, D.Y[i]); y1 = Math.max(y1, D.Y[i]); } zoomTo(x0, y0, x1, y1); select(list, false, 'objeto ' + id); const s = segs[id - 1]; $('info').textContent = 'Objeto ' + id + ' · ' + s.tipo + ' · ' + fmtN(s.n) + ' pts · Z ' + fmtD(s.zmin) + ' a ' + fmtD(s.zmax) + ' m · centro E ' + s.cx.toFixed(2) + ' N ' + s.cy.toFixed(2); });
}

// ---------- Capas de geometría
const LAYER_ES = { EDIFICACIONES: 'Edificaciones (huellas)', ARBOLES_CIMA: 'Árboles (cimas)', ARBOLES_COPA: 'Árboles (copas)', POSTES: 'Postes', TORRES: 'Torres', MUROS: 'Muros / fachadas', CABLES: 'Cables', CUERPOS_AGUA: 'Cuerpos de agua', OBJETOS_SUMERGIDOS: 'Objetos sumergidos', ESTRUCTURAS_ELEVADAS: 'Estructuras elevadas', PUENTES: 'Puentes', OBJETOS: 'Otros objetos', TORRES: 'Torres de transmisión', CONDUCTORES: 'Conductores (catenarias 3D)', CABLES_GUARDIA: 'Cables de guardia', PELIGROS: 'Zonas de peligro (vegetación)', EJE: 'Eje (planta)', PERFIL_TERRENO: 'Perfil del terreno 3D', TRANSVERSALES: 'Perfiles transversales 3D' };
let layerOn = {};
function buildLayers() {
  const cnt = {}; feats.concat(plFeats).forEach(f => cnt[f.layer] = (cnt[f.layer] || 0) + 1);
  if (eje) { cnt.EJE = 1; cnt.PERFIL_TERRENO = 1; } if (secs.length) cnt.TRANSVERSALES = secs.length;
  const ks = Object.keys(cnt);
  $('layers').innerHTML = ks.length ? ks.map(k => '<label class="chk"><input type="checkbox" data-l="' + k + '"' + (layerOn[k] !== false ? ' checked' : '') + '><b>' + (LAYER_ES[k] || k) + '</b> <span class="n">' + fmtN(cnt[k]) + '</span></label>').join('') : '<span class="muted">Segmenta objetos o traza un eje para habilitar capas. Las curvas de nivel se generan siempre desde el MDT.</span>';
  $('layers').querySelectorAll('input').forEach(el => el.onchange = () => layerOn[el.dataset.l] = el.checked);
}
async function contourFeats() {
  if (!$('gCurvas').checked || !ran && !(cls && cls.some(v => v === 2 || v === 40))) return [];
  const iv = Math.max(0.1, +$('cInt').value), mae = Math.max(2, +$('cMae').value);
  const r = await runWorker({ type: 'raster', X: D.X, Y: D.Y, Z: D.Z, cls, prm: { cs: +$('rCs').value, kind: 'mdt', groundSet: mod === 'bati' ? [2, 40] : [2] }, contours: { interval: iv } });
  const inWater = (x, y) => { if (!water) return false; const i = Math.floor((x - water.x0) / water.cs), j = Math.floor((y - water.y0) / water.cs); return i >= 0 && j >= 0 && i < water.W && j < water.H && isFinite(water.z[i + water.W * j]); };
  return (r.lines || []).map(l => { const m = l.pts[l.pts.length >> 1], w = inWater(m[0], m[1]); const master = Math.abs(Math.round(l.z / iv) % mae) === 0;
    return { layer: w ? 'ISOBATAS' : master ? 'CURVAS_MAESTRAS' : 'CURVAS_NIVEL', geom: { type: 'LineString', coords: l.pts.map(p => [Math.round(p[0] * 1000) / 1000, Math.round(p[1] * 1000) / 1000, l.z]) }, props: { cota: l.z, tipo: w ? 'Isóbata' : master ? 'Curva maestra' : 'Curva intermedia' } }; });
}
function ejeFeats() {
  const out = []; if (!eje) return out;
  if (layerOn.EJE !== false) out.push({ layer: 'EJE', geom: { type: 'LineString', coords: eje.v.map(p => [p[0], p[1], 0]) }, props: { tipo: 'Eje', largo: Math.round(eje.L * 100) / 100 } });
  if (LP && layerOn.PERFIL_TERRENO !== false) out.push({ layer: 'PERFIL_TERRENO', geom: { type: 'LineString', coords: LP.st.filter(p => isFinite(p.zt)).map(p => [Math.round(p.x * 1000) / 1000, Math.round(p.y * 1000) / 1000, Math.round(p.zt * 1000) / 1000]) }, props: { tipo: 'Perfil del terreno', largo: Math.round(eje.L * 100) / 100 } });
  if (secs.length && layerOn.TRANSVERSALES !== false) secs.forEach(c => { const pts = c.line.filter(q => isFinite(q.z)).map(q => [Math.round((c.x + c.nx * q.o) * 1000) / 1000, Math.round((c.y + c.ny * q.o) * 1000) / 1000, Math.round(q.z * 1000) / 1000]); if (pts.length > 1) out.push({ layer: 'TRANSVERSALES', geom: { type: 'LineString', coords: pts }, props: { tipo: 'Transversal', km: PF.km(c.s), distancia: Math.round(c.s * 100) / 100 } }); });
  return out;
}
async function allFeats() {
  if (!D) { toast('Primero carga una nube'); return null; }
  busyOn('Preparando geometrías…');
  try { const f = feats.concat(plFeats).filter(q => layerOn[q.layer] !== false).concat(ejeFeats(), await contourFeats()); if (!f.length) { toast('No hay geometrías: segmenta objetos, traza un eje o activa las curvas de nivel (requiere suelo clasificado)', 5000); return null; } return f; }
  catch (e) { toast('Error: ' + e.message, 6000); return null; } finally { busyOff(); }
}
$('gGeo').onclick = async () => { const f = await allFeats(); if (f) save([G.geojson(f, D.meta.epsg, D.name)], D.name + '_geometrias.geojson', 'application/geo+json'); };
$('gShp').onclick = async () => { const f = await allFeats(); if (!f) return; const b = G.shapefileZip(f, D.meta.epsg, D.name); saveBlob(b, D.name + '_geometrias_shp.zip'); if (!LasIO.wktFor(D.meta.epsg)) toast('Shapefile sin .prj: el CRS no está declarado o no es conocido', 5000); };
$('gDxf').onclick = async () => { const f = await allFeats(); if (f) save([G.dxfFromFeatures(f).toString()], D.name + '_geometrias.dxf', 'application/dxf'); };
$('gKml').onclick = async () => { const f = await allFeats(); if (!f) return; try { save([G.kml(f, D.meta.epsg, D.name)], D.name + '_geometrias.kml', 'application/vnd.google-earth.kml+xml'); } catch (e) { toast(e.message, 6000); } };
async function rasterExport(kind) {
  if (!D) return toast('Primero carga una nube');
  if (kind !== 'mds' && !(cls && cls.some(v => v === 2 || v === 40))) return toast('Primero clasifica el suelo (paso 1)');
  busyOn('Generando ' + kind.toUpperCase() + '…');
  try { const r = await runWorker({ type: 'raster', X: D.X, Y: D.Y, Z: D.Z, cls, prm: { cs: +$('rCs').value, kind, groundSet: mod === 'bati' ? [2, 40] : [2] } }); save(G.asc(r.R), D.name + '_' + kind.toUpperCase() + '_' + $('rCs').value + 'm.asc'); }
  catch (e) { toast('Error: ' + e.message, 6000); } finally { busyOff(); }
}
$('rMdt').onclick = () => rasterExport('mdt'); $('rMds').onclick = () => rasterExport('mds'); $('rMac').onclick = () => rasterExport('mac');

// ---------- Modelo LOD1 (.glb) y puente con el Visor BIM
async function buildGLB() {
  if (!D) { toast('Primero carga una nube'); return null; }
  if (!feats.length && !plFeats.length && !(cls && cls.some(v => v === 2 || v === 40))) { toast('Primero clasifica y segmenta (pasos 1 y 6)'); return null; }
  busyOn('Construyendo modelo 3D…');
  try {
    const b = D.meta.bounds, o = [Math.round((b[0] + b[3]) / 2), Math.round((b[1] + b[4]) / 2), Math.floor(b[2])];
    const meshes = [], props = {};
    const add = (nm, pos, color, c, p, idx) => { meshes.push({ name: nm, pos, idx, color, matName: c }); props[nm] = { c, n: p.nombre, s: 'Terreno', m: c, p: { GeoIAN_LiDAR: p } }; };
    for (const f of feats) {
      const id = f.props.id, mb = G.meshBuilder(o);
      if (f.layer === 'EDIFICACIONES') add('LIDAR_EDIF_' + id, mb.extrude(f.geom.coords[0], f.extrude.base, f.extrude.top).out(), [0.85, 0.82, 0.76], 'IfcBuilding', Object.assign({ nombre: 'Edificación ' + id }, f.props));
      else if (f.layer === 'ESTRUCTURAS_ELEVADAS' || f.layer === 'PUENTES') add('LIDAR_EST_' + id, mb.extrude(f.geom.coords[0], f.extrude.top - 0.3, f.extrude.top).out(), [0.6, 0.6, 0.62], f.layer === 'PUENTES' ? 'IfcBridge' : 'IfcSlab', Object.assign({ nombre: f.props.tipo + ' ' + id }, f.props));
      else if (f.layer === 'ARBOLES_CIMA') { const t = f.tree, hgt = t.top - t.base; mb.cylinder(t.x, t.y, t.base, t.base + hgt * 0.35, Math.max(0.12, hgt * 0.02), 6); const trunk = mb.out(); const mc = G.meshBuilder(o).cone(t.x, t.y, t.base + hgt * 0.25, t.top, t.r, 10).out();
        add('LIDAR_ARBOL_' + id + '_TRONCO', trunk, [0.42, 0.3, 0.2], 'IfcGeographicElement', Object.assign({ nombre: 'Árbol ' + id + ' (tronco)' }, f.props)); add('LIDAR_ARBOL_' + id, mc, [0.18, 0.5, 0.22], 'IfcGeographicElement', Object.assign({ nombre: 'Árbol ' + id }, f.props)); }
      else if (f.layer === 'POSTES' || f.layer === 'TORRES') { const p = f.pole; add('LIDAR_POSTE_' + id, mb.cylinder(p.x, p.y, p.base, p.top, f.layer === 'TORRES' ? 0.8 : 0.12, 8).out(), [0.55, 0.55, 0.58], 'IfcColumn', Object.assign({ nombre: f.props.tipo + ' ' + id }, f.props)); }
      else if (f.layer === 'MUROS') { const [a, c] = f.geom.coords, L = Math.hypot(c[0] - a[0], c[1] - a[1]) || 1, nx = -(c[1] - a[1]) / L * 0.15, ny = (c[0] - a[0]) / L * 0.15; add('LIDAR_MURO_' + id, mb.extrude([[a[0] + nx, a[1] + ny], [c[0] + nx, c[1] + ny], [c[0] - nx, c[1] - ny], [a[0] - nx, a[1] - ny]], f.wall.base, f.wall.top).out(), [0.8, 0.74, 0.66], 'IfcWall', Object.assign({ nombre: 'Muro ' + id }, f.props)); }
      else if (f.layer === 'CUERPOS_AGUA') { const z = f.props.z_superficie; add('LIDAR_AGUA_' + id, mb.extrude(f.geom.coords[0], z - 0.05, z).out(), [0.25, 0.55, 0.85], 'IfcGeographicElement', Object.assign({ nombre: 'Cuerpo de agua ' + id }, f.props)); }
    }
    for (const f of plFeats) {
      const id = f.props.id;
      if (f.layer === 'TORRES') { const [x, y, zb] = f.geom.coords; add('LIDAR_TORRE_' + id, G.meshBuilder(o).cone(x, y, zb, zb + f.props.altura, 3.2, 4).out(), [0.55, 0.57, 0.6], 'IfcColumn', Object.assign({ nombre: 'Torre ' + id }, f.props)); }
      else if (f.layer === 'CONDUCTORES' || f.layer === 'CABLES_GUARDIA') { const mb = G.meshBuilder(o), c = f.geom.coords; for (let k = 0; k < c.length - 1; k++) { const a = c[k], b2 = c[k + 1], L = Math.hypot(b2[0] - a[0], b2[1] - a[1]) || 1, nx = -(b2[1] - a[1]) / L * 0.06, ny = (b2[0] - a[0]) / L * 0.06; mb.extrude([[a[0] + nx, a[1] + ny], [b2[0] + nx, b2[1] + ny], [b2[0] - nx, b2[1] - ny], [a[0] - nx, a[1] - ny]], Math.min(a[2], b2[2]) - 0.06, Math.max(a[2], b2[2]) + 0.06); }
        add('LIDAR_CABLE_' + id, mb.out(), f.layer === 'CABLES_GUARDIA' ? [0.5, 0.85, 0.9] : [0.13, 0.66, 0.85], 'IfcCableSegment', Object.assign({ nombre: (f.layer === 'CABLES_GUARDIA' ? 'Cable de guardia ' : 'Conductor ') + id }, f.props)); }
    }
    if ($('glbTerr').checked && cls.some(v => v === 2 || v === 40)) {
      $('ptxt').textContent = 'Terreno (MDT)…';
      const r = await runWorker({ type: 'raster', X: D.X, Y: D.Y, Z: D.Z, cls, prm: { cs: Math.max(+$('rCs').value, Math.sqrt((b[3] - b[0]) * (b[4] - b[1])) / 220), kind: 'mdt', groundSet: mod === 'bati' ? [2, 40] : [2] } });
      const t = G.terrainMesh(r.R, o, 200); add('LIDAR_TERRENO', t.pos, [0.62, 0.55, 0.42], 'IfcGeographicElement', { nombre: 'Terreno MDT (' + fmtD(r.R.cs, 2) + ' m)', celda_m: r.R.cs }, t.idx);
    }
    if (!meshes.length) { toast('No hay objetos para el modelo 3D'); return null; }
    const meta = { schema: 'LOD1 desde LiDAR (GeoIAN)', archivo: D.name, epsg: D.meta.epsg || null, origen: o, objetos: meshes.length, modulo: mod };
    return { glb: G.glb(meshes, meta), props, meta };
  } catch (e) { toast('Error: ' + e.message, 6000); console.error(e); return null; } finally { busyOff(); }
}
$('glb').onclick = async () => { const m = await buildGLB(); if (m) saveBlob(new Blob([m.glb], { type: 'model/gltf-binary' }), D.name + '_LOD1.glb'); };
const BIM_URL = isLocal ? '/visor-bim/' : 'https://ayam-arias.github.io/visor-bim/';
const okOrigin = o => o === 'https://ayam-arias.github.io' || /^http:\/\/(localhost|127\.0\.0\.1)(:\d+)?$/.test(o);
$('bimOpen').onclick = async () => {
  const w = window.open('about:blank', 'geoian-visor-bim'); // se abre antes del trabajo pesado para que el navegador no la bloquee
  const m = await buildGLB(); if (!m) { if (w) w.close(); return; }
  if (!w) { toast('El navegador bloqueó la ventana: se descargó el .glb para abrirlo en el Visor BIM', 6000); saveBlob(new Blob([m.glb], { type: 'model/gltf-binary' }), D.name + '_LOD1.glb'); return; }
  w.location.href = BIM_URL + '#lidar';
  let sent = false;
  const onMsg = ev => { if (!okOrigin(ev.origin) || !ev.data || ev.data.type !== 'geoian-bim-ready' || sent) return; sent = true; const buf = m.glb.buffer.slice(0); w.postMessage({ type: 'geoian-lidar-model', glb: buf, props: m.props, meta: m.meta, name: D.name + ' · LiDAR LOD1' }, ev.origin, [buf]); window.removeEventListener('message', onMsg); toast('Modelo enviado al Visor BIM (' + m.meta.objetos + ' objetos)'); addLog('BIM ' + m.meta.objetos + ' objetos enviados al Visor BIM'); };
  window.addEventListener('message', onMsg);
  setTimeout(() => { if (!sent) { window.removeEventListener('message', onMsg); toast('El Visor BIM no respondió: se descargó el .glb para abrirlo con "Abrir IFC"', 7000); saveBlob(new Blob([m.glb], { type: 'model/gltf-binary' }), D.name + '_LOD1.glb'); } }, 30000);
};


// ---------- Red eléctrica
function prmRed() { const g = id => parseFloat(String($(id).value).replace(',', '.')); return { pTorreH: g('pTorreH'), pHuella: g('pHuella'), pCableH: g('pCableH'), pLin: g('pLin'), pCorr: g('pCorr'), pTolZ: g('pTolZ'), pDist1: g('pDist1'), pDist2: g('pDist2'), guard: +$('pGuard').value }; }
function applyRed(e) {
  red = { towers: e.towers, wires: e.wires, zones: e.zones }; dist = e.dist || null; const r2 = v => Math.round(v * 100) / 100, r3 = v => Math.round(v * 1000) / 1000;
  plFeats = [];
  e.towers.forEach(t => plFeats.push({ layer: 'TORRES', geom: { type: 'Point', coords: [r3(t.x), r3(t.y), r3(t.zb)] }, props: { id: t.id, tipo: 'Torre', altura: r2(t.h), z_base: r2(t.zb), z_cima: r2(t.zt), n_pts: t.n } }));
  e.wires.forEach(w => plFeats.push({ layer: w.guard ? 'CABLES_GUARDIA' : 'CONDUCTORES', geom: { type: 'LineString', coords: w.line }, props: { id: w.id, tipo: w.guard ? 'Cable de guardia' : 'Conductor', vano: w.span || null, largo: r2(w.t1 - w.t0), flecha: r2(w.sag), z_min: r2(w.zmin), dist_suelo_min: w.minGround != null ? r2(w.minGround) : null, dist_veg_min: w.minDist != null ? r2(w.minDist) : null, rms_ajuste: r3(w.rms), n_pts: w.n, cobertura: r2(w.cover) } }));
  e.zones.forEach(z => plFeats.push({ layer: 'PELIGROS', geom: { type: 'Point', coords: [r3(z.x), r3(z.y), r3(z.z)] }, props: { id: z.id, tipo: 'Zona de peligro', nivel: z.nivel, dist_min: r2(z.dmin), clase: z.cls, objeto: name(z.cls), n_pts: z.n } }));
  $('colorBy').querySelector('[value=dist]').disabled = !dist;
  const nC = e.wires.filter(w => !w.guard).length, nG = e.wires.length - nC, spans = new Set(e.wires.map(w => w.span).filter(Boolean)).size, d1 = +$('pDist1').value;
  $('redSum').innerHTML = '<table><tbody><tr><td>Torres</td><td class="n">' + e.towers.length + '</td><td>Vanos</td><td class="n">' + spans + '</td></tr><tr><td>Conductores</td><td class="n">' + nC + '</td><td>Cables de guardia</td><td class="n">' + nG + '</td></tr><tr><td>Zonas críticas</td><td class="n nivel-c">' + e.zones.filter(z => z.nivel === 'Crítico').length + '</td><td>Zonas en alerta</td><td class="n nivel-a">' + e.zones.filter(z => z.nivel !== 'Crítico').length + '</td></tr></tbody></table>';
  const wr = e.wires.map(w => '<tr data-w="' + w.id + '"><td>' + w.id + '</td><td>' + (w.span || '—') + '</td><td>' + (w.guard ? 'Guardia' : 'Conductor') + '</td><td class="n">' + fmtD(w.sag, 2) + '</td><td class="n">' + (w.minGround != null ? fmtD(w.minGround, 1) : '—') + '</td><td class="n ' + (w.minDist != null && w.minDist < d1 ? 'nivel-c' : w.minDist != null && w.minDist < +$('pDist2').value ? 'nivel-a' : '') + '">' + (w.minDist != null ? fmtD(w.minDist, 2) : '—') + '</td></tr>').join('');
  const zr = e.zones.slice(0, 200).map(z => '<tr data-z="' + z.id + '"><td>' + z.id + '</td><td class="' + (z.nivel === 'Crítico' ? 'nivel-c' : 'nivel-a') + '">' + z.nivel + '</td><td>' + code(z.cls) + '</td><td class="n">' + fmtD(z.dmin, 2) + '</td><td class="n">' + fmtN(z.n) + '</td></tr>').join('');
  $('redList').innerHTML = '<table><thead><tr><th>#</th><th>Vano</th><th>Cable</th><th class="r">Flecha m</th><th class="r">Suelo m</th><th class="r">Veg. m</th></tr></thead><tbody>' + wr + '</tbody></table>' +
    (e.zones.length ? '<table style="margin-top:8px"><thead><tr><th>Zona</th><th>Nivel</th><th>Objeto</th><th class="r">Dist. m</th><th class="r">Pts</th></tr></thead><tbody>' + zr + '</tbody></table>' : '<div class="muted" style="margin-top:6px">Sin vegetación ni edificios dentro de las distancias de seguridad.</div>');
  $('redList').querySelectorAll('tr[data-z]').forEach(tr => tr.onclick = () => { const z = e.zones[+tr.dataset.z - 1]; zoomTo(z.x - 15, z.y - 15, z.x + 15, z.y + 15); $('info').textContent = 'Zona ' + z.id + ' · ' + z.nivel + ' · ' + name(z.cls) + ' a ' + fmtD(z.dmin, 2) + ' m del conductor · E ' + z.x.toFixed(2) + ' N ' + z.y.toFixed(2); if ($('colorBy').value !== 'dist') { $('colorBy').value = 'dist'; ramp(); redrawAll(false); } });
  $('redList').querySelectorAll('tr[data-w]').forEach(tr => tr.onclick = () => { const w = e.wires[+tr.dataset.w - 1], c = w.line; let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity; c.forEach(p => { x0 = Math.min(x0, p[0]); x1 = Math.max(x1, p[0]); y0 = Math.min(y0, p[1]); y1 = Math.max(y1, p[1]); }); zoomTo(x0, y0, x1, y1); const list = []; for (let i = 0; i < D.n; i++) if (e.wid && e.wid[i] === w.id) list.push(i); if (list.length) select(list, false, 'cable ' + w.id); $('info').textContent = (w.guard ? 'Cable de guardia ' : 'Conductor ') + w.id + ' · vano ' + (w.span || '—') + ' · largo ' + fmtD(w.t1 - w.t0, 1) + ' m · flecha ' + fmtD(w.sag, 2) + ' m · ajuste RMS ' + fmtD(w.rms, 3) + ' m · cobertura ' + Math.round(w.cover * 100) + ' %'; });
  $('redCsv').disabled = false;
}
$('redRun').onclick = async () => {
  if (!D || busy) return; busyOn('Extrayendo red eléctrica…');
  try {
    const e = await runWorker({ type: 'powerline', X: D.X, Y: D.Y, Z: D.Z, cls, hag, prm: prmRed() });
    undo.push({ all: cls, hag, prof, water, ran, Zold: null }); cls = e.cls; applyRed(e);
    $('log').textContent += '\n' + e.log.join('\n') + '\nRed eléctrica: ' + fmtD(e.secs, 1) + ' s';
    addLog('RED ELÉCTRICA ' + JSON.stringify(prmRed()) + ' | ' + e.log.join(' | '));
    $('colorBy').value = 'c'; buildLeg(); ramp(); buildLayers(); redrawAll(true); upd3DLines(); toast(e.towers.length + ' torres y ' + e.wires.length + ' cables extraídos');
  } catch (err) { toast('Error: ' + err.message, 6000); console.error(err); }
  busyOff();
};
$('redCsv').onclick = () => {
  if (!red) return; const L = ['TORRES', 'id;este;norte;z_base;z_cima;altura_m;puntos'];
  red.towers.forEach(t => L.push([t.id, t.x.toFixed(3), t.y.toFixed(3), t.zb.toFixed(2), t.zt.toFixed(2), t.h.toFixed(2), t.n].join(';')));
  L.push('', 'CABLES', 'id;vano;tipo;largo_m;flecha_m;z_min;dist_suelo_min_m;dist_vegetacion_min_m;rms_ajuste_m;cobertura;puntos;parabola_a;parabola_b;parabola_c');
  red.wires.forEach(w => L.push([w.id, w.span || '', w.guard ? 'guardia' : 'conductor', (w.t1 - w.t0).toFixed(2), w.sag.toFixed(3), w.zmin.toFixed(3), w.minGround != null ? w.minGround.toFixed(2) : '', w.minDist != null ? w.minDist.toFixed(2) : '', w.rms.toFixed(4), w.cover.toFixed(2), w.n, w.a.toExponential(6), w.b.toFixed(6), w.c.toFixed(3)].join(';')));
  L.push('', 'ZONAS DE PELIGRO (umbral crítico ' + $('pDist1').value + ' m, alerta ' + $('pDist2').value + ' m)', 'id;nivel;objeto;dist_min_m;este;norte;z_max;puntos');
  red.zones.forEach(z => L.push([z.id, z.nivel, name(z.cls), z.dmin.toFixed(2), z.x.toFixed(3), z.y.toFixed(3), z.z.toFixed(2), z.n].join(';')));
  save(['﻿' + L.join('\r\n') + '\r\n'], D.name + '_red_electrica.csv', 'text/csv');
};
['pDist1', 'pDist2'].forEach(id => $(id).onchange = () => { ramp(); if ($('colorBy').value === 'dist') redrawAll(false); });

// ---------- Entrenamiento con IA
function renderMetrics(m, el) {
  if (!m) { el.innerHTML = '<div class="muted">Sin teselas de prueba (fracción 0 %): no hay métricas independientes.</div>'; return; }
  const head = '<div style="margin:4px 0">Exactitud global <b>' + fmtD(100 * m.exactitud_global, 1) + ' %</b> · mIoU <b>' + fmtD(100 * m.miou, 1) + ' %</b> · macro-F1 <b>' + fmtD(100 * m.macro_f1, 1) + ' %</b> · ' + fmtN(m.n) + ' pts evaluados</div>';
  const pc = '<table><thead><tr><th>Clase</th><th class="r">Ref.</th><th class="r">Precisión</th><th class="r">Exhaust.</th><th class="r">F1</th><th class="r">IoU</th></tr></thead><tbody>' + m.por_clase.filter(q => q.ref || q.pred).map(q => '<tr><td><span class="sw" style="background:' + hex(q.clase) + '"></span>' + q.clase + ' ' + code(q.clase) + '</td><td class="n">' + fmtN(q.ref) + '</td><td class="n">' + fmtD(100 * q.precision, 1) + '</td><td class="n">' + fmtD(100 * q.exhaustividad, 1) + '</td><td class="n">' + fmtD(100 * q.f1, 1) + '</td><td class="n"><b>' + fmtD(100 * q.iou, 1) + '</b></td></tr>').join('') + '</tbody></table>';
  const cm = '<div class="muted" style="margin-top:6px">Matriz de confusión (filas = referencia, columnas = resultado)</div><div style="overflow:auto"><table class="cm"><thead><tr><th></th>' + m.clases.map(c => '<th>' + c + '</th>').join('') + '</tr></thead><tbody>' + m.matriz.map((row, k) => '<tr><th>' + m.clases[k] + '</th>' + row.map((v, j) => '<td' + (j === k ? ' class="d"' : '') + '>' + (v ? fmtN(v) : '·') + '</td>').join('') + '</tr>').join('') + '</tbody></table></div>';
  el.innerHTML = head + pc + cm;
}
function modelInfo() {
  if (!model) { $('iaInfo').textContent = 'Sin modelo.'; return; }
  const imp = (model.importancia || []).map((v, k) => [model.rasgos[k], v]).sort((a, b) => b[1] - a[1]).slice(0, 6), mx = imp.length ? imp[0][1] : 1;
  $('iaInfo').innerHTML = '<b>Modelo GeoIAN-RF</b> · ' + model.arboles.length + ' árboles · clases ' + model.clases.map(c => c + ' ' + code(c)).join(', ') + '<br>' + (model.muestras ? fmtN(model.muestras) + ' muestras · ' : '') + (model.segundos ? fmtD(model.segundos, 1) + ' s · ' : '') + (model.parametros && model.parametros.origen ? model.parametros.origen + ' · ' : '') + new Date(model.fecha).toLocaleString('es-CL') +
    '<div style="margin-top:6px">Rasgos más importantes:</div>' + imp.map(([k, v]) => '<div><span class="bar-i" style="width:' + Math.round(110 * v / mx) + 'px"></span>' + k + ' ' + fmtD(100 * v, 1) + ' %</div>').join('');
  $('iaSave').disabled = false; $('iaApply').disabled = !D;
}
$('iaTrain').onclick = async () => {
  if (!D || busy) return;
  const src = $('iaSrc').value, labels = src === 'ref' ? D.ref : cls;
  if (!labels) return toast('La nube no tiene clasificación de referencia');
  const prm = { nTrees: +$('iaTrees').value, maxDepth: +$('iaDepth').value, perClass: +$('iaPer').value, testFrac: +$('iaTest').value / 100, tile: +$('iaTile').value, smooth: $('iaSmooth').checked };
  busyOn('Calculando rasgos multiescala…');
  try {
    const r = await runWorker({ type: 'train', X: D.X, Y: D.Y, Z: D.Z, I: D.I, RN: D.RN, hag, labels, prm });
    model = r.model; model.entrenado_con = D.name + ' (' + (src === 'ref' ? 'referencia' : 'clasificación actual') + ')';
    modelInfo(); renderMetrics(model.metricas, $('evBox')); lastMetrics = model.metricas; $('evCsv').disabled = !lastMetrics;
    addLog('ENTRENAMIENTO RF ' + JSON.stringify(prm) + ' | mIoU validación ' + (model.metricas ? (100 * model.metricas.miou).toFixed(1) + ' %' : 's/d'));
    toast('Modelo entrenado en ' + fmtD(r.secs, 1) + ' s' + (model.metricas ? ' · mIoU de validación ' + fmtD(100 * model.metricas.miou, 1) + ' %' : ''), 5000);
  } catch (e) { toast('Error: ' + e.message, 7000); console.error(e); }
  busyOff();
};
$('iaApply').onclick = async () => {
  if (!D || !model || busy) return; busyOn('Aplicando modelo de IA…');
  try {
    const r = await runWorker({ type: 'apply', X: D.X, Y: D.Y, Z: D.Z, I: D.I, RN: D.RN, hag, model, smooth: $('iaSmooth').checked });
    undo.push({ all: cls, hag, prof, water, ran, Zold: null }); cls = r.cls; conf = r.conf; ran = true;
    $('colorBy').querySelector('[value=conf]').disabled = false; $('colorBy').value = 'c';
    addLog('IA aplicada (' + model.arboles.length + ' árboles, ' + (model.entrenado_con || 'modelo cargado') + ')');
    $('log').textContent = 'Clasificación con IA (bosque aleatorio, ' + model.arboles.length + ' árboles) · ' + fmtD(r.secs, 1) + ' s';
    buildLeg(); updSel(); ramp(); redrawAll(true); toast('Modelo aplicado: revisa la confianza en Color › Confianza IA', 5000);
  } catch (e) { toast('Error: ' + e.message, 7000); console.error(e); }
  busyOff();
  if (D.ref) $('evRun').click();
};
$('iaSave').onclick = () => { if (model) save([JSON.stringify(model)], 'modelo_geoian_' + (D ? D.name : 'lidar') + '.json', 'application/json'); };
$('iaLoad').onchange = async e => { const f = e.target.files[0]; e.target.value = ''; if (!f) return; try { const j = JSON.parse(await f.text()); if (j.tipo !== 'GeoIAN-RF' || !Array.isArray(j.arboles)) throw new Error('no es un modelo GeoIAN-RF'); model = j; modelInfo(); busyOff(); toast('Modelo cargado: ' + j.arboles.length + ' árboles'); } catch (err) { toast('No se pudo cargar el modelo: ' + err.message, 6000); } };
$('evRun').onclick = async () => {
  if (!D || !D.ref || busy) return; busyOn('Calculando métricas…');
  try { const r = await runWorker({ type: 'metrics', ref: D.ref, pred: cls }); lastMetrics = r.m; renderMetrics(r.m, $('evBox')); $('evCsv').disabled = false; addLog('EVALUACIÓN mIoU ' + (100 * r.m.miou).toFixed(2) + ' % · OA ' + (100 * r.m.exactitud_global).toFixed(2) + ' %'); }
  catch (e) { toast('Error: ' + e.message, 6000); } busyOff();
};
$('evCsv').onclick = () => {
  const m = lastMetrics; if (!m) return; const L = ['exactitud_global;' + m.exactitud_global.toFixed(4), 'miou;' + m.miou.toFixed(4), 'macro_f1;' + m.macro_f1.toFixed(4), 'puntos;' + m.n, '', 'clase;codigo;referencia;resultado;precision;exhaustividad;f1;iou'];
  m.por_clase.forEach(q => L.push([q.clase, code(q.clase), q.ref, q.pred, q.precision.toFixed(4), q.exhaustividad.toFixed(4), q.f1.toFixed(4), q.iou.toFixed(4)].join(';')));
  L.push('', 'matriz;' + m.clases.join(';')); m.matriz.forEach((row, k) => L.push(m.clases[k] + ';' + row.join(';')));
  save(['﻿' + L.join('\r\n') + '\r\n'], (D ? D.name : 'nube') + '_metricas.csv', 'text/csv');
};

// ---------- Exportar nube
function rows() { const out = []; const nr = $('noRuido').checked; for (let i = 0; i < D.n; i++) { if (nr && (cls[i] === 7 || cls[i] === 18)) continue; out.push(i); } return out; }
const f3 = v => v.toFixed(3);
const pnum = i => D.P ? D.P[i] : (D.P0 || 1) + i;
function chunks(R, line, head, tail) { const parts = head ? [head] : []; for (let a = 0; a < R.length; a += 100000) { let s = ''; const b = Math.min(R.length, a + 100000); for (let k = a; k < b; k++) s += line(R[k]) + '\r\n'; parts.push(s); } if (tail) parts.push(tail); return parts; }
function saveBlob(b, fname) { const a = document.createElement('a'); a.href = URL.createObjectURL(b); a.download = fname; document.body.appendChild(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(a.href), 4000); addLog('EXPORT ' + fname); toast('Descargado: ' + fname); }
function save(parts, fname, type) { saveBlob(new Blob(parts, { type: type || 'text/plain' }), fname); }
function exp(kind) {
  if (!D) { toast('Primero carga una nube'); return; }
  const base = D.name + '_clasificada';
  if (kind === 'log') {
    const cnt = counts(); const L = ['BITÁCORA DE CLASIFICACIÓN · ' + D.name, 'GeoIAN · Clasificador LiDAR · https://ayam-arias.github.io/clasificador-lidar/', 'Módulo: ' + mod, 'Generada: ' + stamp(), 'Puntos: ' + D.n, '', ...logLines, '', 'Puntos editados manualmente (neto): ' + manual, 'Conteo final por clase:'];
    for (let c = 0; c < 256; c++) if (cnt[c]) L.push('  ' + c + ' ' + code(c) + ': ' + cnt[c]);
    if (segs.length) { L.push('', 'Objetos segmentados: ' + segs.length); const by = {}; segs.forEach(s => by[s.tipo] = (by[s.tipo] || 0) + 1); Object.entries(by).forEach(([k, v]) => L.push('  ' + k + ': ' + v)); }
    return save([L.join('\r\n') + '\r\n'], D.name + '_Bitacora.txt');
  }
  const R = rows();
  if (kind === 'las') {
    const sub = R.length === D.n ? D : subset(D, R);
    const c = R.length === D.n ? cls : Uint8Array.from(R, i => cls[i]);
    const w = LasIO.writeLAS(Object.assign({}, sub, { epsg: D.meta.epsg || D.epsg, zDirty: D.zDirty }), c);
    if (w.clamped) toast(w.clamped + ' puntos con clase > 31 quedaron como 1 (el formato de punto 0–5 del original sólo admite 0–31)', 6000);
    return save([w.buffer], base + '.las', 'application/octet-stream');
  }
  if (kind === 'csv') return save(chunks(R, i => [pnum(i), f3(D.Y[i]), f3(D.X[i]), f3(D.Z[i]), code(cls[i])].join(',')), base + '_PNEZD.csv');
  if (kind === 'txt') { const s = $('sep').value === '\\t' ? '\t' : $('sep').value; return save(chunks(R, i => [pnum(i), f3(D.Y[i]), f3(D.X[i]), f3(D.Z[i]), code(cls[i])].join(s)), base + '_PNEZD.txt'); }
  if (R.length > 1000000 && (kind === 'xml' || kind === 'scr') && !confirm('Son ' + fmtN(R.length) + ' puntos: el archivo será muy pesado para Civil 3D. ¿Exportar igual?')) return;
  if (kind === 'scr') {
    const by = {}; R.forEach(i => (by[cls[i]] = by[cls[i]] || []).push(i));
    const parts = ['_.SETVAR CMDECHO 0\r\n_.SETVAR OSMODE 0\r\n_.SETVAR PDMODE 3\r\n_.SETVAR PDSIZE 0.4\r\n'];
    Object.keys(by).forEach(c => { parts.push('_.-LAYER _M PTO_' + code(+c) + ' \r\n'); parts.push(...chunks(by[c], i => '_.POINT ' + f3(D.X[i]) + ',' + f3(D.Y[i]) + ',' + f3(D.Z[i]))); });
    parts.push('_.-LAYER _S 0 \r\n_.ZOOM _E\r\n_.SETVAR CMDECHO 1\r\n');
    return save(parts, base + '.scr');
  }
  if (kind === 'xml') {
    const d = new Date(), ds = d.toISOString().slice(0, 10), ts = d.toTimeString().slice(0, 8);
    const head = ['<?xml version="1.0" encoding="UTF-8"?>', '<LandXML xmlns="http://www.landxml.org/schema/LandXML-1.2" version="1.2" date="' + ds + '" time="' + ts + '">',
      '<Units><Metric areaUnit="squareMeter" linearUnit="meter" volumeUnit="cubicMeter" temperatureUnit="celsius" pressureUnit="milliBars" angularUnit="decimal degrees" directionUnit="decimal degrees"/></Units>',
      '<Application name="GeoIAN Clasificador LiDAR" manufacturer="Ian Arias Carrasco · GeoIAN"/>', '<CgPoints>'].join('\r\n') + '\r\n';
    return save(chunks(R, i => '<CgPoint name="' + pnum(i) + '" desc="' + code(cls[i]) + '" code="' + code(cls[i]) + '">' + f3(D.Y[i]) + ' ' + f3(D.X[i]) + ' ' + f3(D.Z[i]) + '</CgPoint>', head, '</CgPoints>\r\n</LandXML>\r\n'), base + '.xml', 'application/xml');
  }
}
function subset(d, R) {
  const n = R.length, o = { n, meta: d.meta, headerBytes: d.headerBytes, evlr: d.evlr, I: null, RGB: null, RN: null };
  o.X = Float64Array.from(R, i => d.X[i]); o.Y = Float64Array.from(R, i => d.Y[i]); o.Z = Float64Array.from(R, i => d.Z[i]);
  if (d.I) o.I = Uint16Array.from(R, i => d.I[i]); if (d.RN) o.RN = Uint8Array.from(R, i => d.RN[i]);
  if (d.RGB) { o.RGB = new Uint8Array(n * 3); R.forEach((i, k) => { o.RGB[3 * k] = d.RGB[3 * i]; o.RGB[3 * k + 1] = d.RGB[3 * i + 1]; o.RGB[3 * k + 2] = d.RGB[3 * i + 2]; }); }
  if (d.recs) { const L = d.meta.recLen; o.recs = new Uint8Array(n * L); R.forEach((i, k) => o.recs.set(d.recs.subarray(i * L, i * L + L), k * L)); }
  return o;
}
$('eLas').onclick = () => exp('las'); $('eCsv').onclick = () => exp('csv'); $('eTxt').onclick = () => exp('txt'); $('eXml').onclick = () => exp('xml'); $('eScr').onclick = () => exp('scr'); $('eLog').onclick = () => exp('log');

// ---------- Entrada de archivos
$('file').onchange = e => { const f = e.target.files[0]; if (f) loadFile(f); e.target.value = ''; };
const drop = $('drop');
['dragenter', 'dragover'].forEach(t => document.addEventListener(t, e => { e.preventDefault(); drop.classList.add('over'); }));
['dragleave', 'drop'].forEach(t => document.addEventListener(t, e => { e.preventDefault(); if (t === 'drop' || e.target === document.documentElement) drop.classList.remove('over'); }));
document.addEventListener('drop', e => { const f = e.dataTransfer && e.dataTransfer.files[0]; if (f) loadFile(f); });
$('demo').onclick = loadDemo;
window.addEventListener('resize', () => { draw(); drawProf(); drawLong(); drawTrans(); });

// ---------- Inicio
const startMod = ['als', 'bati', 'tls', 'red'].includes(location.hash.slice(1)) ? location.hash.slice(1) : 'als';
setMod(startMod, true);
fillSel(); updSel(); draw(); drawProf(); drawLong(); drawTrans(); buildLayers(); ramp();
detectEngine();
loadDemo();
window.GeoIANLidar = { get D() { return D; }, get cls() { return cls; }, get feats() { return feats; }, get segs() { return segs; }, get eje() { return eje; }, get LP() { return LP; }, get secs() { return secs; }, get red() { return red; }, get model() { return model; }, setMod, finishEje: v => { ejeTmp = v; finishEje(); }, setPvi: p => { pvi = p; drawLong(); drawTrans(); }, buildGLB, allFeats };
