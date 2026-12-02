/* GeoIAN · Clasificador LiDAR — escritores de geometría y modelos
   GeoJSON · Shapefile (.zip) · DXF R12 · KML · LandXML (eje + perfil) · ESRI ASCII Grid · glTF binario (.glb)
   Autor: Ian Arias Carrasco (GeoIAN) · Licencia MIT */

const enc = new TextEncoder();

/* ---------- ZIP (método "store", sin compresión) ---------- */
const CRC = (() => { const t = new Uint32Array(256); for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320 ^ (c >>> 1) : c >>> 1; t[n] = c >>> 0; } return t; })();
function crc32(u8) { let c = 0xFFFFFFFF; for (let i = 0; i < u8.length; i++) c = CRC[(c ^ u8[i]) & 255] ^ (c >>> 8); return (c ^ 0xFFFFFFFF) >>> 0; }
export function zip(files) { // files: [{name, data: Uint8Array|string}]
  const parts = [], central = []; let off = 0;
  const d = new Date(), dt = ((d.getFullYear() - 1980) << 9 | (d.getMonth() + 1) << 5 | d.getDate()), tm = (d.getHours() << 11 | d.getMinutes() << 5 | (d.getSeconds() >> 1));
  for (const f of files) {
    const data = typeof f.data === 'string' ? enc.encode(f.data) : f.data, nm = enc.encode(f.name), crc = crc32(data);
    const h = new DataView(new ArrayBuffer(30)); h.setUint32(0, 0x04034b50, true); h.setUint16(4, 20, true); h.setUint16(6, 0x0800, true); h.setUint16(10, tm, true); h.setUint16(12, dt, true); h.setUint32(14, crc, true); h.setUint32(18, data.length, true); h.setUint32(22, data.length, true); h.setUint16(26, nm.length, true);
    parts.push(new Uint8Array(h.buffer), nm, data);
    const c = new DataView(new ArrayBuffer(46)); c.setUint32(0, 0x02014b50, true); c.setUint16(4, 20, true); c.setUint16(6, 20, true); c.setUint16(8, 0x0800, true); c.setUint16(12, tm, true); c.setUint16(14, dt, true); c.setUint32(16, crc, true); c.setUint32(20, data.length, true); c.setUint32(24, data.length, true); c.setUint16(28, nm.length, true); c.setUint32(42, off, true);
    central.push(new Uint8Array(c.buffer), nm);
    off += 30 + nm.length + data.length;
  }
  const cs = central.reduce((s, a) => s + a.length, 0);
  const e = new DataView(new ArrayBuffer(22)); e.setUint32(0, 0x06054b50, true); e.setUint16(8, files.length, true); e.setUint16(10, files.length, true); e.setUint32(12, cs, true); e.setUint32(16, off, true);
  return new Blob([...parts, ...central, new Uint8Array(e.buffer)], { type: 'application/zip' });
}

/* ---------- UTM -> geográficas (Snyder, 1987) para KML ---------- */
export function utmToGeo(E, N, zone, south) {
  const a = 6378137, f = 1 / 298.257222101, k0 = 0.9996, e2 = f * (2 - f), ep2 = e2 / (1 - e2);
  const x = E - 500000, y = south ? N - 10000000 : N, M = y / k0, mu = M / (a * (1 - e2 / 4 - 3 * e2 * e2 / 64 - 5 * e2 ** 3 / 256));
  const e1 = (1 - Math.sqrt(1 - e2)) / (1 + Math.sqrt(1 - e2));
  const p1 = mu + (3 * e1 / 2 - 27 * e1 ** 3 / 32) * Math.sin(2 * mu) + (21 * e1 * e1 / 16 - 55 * e1 ** 4 / 32) * Math.sin(4 * mu) + (151 * e1 ** 3 / 96) * Math.sin(6 * mu) + (1097 * e1 ** 4 / 512) * Math.sin(8 * mu);
  const C1 = ep2 * Math.cos(p1) ** 2, T1 = Math.tan(p1) ** 2, N1 = a / Math.sqrt(1 - e2 * Math.sin(p1) ** 2), R1 = a * (1 - e2) / (1 - e2 * Math.sin(p1) ** 2) ** 1.5, D = x / (N1 * k0);
  const lat = p1 - (N1 * Math.tan(p1) / R1) * (D * D / 2 - (5 + 3 * T1 + 10 * C1 - 4 * C1 * C1 - 9 * ep2) * D ** 4 / 24 + (61 + 90 * T1 + 298 * C1 + 45 * T1 * T1 - 252 * ep2 - 3 * C1 * C1) * D ** 6 / 720);
  const lon = (D - (1 + 2 * T1 + C1) * D ** 3 / 6 + (5 - 2 * C1 + 28 * T1 - 3 * C1 * C1 + 8 * ep2 + 24 * T1 * T1) * D ** 5 / 120) / Math.cos(p1);
  return [zone * 6 - 183 + lon * 180 / Math.PI, lat * 180 / Math.PI];
}

/* ---------- GeoJSON ---------- */
export function geojson(feats, epsg, name) {
  const fc = { type: 'FeatureCollection', name: name || 'GeoIAN_LiDAR', features: feats.map(f => ({ type: 'Feature', properties: Object.assign({ capa: f.layer }, f.props), geometry: { type: f.geom.type, coordinates: f.geom.coords } })) };
  if (epsg) fc.crs = { type: 'name', properties: { name: 'urn:ogc:def:crs:EPSG::' + epsg } };
  return JSON.stringify(fc);
}

/* ---------- DXF R12 (ASCII) ---------- */
const ACI = { EDIFICACIONES: 1, ARBOLES_CIMA: 3, ARBOLES_COPA: 3, POSTES: 6, TORRES: 30, MUROS: 5, CABLES: 4, CUERPOS_AGUA: 150, CURVAS_NIVEL: 8, CURVAS_MAESTRAS: 9, ISOBATAS: 140, OBJETOS_SUMERGIDOS: 210, EJE: 2, PERFIL_TERRENO: 32, RASANTE: 1, TRANSVERSALES: 4, ESTRUCTURAS_ELEVADAS: 40, PUENTES: 34 };
export class DXF {
  constructor() { this.e = []; this.layers = new Set(); }
  _c(layer, col) { this.layers.add(layer); return ['8', layer, '62', String(col || ACI[layer] || 7)]; }
  poly(layer, pts, closed, col) { if (pts.length < 2) return; const is3 = pts.some(p => p.length > 2);
    this.e.push('0', 'POLYLINE', ...this._c(layer, col), '66', '1', '10', '0', '20', '0', '30', '0', '70', String((closed ? 1 : 0) | (is3 ? 8 : 0)));
    for (const p of pts) this.e.push('0', 'VERTEX', '8', layer, '10', p[0].toFixed(3), '20', p[1].toFixed(3), '30', (p[2] || 0).toFixed(3), '70', is3 ? '32' : '0');
    this.e.push('0', 'SEQEND', '8', layer); }
  point(layer, p, col) { this.e.push('0', 'POINT', ...this._c(layer, col), '10', p[0].toFixed(3), '20', p[1].toFixed(3), '30', (p[2] || 0).toFixed(3)); }
  circle(layer, p, r, col) { this.e.push('0', 'CIRCLE', ...this._c(layer, col), '10', p[0].toFixed(3), '20', p[1].toFixed(3), '30', (p[2] || 0).toFixed(3), '40', r.toFixed(3)); }
  text(layer, x, y, h, s, rot, align, col) { // align: 0 izq, 1 centro, 2 der
    const t = ['0', 'TEXT', ...this._c(layer, col), '10', x.toFixed(3), '20', y.toFixed(3), '30', '0', '40', h.toFixed(3), '1', String(s).replace(/[\r\n]/g, ' '), '50', (rot || 0).toFixed(2)];
    if (align) t.push('72', String(align), '11', x.toFixed(3), '21', y.toFixed(3), '31', '0');
    this.e.push(...t); }
  toString() {
    const L = [...this.layers];
    const tables = ['0', 'SECTION', '2', 'TABLES', '0', 'TABLE', '2', 'LAYER', '70', String(L.length), ...L.flatMap(l => ['0', 'LAYER', '2', l, '70', '0', '62', String(ACI[l] || 7), '6', 'CONTINUOUS']), '0', 'ENDTAB', '0', 'ENDSEC'];
    return ['0', 'SECTION', '2', 'HEADER', '9', '$ACADVER', '1', 'AC1009', '9', '$INSUNITS', '70', '6', '0', 'ENDSEC', ...tables, '0', 'SECTION', '2', 'ENTITIES', ...this.e, '0', 'ENDSEC', '0', 'EOF'].join('\r\n') + '\r\n';
  }
}
export function dxfFromFeatures(feats, dx) {
  dx = dx || new DXF();
  for (const f of feats) {
    const g = f.geom, L = f.layer;
    if (g.type === 'Point') { dx.point(L, g.coords); const lab = f.props.altura != null ? 'h=' + f.props.altura.toFixed(1) : ''; if (lab) dx.text(L + '_TXT', g.coords[0] + 0.5, g.coords[1] + 0.5, 0.8, lab); if (f.props.diam_copa) dx.circle(L, g.coords, f.props.diam_copa / 2); }
    else if (g.type === 'LineString') dx.poly(L, g.coords, false);
    else if (g.type === 'Polygon') { for (const r of g.coords) dx.poly(L, r.slice(0, -1), true); if (f.props.altura != null && L === 'EDIFICACIONES') { const r = g.coords[0]; let x = 0, y = 0; r.forEach(p => { x += p[0]; y += p[1]; }); dx.text(L + '_TXT', x / r.length, y / r.length, 1, 'h=' + f.props.altura.toFixed(1) + ' m', 0, 1); } }
  }
  return dx;
}

/* ---------- KML ---------- */
export function kml(feats, epsg, name) {
  const u = window.LasIO.utmOf(epsg); if (!u) throw new Error('KML necesita un CRS UTM conocido (EPSG 5361, 5362, 327xx o 326xx)');
  const col = { EDIFICACIONES: 'ff3a44d9', ARBOLES_COPA: 'ff32af4c', CUERPOS_AGUA: 'ffed802f', CURVAS_NIVEL: 'ff7aa2c2', ISOBATAS: 'ffd8a921', MUROS: 'ffe8a921', EJE: 'ff2a77e8', TRANSVERSALES: 'ffd8a921' };
  const esc = s => String(s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
  const cc = p => { const [lo, la] = utmToGeo(p[0], p[1], u.zone, u.south); return lo.toFixed(7) + ',' + la.toFixed(7) + ',' + (p[2] || 0).toFixed(2); };
  const by = {}; feats.forEach(f => (by[f.layer] = by[f.layer] || []).push(f));
  let s = '<?xml version="1.0" encoding="UTF-8"?>\n<kml xmlns="http://www.opengis.net/kml/2.2"><Document><name>' + esc(name || 'GeoIAN LiDAR') + '</name>';
  Object.keys(col).forEach(k => s += '<Style id="' + k + '"><LineStyle><color>' + col[k] + '</color><width>2</width></LineStyle><PolyStyle><color>66' + col[k].slice(2) + '</color></PolyStyle></Style>');
  for (const [L, fs] of Object.entries(by)) {
    s += '<Folder><name>' + esc(L) + '</name>';
    for (const f of fs) {
      const ext = '<ExtendedData>' + Object.entries(f.props).map(([k, v]) => '<Data name="' + esc(k) + '"><value>' + esc(v) + '</value></Data>').join('') + '</ExtendedData>';
      const g = f.geom; let geo;
      if (g.type === 'Point') geo = '<Point><coordinates>' + cc(g.coords) + '</coordinates></Point>';
      else if (g.type === 'LineString') geo = '<LineString><tessellate>1</tessellate><coordinates>' + g.coords.map(cc).join(' ') + '</coordinates></LineString>';
      else geo = '<Polygon><outerBoundaryIs><LinearRing><coordinates>' + g.coords[0].map(cc).join(' ') + '</coordinates></LinearRing></outerBoundaryIs></Polygon>';
      s += '<Placemark><name>' + esc((f.props.tipo || L) + ' ' + (f.props.id ?? f.props.cota ?? '')) + '</name><styleUrl>#' + (col[L] ? L : 'EJE') + '</styleUrl>' + ext + geo + '</Placemark>';
    }
    s += '</Folder>';
  }
  return s + '</Document></kml>';
}

/* ---------- Shapefile (una capa por tipo de geometría) ---------- */
function shpLayer(fs, kind) { // kind: 1 punto, 3 polilínea, 5 polígono
  const recs = fs.map(f => {
    if (kind === 1) { const b = new DataView(new ArrayBuffer(20)); b.setInt32(0, 1, true); b.setFloat64(4, f.geom.coords[0], true); b.setFloat64(12, f.geom.coords[1], true); return { buf: b.buffer, box: [f.geom.coords[0], f.geom.coords[1], f.geom.coords[0], f.geom.coords[1]] }; }
    let parts = kind === 3 ? [f.geom.coords] : f.geom.coords.map((r, i) => { // anillo exterior en sentido horario
      let s = 0; for (let k = 0, j = r.length - 1; k < r.length; j = k++) s += (r[j][0] - r[k][0]) * (r[j][1] + r[k][1]); const cw = s < 0; return (i === 0) === cw ? r : r.slice().reverse(); });
    const np = parts.reduce((s, p) => s + p.length, 0), b = new DataView(new ArrayBuffer(44 + 4 * parts.length + 16 * np));
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity; parts.forEach(p => p.forEach(q => { if (q[0] < x0) x0 = q[0]; if (q[0] > x1) x1 = q[0]; if (q[1] < y0) y0 = q[1]; if (q[1] > y1) y1 = q[1]; }));
    b.setInt32(0, kind, true); [x0, y0, x1, y1].forEach((v, i) => b.setFloat64(4 + 8 * i, v, true)); b.setInt32(36, parts.length, true); b.setInt32(40, np, true);
    let o = 44, acc = 0; parts.forEach((p, i) => { b.setInt32(o + 4 * i, acc, true); acc += p.length; }); o += 4 * parts.length;
    parts.forEach(p => p.forEach(q => { b.setFloat64(o, q[0], true); b.setFloat64(o + 8, q[1], true); o += 16; }));
    return { buf: b.buffer, box: [x0, y0, x1, y1] };
  });
  const box = recs.reduce((B, r) => [Math.min(B[0], r.box[0]), Math.min(B[1], r.box[1]), Math.max(B[2], r.box[2]), Math.max(B[3], r.box[3])], [Infinity, Infinity, -Infinity, -Infinity]);
  const head = len => { const h = new DataView(new ArrayBuffer(100)); h.setInt32(0, 9994); h.setInt32(24, len / 2); h.setInt32(28, 1000, true); h.setInt32(32, kind, true); box.forEach((v, i) => h.setFloat64(36 + 8 * i, v, true)); return h.buffer; };
  const shpLen = 100 + recs.reduce((s, r) => s + 8 + r.buf.byteLength, 0), shx = new DataView(new ArrayBuffer(100 + 8 * recs.length)), shp = new Uint8Array(shpLen);
  shp.set(new Uint8Array(head(shpLen)), 0); new Uint8Array(shx.buffer).set(new Uint8Array(head(100 + 8 * recs.length)), 0);
  let o = 100; recs.forEach((r, i) => { const dv = new DataView(shp.buffer, o, 8); dv.setInt32(0, i + 1); dv.setInt32(4, r.buf.byteLength / 2); shx.setInt32(100 + 8 * i, o / 2); shx.setInt32(104 + 8 * i, r.buf.byteLength / 2); shp.set(new Uint8Array(r.buf), o + 8); o += 8 + r.buf.byteLength; });
  return { shp, shx: new Uint8Array(shx.buffer), dbf: dbf(fs.map(f => Object.assign({ capa: f.layer }, f.props))) };
}
function dbf(rows) {
  const keys = []; rows.forEach(r => Object.keys(r).forEach(k => { if (!keys.includes(k)) keys.push(k); }));
  const used = new Set(), fields = keys.map(k => { let nm = k.toUpperCase().replace(/[^A-Z0-9_]/g, '_').slice(0, 10), t = 1; while (used.has(nm)) nm = nm.slice(0, 8) + '_' + (t++); used.add(nm);
    const num = rows.every(r => r[k] == null || typeof r[k] === 'number'); return { k, nm, num, len: num ? 18 : Math.min(254, Math.max(10, ...rows.map(r => enc.encode(String(r[k] ?? '')).length))), dec: num ? 3 : 0 }; });
  const recLen = 1 + fields.reduce((s, f) => s + f.len, 0), hl = 32 + 32 * fields.length + 1, out = new Uint8Array(hl + recLen * rows.length + 1), dv = new DataView(out.buffer), d = new Date();
  out[0] = 3; out[1] = d.getFullYear() - 1900; out[2] = d.getMonth() + 1; out[3] = d.getDate(); dv.setUint32(4, rows.length, true); dv.setUint16(8, hl, true); dv.setUint16(10, recLen, true); out[29] = 0x00;
  fields.forEach((f, i) => { const b = 32 + 32 * i; for (let c = 0; c < f.nm.length; c++) out[b + c] = f.nm.charCodeAt(c); out[b + 11] = (f.num ? 'N' : 'C').charCodeAt(0); out[b + 16] = f.len; out[b + 17] = f.dec; });
  out[hl - 1] = 0x0D;
  rows.forEach((r, i) => { let o = hl + i * recLen; out[o++] = 0x20;
    for (const f of fields) { let s; if (f.num) { s = r[f.k] == null || !isFinite(r[f.k]) ? '' : Number(r[f.k]).toFixed(3); s = s.padStart(f.len).slice(-f.len); out.set(enc.encode(s), o); }
      else { const by = enc.encode(String(r[f.k] ?? '')).slice(0, f.len); out.fill(0x20, o, o + f.len); out.set(by, o); } o += f.len; } });
  out[out.length - 1] = 0x1A; return out;
}
export function shapefileZip(feats, epsg, base) {
  const files = [], prj = window.LasIO.wktFor(epsg);
  const groups = {}; feats.forEach(f => { const k = f.geom.type === 'Point' ? 1 : f.geom.type === 'LineString' ? 3 : 5; const key = f.layer + '|' + k; (groups[key] = groups[key] || []).push(f); });
  for (const [key, fs] of Object.entries(groups)) {
    const [layer, k] = key.split('|'); const nm = (base ? base + '_' : '') + layer, r = shpLayer(fs, +k);
    files.push({ name: nm + '.shp', data: r.shp }, { name: nm + '.shx', data: r.shx }, { name: nm + '.dbf', data: r.dbf }, { name: nm + '.cpg', data: 'UTF-8' });
    if (prj) files.push({ name: nm + '.prj', data: prj });
  }
  files.push({ name: 'LEEME.txt', data: 'Exportado con GeoIAN · Clasificador LiDAR (https://ayam-arias.github.io/clasificador-lidar/)\r\nCRS: ' + (epsg ? 'EPSG:' + epsg : 'no declarado') + '\r\nUna capa por tipo de objeto y geometría. Las cotas (z_base, z_techo, altura...) están en la tabla de atributos.\r\n' });
  return zip(files);
}

/* ---------- ESRI ASCII Grid ---------- */
export function asc(R, nodata = -9999) {
  const rows = ['ncols ' + R.W, 'nrows ' + R.H, 'xllcorner ' + R.x0.toFixed(3), 'yllcorner ' + R.y0.toFixed(3), 'cellsize ' + R.cs, 'NODATA_value ' + nodata];
  const parts = [rows.join('\r\n') + '\r\n'];
  for (let j = R.H - 1; j >= 0; j--) { let s = ''; for (let i = 0; i < R.W; i++) { const v = R.z[i + R.W * j]; s += (isFinite(v) ? v.toFixed(3) : nodata) + (i < R.W - 1 ? ' ' : ''); } parts.push(s + '\r\n'); }
  return parts;
}

/* ---------- LandXML 1.2: eje + perfil del terreno + rasante ---------- */
export function landxmlAlignment(al, prof, rasante, epsg, name) {
  const d = new Date(), f = v => v.toFixed(3);
  let s = '<?xml version="1.0" encoding="UTF-8"?>\r\n<LandXML xmlns="http://www.landxml.org/schema/LandXML-1.2" version="1.2" date="' + d.toISOString().slice(0, 10) + '" time="' + d.toTimeString().slice(0, 8) + '">\r\n';
  s += '<Units><Metric areaUnit="squareMeter" linearUnit="meter" volumeUnit="cubicMeter" temperatureUnit="celsius" pressureUnit="milliBars" angularUnit="decimal degrees" directionUnit="decimal degrees"/></Units>\r\n';
  if (epsg) s += '<CoordinateSystem epsgCode="' + epsg + '"/>\r\n';
  s += '<Application name="GeoIAN Clasificador LiDAR" manufacturer="Ian Arias Carrasco · GeoIAN"/>\r\n<Alignments name="GeoIAN">\r\n<Alignment name="' + (name || 'Eje LiDAR') + '" length="' + f(al.L) + '" staStart="0">\r\n<CoordGeom>\r\n';
  for (let k = 0; k < al.v.length - 1; k++) s += '<Line staStart="' + f(al.cum[k]) + '" length="' + f(al.cum[k + 1] - al.cum[k]) + '"><Start>' + f(al.v[k][1]) + ' ' + f(al.v[k][0]) + '</Start><End>' + f(al.v[k + 1][1]) + ' ' + f(al.v[k + 1][0]) + '</End></Line>\r\n';
  s += '</CoordGeom>\r\n<Profile name="Perfil longitudinal">\r\n<ProfSurf name="Terreno LiDAR"><PntList2D>' + prof.filter(p => isFinite(p.zt)).map(p => f(p.s) + ' ' + f(p.zt)).join(' ') + '</PntList2D></ProfSurf>\r\n';
  if (rasante && rasante.length >= 2) s += '<ProfAlign name="Rasante">' + rasante.map(p => '<PVI>' + f(p.s) + ' ' + f(p.z) + '</PVI>').join('') + '</ProfAlign>\r\n';
  return s + '</Profile>\r\n</Alignment>\r\n</Alignments>\r\n</LandXML>\r\n';
}

/* ---------- glTF binario (.glb) ---------- */
// meshes: [{name, pos: Float32Array (x,y,z Y-arriba), idx?: Uint32Array, color:[r,g,b] 0-1}]
export function glb(meshes, extras) {
  const bufs = [], views = [], acc = [], mats = [], nodes = [], gmeshes = []; let off = 0;
  const matKey = new Map();
  const push = (arr, target) => { const pad = (4 - (arr.byteLength % 4)) % 4; views.push({ buffer: 0, byteOffset: off, byteLength: arr.byteLength, target }); bufs.push(new Uint8Array(arr.buffer, arr.byteOffset, arr.byteLength)); if (pad) bufs.push(new Uint8Array(pad)); off += arr.byteLength + pad; return views.length - 1; };
  for (const m of meshes) {
    if (!m.pos.length) continue;
    let mn = [Infinity, Infinity, Infinity], mx = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < m.pos.length; i += 3) for (let k = 0; k < 3; k++) { const v = m.pos[i + k]; if (v < mn[k]) mn[k] = v; if (v > mx[k]) mx[k] = v; }
    const pv = push(m.pos, 34962); acc.push({ bufferView: pv, componentType: 5126, count: m.pos.length / 3, type: 'VEC3', min: mn, max: mx }); const pa = acc.length - 1;
    const prim = { attributes: { POSITION: pa }, mode: 4 };
    if (m.idx) { const iv = push(m.idx, 34963); acc.push({ bufferView: iv, componentType: 5125, count: m.idx.length, type: 'SCALAR' }); prim.indices = acc.length - 1; }
    const ck = m.color.join(','); if (!matKey.has(ck)) { mats.push({ name: m.matName || 'Material ' + mats.length, pbrMetallicRoughness: { baseColorFactor: [...m.color, 1], metallicFactor: 0, roughnessFactor: 0.85 }, doubleSided: true }); matKey.set(ck, mats.length - 1); }
    prim.material = matKey.get(ck);
    gmeshes.push({ name: m.name, primitives: [prim] }); nodes.push({ name: m.name, mesh: gmeshes.length - 1, extras: m.extras || undefined });
  }
  const json = { asset: { version: '2.0', generator: 'GeoIAN Clasificador LiDAR' }, scene: 0, scenes: [{ name: 'LiDAR LOD1', nodes: nodes.map((_, i) => i), extras }], nodes, meshes: gmeshes, materials: mats, accessors: acc, bufferViews: views, buffers: [{ byteLength: off }] };
  let js = enc.encode(JSON.stringify(json)); const jp = (4 - js.length % 4) % 4; if (jp) { const t = new Uint8Array(js.length + jp); t.set(js); t.fill(0x20, js.length); js = t; }
  const total = 12 + 8 + js.length + 8 + off, out = new Uint8Array(total), dv = new DataView(out.buffer);
  dv.setUint32(0, 0x46546C67, true); dv.setUint32(4, 2, true); dv.setUint32(8, total, true);
  dv.setUint32(12, js.length, true); dv.setUint32(16, 0x4E4F534A, true); out.set(js, 20);
  let o = 20 + js.length; dv.setUint32(o, off, true); dv.setUint32(o + 4, 0x004E4942, true); o += 8;
  for (const b of bufs) { out.set(b, o); o += b.length; }
  return out;
}

/* ---------- Constructores de malla (LOD1) ---------- */
function earcut(ring) { // triangulación por recorte de orejas de un polígono simple (2D), devuelve índices
  const n = ring.length; if (n < 3) return [];
  let s = 0; for (let i = 0, j = n - 1; i < n; j = i++) s += (ring[j][0] - ring[i][0]) * (ring[j][1] + ring[i][1]);
  const V = []; for (let i = 0; i < n; i++) V.push(s > 0 ? i : n - 1 - i); // CCW
  const tri = [], cr = (a, b, c) => (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
  const inT = (p, a, b, c) => cr(a, b, p) >= 0 && cr(b, c, p) >= 0 && cr(c, a, p) >= 0;
  let guard = 0;
  while (V.length > 3 && guard++ < 10000) {
    let cut = false;
    for (let i = 0; i < V.length; i++) {
      const a = ring[V[(i + V.length - 1) % V.length]], b = ring[V[i]], c = ring[V[(i + 1) % V.length]];
      if (cr(a, b, c) <= 0) continue;
      let ok = true; for (let k = 0; k < V.length; k++) { const q = V[k]; if (q === V[i] || q === V[(i + 1) % V.length] || q === V[(i + V.length - 1) % V.length]) continue; if (inT(ring[q], a, b, c)) { ok = false; break; } }
      if (!ok) continue;
      tri.push(V[(i + V.length - 1) % V.length], V[i], V[(i + 1) % V.length]); V.splice(i, 1); cut = true; break;
    }
    if (!cut) break;
  }
  if (V.length === 3) tri.push(V[0], V[1], V[2]);
  return tri;
}
// coordenadas del proyecto (E,N,Z) -> glTF (x = E-E0, y = Z-Z0, z = -(N-N0))
export function meshBuilder(o) {
  const T = (e, n, z) => [e - o[0], z - o[2], -(n - o[1])];
  const tris = []; // listas planas de vértices (no indexado = sombreado plano)
  const quad = (a, b, c, d) => tris.push(...a, ...b, ...c, ...a, ...c, ...d);
  return {
    extrude(ring, zb, zt) {
      const r = ring[0][0] === ring[ring.length - 1][0] && ring[0][1] === ring[ring.length - 1][1] ? ring.slice(0, -1) : ring.slice();
      let s = 0; for (let i = 0, j = r.length - 1; i < r.length; j = i++) s += (r[j][0] - r[i][0]) * (r[j][1] + r[i][1]); if (s < 0) r.reverse(); // CCW
      for (let i = 0; i < r.length; i++) { const a = r[i], b = r[(i + 1) % r.length]; quad(T(a[0], a[1], zb), T(b[0], b[1], zb), T(b[0], b[1], zt), T(a[0], a[1], zt)); }
      const id = earcut(r); for (let k = 0; k < id.length; k += 3) { tris.push(...T(r[id[k]][0], r[id[k]][1], zt), ...T(r[id[k + 1]][0], r[id[k + 1]][1], zt), ...T(r[id[k + 2]][0], r[id[k + 2]][1], zt)); }
      return this;
    },
    cylinder(x, y, zb, zt, rad, seg = 8) { for (let i = 0; i < seg; i++) { const a = i / seg * 6.2832, b = (i + 1) / seg * 6.2832; quad(T(x + rad * Math.cos(a), y + rad * Math.sin(a), zb), T(x + rad * Math.cos(b), y + rad * Math.sin(b), zb), T(x + rad * Math.cos(b), y + rad * Math.sin(b), zt), T(x + rad * Math.cos(a), y + rad * Math.sin(a), zt)); } return this; },
    cone(x, y, zb, zt, rad, seg = 10) { const apex = T(x, y, zt); for (let i = 0; i < seg; i++) { const a = i / seg * 6.2832, b = (i + 1) / seg * 6.2832; tris.push(...T(x + rad * Math.cos(a), y + rad * Math.sin(a), zb), ...T(x + rad * Math.cos(b), y + rad * Math.sin(b), zb), ...apex); tris.push(...T(x, y, zb), ...T(x + rad * Math.cos(b), y + rad * Math.sin(b), zb), ...T(x + rad * Math.cos(a), y + rad * Math.sin(a), zb)); } return this; },
    out() { return Float32Array.from(tris); }
  };
}
export function terrainMesh(R, o, maxN = 180) {
  const st = Math.max(1, Math.ceil(Math.max(R.W, R.H) / maxN)), w = Math.ceil(R.W / st), h = Math.ceil(R.H / st);
  const pos = new Float32Array(w * h * 3), ok = new Uint8Array(w * h);
  for (let j = 0; j < h; j++) for (let i = 0; i < w; i++) { const ii = Math.min(R.W - 1, i * st), jj = Math.min(R.H - 1, j * st), v = R.z[ii + R.W * jj], k = i + w * j;
    const e = R.x0 + (ii + 0.5) * R.cs, n = R.y0 + (jj + 0.5) * R.cs; pos[3 * k] = e - o[0]; pos[3 * k + 1] = (isFinite(v) ? v : o[2]) - o[2]; pos[3 * k + 2] = -(n - o[1]); ok[k] = isFinite(v) ? 1 : 0; }
  const idx = []; for (let j = 0; j < h - 1; j++) for (let i = 0; i < w - 1; i++) { const a = i + w * j, b = a + 1, c = a + w, d = c + 1; if (ok[a] && ok[b] && ok[c] && ok[d]) idx.push(a, d, b, a, c, d); }
  return { pos, idx: Uint32Array.from(idx) };
}
