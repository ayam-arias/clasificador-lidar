/* GeoIAN · Clasificador LiDAR — visor 3D (three.js) con selección, picking, EDL, vistas y capas vectoriales */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/OrbitControls.js';

export function createViewer(host, api) {
  const renderer = new THREE.WebGLRenderer({ antialias: false, preserveDrawingBuffer: false });
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
  host.prepend(renderer.domElement);
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(50, 1, 0.1, 1e6);
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = false;
  controls.screenSpacePanning = true;
  const geom = new THREE.BufferGeometry();
  const mat = new THREE.PointsMaterial({ size: 3, vertexColors: true, sizeAttenuation: false });
  const pts = new THREE.Points(geom, mat);
  pts.frustumCulled = false;
  scene.add(pts);
  let idx = new Int32Array(0), pos = null, col = null, center = [0, 0, 0], exag = 1, radius = 100;
  const box = host.querySelector('.box3');

  function bg() { const c = getComputedStyle(document.documentElement).getPropertyValue('--cv').trim() || '#F7F9FB'; scene.background = new THREE.Color(c); }
  // ---- Eye-Dome Lighting (Boucheny, 2009): sombreado por discontinuidad de profundidad, sin normales
  let edl = false, edlStr = 1.0;
  const rt = new THREE.WebGLRenderTarget(4, 4, { depthTexture: new THREE.DepthTexture(4, 4), samples: 0 });
  rt.depthTexture.type = THREE.UnsignedIntType;
  const edlMat = new THREE.ShaderMaterial({
    uniforms: { tColor: { value: rt.texture }, tDepth: { value: rt.depthTexture }, near: { value: 0.1 }, far: { value: 1000 }, px: { value: new THREE.Vector2(1, 1) }, str: { value: 1 } },
    vertexShader: 'varying vec2 vUv; void main(){ vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }',
    fragmentShader: `uniform sampler2D tColor; uniform sampler2D tDepth; uniform float near; uniform float far; uniform vec2 px; uniform float str; varying vec2 vUv;
      float lz(vec2 uv){ float d = texture2D(tDepth, uv).x; if (d >= 1.0) return -1.0; float z = (near * far) / (far - d * (far - near)); return log2(z); }
      void main(){ vec4 c = texture2D(tColor, vUv); float z0 = lz(vUv); if (z0 < 0.0) { gl_FragColor = c; return; }
        float r = 0.0; vec2 o[8]; o[0]=vec2(1.,0.);o[1]=vec2(-1.,0.);o[2]=vec2(0.,1.);o[3]=vec2(0.,-1.);o[4]=vec2(.7,.7);o[5]=vec2(-.7,.7);o[6]=vec2(.7,-.7);o[7]=vec2(-.7,-.7);
        for (int i = 0; i < 8; i++) { float z = lz(vUv + o[i] * px * 1.6); r += z < 0.0 ? 0.0 : max(0.0, z0 - z); }
        float sh = exp(-r * 300.0 * str * 0.01 * 8.0); gl_FragColor = vec4(c.rgb * sh, 1.0); }`,
    depthTest: false, depthWrite: false
  });
  const quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), edlMat), qScene = new THREE.Scene(), qCam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1); qScene.add(quad);
  function render() {
    if (!edl) { renderer.setRenderTarget(null); renderer.render(scene, camera); return; }
    const sz = renderer.getDrawingBufferSize(new THREE.Vector2());
    if (rt.width !== sz.x || rt.height !== sz.y) { rt.setSize(sz.x, sz.y); }
    renderer.setRenderTarget(rt); renderer.render(scene, camera); renderer.setRenderTarget(null);
    edlMat.uniforms.near.value = camera.near; edlMat.uniforms.far.value = camera.far; edlMat.uniforms.px.value.set(1 / sz.x, 1 / sz.y); edlMat.uniforms.str.value = edlStr;
    renderer.render(qScene, qCam);
  }
  // ---- capas vectoriales (eje, perfiles, huellas) en coordenadas del proyecto
  const overlay = new THREE.Group(); scene.add(overlay); let ovData = [];
  function buildOverlay() {
    overlay.children.forEach(o => { o.geometry.dispose(); o.material.dispose(); }); overlay.clear();
    for (const L of ovData) {
      if (L.pts.length < 2) continue;
      const a = new Float32Array(L.pts.length * 3); L.pts.forEach((p, k) => { a[3 * k] = p[0] - center[0]; a[3 * k + 1] = p[1] - center[1]; a[3 * k + 2] = ((p[2] ?? center[2]) - center[2]) * exag; });
      const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(a, 3));
      const ln = new THREE.Line(g, new THREE.LineBasicMaterial({ color: L.color || 0xE8772A, depthTest: !L.onTop, transparent: true, opacity: L.opacity ?? 1 }));
      if (L.closed) { ln.geometry.setAttribute('position', new THREE.BufferAttribute(Float32Array.from([...a, a[0], a[1], a[2]]), 3)); }
      ln.renderOrder = 5; overlay.add(ln);
    }
  }
  controls.addEventListener('change', render);

  function resize() {
    const w = host.clientWidth, h = host.clientHeight; if (!w || !h) return;
    renderer.setSize(w, h, false); renderer.domElement.style.width = w + 'px'; renderer.domElement.style.height = h + 'px';
    camera.aspect = w / h; camera.updateProjectionMatrix(); render();
  }
  new ResizeObserver(resize).observe(host);

  function buildPositions() {
    const D = api.data(); const n = idx.length;
    pos = new Float32Array(n * 3);
    for (let k = 0; k < n; k++) { const i = idx[k]; pos[3 * k] = D.X[i] - center[0]; pos[3 * k + 1] = D.Y[i] - center[1]; pos[3 * k + 2] = (D.Z[i] - center[2]) * exag; }
    geom.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    geom.computeBoundingSphere();
  }
  function refreshColors() {
    const n = idx.length;
    if (!col || col.length !== n * 3) { col = new Uint8Array(n * 3); geom.setAttribute('color', new THREE.BufferAttribute(col, 3, true)); }
    for (let k = 0; k < n; k++) { const c = api.color(idx[k]); col[3 * k] = c & 255; col[3 * k + 1] = (c >> 8) & 255; col[3 * k + 2] = (c >> 16) & 255; }
    geom.attributes.color.needsUpdate = true;
    // los puntos ocultos (clase apagada) se colapsan al centro con tamaño 0 no es posible en PointsMaterial: se filtran al reconstruir
    render();
  }
  function setIndices(list, keepView) {
    idx = list;
    const D = api.data();
    let x0 = Infinity, y0 = Infinity, z0 = Infinity, x1 = -Infinity, y1 = -Infinity, z1 = -Infinity;
    for (let k = 0; k < idx.length; k++) { const i = idx[k]; if (D.X[i] < x0) x0 = D.X[i]; if (D.X[i] > x1) x1 = D.X[i]; if (D.Y[i] < y0) y0 = D.Y[i]; if (D.Y[i] > y1) y1 = D.Y[i]; if (D.Z[i] < z0) z0 = D.Z[i]; if (D.Z[i] > z1) z1 = D.Z[i]; }
    if (!idx.length) { x0 = y0 = z0 = x1 = y1 = z1 = 0; }
    if (!keepView) { center = [(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2]; radius = Math.max(1, Math.hypot(x1 - x0, y1 - y0, (z1 - z0) * exag) / 2); }
    col = null;
    buildPositions(); buildOverlay(); refreshColors();
    if (!keepView) fit();
  }
  function fit() {
    const r = radius;
    controls.target.set(0, 0, 0);
    camera.position.set(r * 0.9, -r * 1.6, r * 1.1);
    camera.near = r / 2000; camera.far = r * 40; camera.updateProjectionMatrix();
    controls.update(); render();
  }
  function setExag(e) { exag = e; if (idx.length) { buildPositions(); buildOverlay(); render(); } }
  function setLines(list) { ovData = list || []; buildOverlay(); render(); }
  function setEDL(on, s) { edl = !!on; if (s != null) edlStr = s; render(); }
  function view(kind) {
    const r = radius; controls.target.set(0, 0, 0);
    if (kind === 'top') camera.position.set(0, -r * 0.002, r * 2.2);
    else if (kind === 'N') camera.position.set(0, -r * 2.2, r * 0.25);
    else if (kind === 'E') camera.position.set(-r * 2.2, 0, r * 0.25);
    else camera.position.set(r * 0.9, -r * 1.6, r * 1.1);
    camera.near = r / 2000; camera.far = r * 40; camera.updateProjectionMatrix(); controls.update(); render();
  }
  function shot() { render(); return renderer.domElement.toDataURL('image/png'); }
  function setSize(s) { mat.size = s; render(); }

  // ---- proyección a pantalla
  const M = new THREE.Matrix4();
  function project(cb) {
    camera.updateMatrixWorld(); M.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
    const e = M.elements, w = renderer.domElement.clientWidth, h = renderer.domElement.clientHeight, n = idx.length;
    for (let k = 0; k < n; k++) {
      const x = pos[3 * k], y = pos[3 * k + 1], z = pos[3 * k + 2];
      const cw = e[3] * x + e[7] * y + e[11] * z + e[15]; if (cw <= 0) continue;
      const sx = ((e[0] * x + e[4] * y + e[8] * z + e[12]) / cw * 0.5 + 0.5) * w;
      const sy = (0.5 - (e[1] * x + e[5] * y + e[9] * z + e[13]) / cw * 0.5) * h;
      cb(k, sx, sy, cw);
    }
  }
  const el = renderer.domElement;
  let down = null;
  el.addEventListener('pointerdown', ev => {
    const r = el.getBoundingClientRect();
    down = { x: ev.clientX - r.left, y: ev.clientY - r.top, sel: ev.shiftKey && ev.button === 0, moved: false, add: ev.ctrlKey || ev.metaKey };
    if (down.sel) { controls.enabled = false; el.setPointerCapture(ev.pointerId); }
  });
  el.addEventListener('pointermove', ev => {
    if (!down) return; const r = el.getBoundingClientRect(); const x = ev.clientX - r.left, y = ev.clientY - r.top;
    if (Math.abs(x - down.x) + Math.abs(y - down.y) > 4) down.moved = true;
    if (down.sel) { box.hidden = false; box.style.left = Math.min(x, down.x) + 'px'; box.style.top = Math.min(y, down.y) + 'px'; box.style.width = Math.abs(x - down.x) + 'px'; box.style.height = Math.abs(y - down.y) + 'px'; }
  });
  el.addEventListener('pointerup', ev => {
    if (!down) return; const d = down; down = null; controls.enabled = true; box.hidden = true;
    const r = el.getBoundingClientRect(); const x = ev.clientX - r.left, y = ev.clientY - r.top;
    if (d.sel && d.moved) {
      const ax = Math.min(x, d.x), bx = Math.max(x, d.x), ay = Math.min(y, d.y), by = Math.max(y, d.y), out = [];
      project((k, sx, sy) => { if (sx >= ax && sx <= bx && sy >= ay && sy <= by && api.visible(idx[k])) out.push(idx[k]); });
      api.onBox(out, true);
    } else if (!d.moved && ev.button === 0) {
      let best = -1, bd = Infinity; const R = Math.max(7, mat.size + 4);
      project((k, sx, sy, cw) => { const dd = (sx - x) ** 2 + (sy - y) ** 2; if (dd <= R * R && api.visible(idx[k])) { const score = cw + Math.sqrt(dd) * radius / 400; if (score < bd) { bd = score; best = k; } } });
      api.onPick(best >= 0 ? idx[best] : -1, ev.shiftKey);
    }
  });
  bg();
  return { setIndices, refreshColors, setExag, setSize, fit, resize, setLines, setEDL, view, shot, bg: () => { bg(); render(); }, count: () => idx.length };
}
