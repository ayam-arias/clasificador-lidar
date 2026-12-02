/* GeoIAN · barra "Ecosistema GeoIAN": enlaces entre todos los visualizadores publicados.
   Copia idéntica en cada repositorio (funciona sin conexión entre repos y también en local).
   Para agregar un visualizador nuevo, súmalo a la lista APPS en TODAS las copias.
   Autor: Ian Arias Carrasco (GeoIAN) · Licencia MIT */
(function () {
  'use strict';
  const BASE = 'https://ayam-arias.github.io/';
  const APPS = [
    { id: 'clasificador-lidar', t: 'Clasificador LiDAR', d: 'IA, aéreo, batimetría, SLAM y red eléctrica · perfiles · geometrías', i: 'M5 18h.01M9 14h.01M13 16h.01M17 10h.01M8 8h.01M15 6h.01M19 15h.01' },
    { id: 'visor-bim', t: 'Visor BIM', d: 'IFC 2x3 · 4 · 4.3 · 4D/5D · choques', i: 'M4 20V9l8-5 8 5v11M4 20h16M9 20v-6h6v6' },
    { id: 'geoian-terreno', t: 'GeoIAN Terreno', d: 'Simulador de geomensura por bloques', i: 'M3 19l5-8 4 5 3-4 6 7zM16 6a2 2 0 1 0 0 .01' },
    { id: 'mensuralab', t: 'MensuraLab', d: 'Laboratorio virtual de instrumental y GNSS', i: 'M12 3v4M12 7l-6 14M12 7l6 14M8 15h8' },
    { id: 'gnss-cti00335', t: 'GNSS, datum y proyecciones', d: 'Material interactivo · CTI00335', i: 'M12 3a9 9 0 1 0 0 18 9 9 0 0 0 0-18zM3 12h18M12 3c3 3 3 15 0 18' },
    { id: 'tbc-cti00335', t: 'TBC · Procesamiento GNSS', d: 'Guías de Trimble Business Center', i: 'M4 6h16M4 12h16M4 18h10' },
    { id: 'fotogrametria-aerocursos', t: 'Fotogrametría con drones', d: 'Curso modular RPAS', i: 'M4 9h4l2-3h4l2 3h4v10H4zM12 16a3 3 0 1 0 0-6 3 3 0 0 0 0 6z' },
    { id: 'monitor-sinluz', t: 'Monitor de cortes de luz', d: 'Datos SEC en tiempo casi real', i: 'M13 2L4 14h7l-1 8 9-12h-7z' },
    { id: 'geoia-geomatica-general-2026', t: 'Geomática General 2026', d: 'Libro abierto GeoIA', i: 'M4 5a2 2 0 0 1 2-2h13v16H6a2 2 0 0 0-2 2zM4 19V5' }
  ];
  const here = location.pathname.split('/').filter(Boolean);
  const cur = APPS.find(a => here.includes(a.id));
  // en local (python servidor_geoian.py) los repos hermanos se sirven desde la misma raíz
  const local = /^(localhost|127\.0\.0\.1|\[::1\])$/.test(location.hostname);
  const href = a => local ? '/' + a.id + '/' : BASE + a.id + '/';
  const css = `
  .geo-eco{background:linear-gradient(90deg,#0f1b33,#16264a);border-bottom:1px solid rgba(255,255,255,.08);font-family:Inter,"Segoe UI",system-ui,sans-serif;position:relative;z-index:30}
  .geo-eco .in{max-width:1560px;margin:0 auto;padding:6px 18px;display:flex;align-items:center;gap:8px;overflow-x:auto;scrollbar-width:thin}
  .geo-eco .lb{color:#9fb3d6;font-size:11px;letter-spacing:.8px;text-transform:uppercase;white-space:nowrap;margin-right:4px;font-weight:700}
  .geo-eco a{display:inline-flex;align-items:center;gap:6px;white-space:nowrap;text-decoration:none;color:#e6ecf5;font-size:12.5px;padding:5px 10px;border-radius:8px;background:rgba(255,255,255,.06);border:1px solid rgba(255,255,255,.08);transition:background .15s,border-color .15s}
  .geo-eco a:hover{background:rgba(232,119,42,.22);border-color:#E8772A}
  .geo-eco a.on{background:#E8772A;border-color:#E8772A;color:#fff;pointer-events:none}
  .geo-eco a,.geo-eco .lb{flex:none!important}.geo-eco a{display:inline-flex!important}
  .geo-eco a,.geo-eco-f a{position:static!important;width:auto!important;height:auto!important;line-height:1.2!important;box-sizing:border-box}
  .geo-eco svg,.geo-eco-f svg{position:static!important;margin:0!important;display:inline-block!important}
  .geo-eco svg{width:15px;height:15px;fill:none;stroke:currentColor;stroke-width:1.9;stroke-linecap:round;stroke-linejoin:round;flex:none}
  .geo-eco .gh{margin-left:auto;background:transparent;border-color:rgba(255,255,255,.18)}
  .geo-eco-f{position:fixed;top:10px;right:240px;z-index:40;font-family:Inter,"Segoe UI",system-ui,sans-serif}
  .geo-eco-f>button{background:#0f1b33;color:#e6ecf5;border:1px solid #E8772A;border-radius:20px;padding:6px 12px;font-size:12.5px;cursor:pointer;box-shadow:0 2px 10px rgba(0,0,0,.35)}
  .geo-eco-f .pn{display:none;position:absolute;right:0;top:36px;background:#0f1b33;border:1px solid rgba(255,255,255,.15);border-radius:12px;padding:8px;width:280px;box-shadow:0 6px 24px rgba(0,0,0,.45)}
  .geo-eco-f.open .pn{display:flex;flex-direction:column;gap:4px}
  .geo-eco-f a{display:flex;gap:8px;align-items:center;color:#e6ecf5;text-decoration:none;font-size:12.5px;padding:6px 8px;border-radius:8px}
  .geo-eco-f a:hover{background:rgba(232,119,42,.25)} .geo-eco-f a.on{background:#E8772A}
  .geo-eco-f svg{width:15px;height:15px;fill:none;stroke:currentColor;stroke-width:1.9;stroke-linecap:round;stroke-linejoin:round;flex:none}
  @media(max-width:700px){.geo-eco-f{top:auto;bottom:160px;right:auto;left:10px}.geo-eco-f .pn{top:auto;bottom:36px;left:0;right:auto}}
  @media print{.geo-eco,.geo-eco-f{display:none}}`;
  function mount() {
    if (document.querySelector('.geo-eco')) return;
    const st = document.createElement('style'); st.textContent = css; document.head.appendChild(st);
    const header0 = document.querySelector('header');
    const bar = document.createElement('nav'); bar.className = 'geo-eco'; bar.setAttribute('aria-label', 'Ecosistema de visualizadores GeoIAN');
    bar.innerHTML = '<div class="in"><span class="lb">Ecosistema GeoIAN</span>' + APPS.map(a => '<a href="' + href(a) + '" title="' + a.d + '"' + (cur && cur.id === a.id ? ' class="on" aria-current="page"' : '') + '><svg viewBox="0 0 24 24"><path d="' + a.i + '"/></svg>' + a.t + '</a>').join('') +
      '<a class="gh" href="https://github.com/ayam-arias' + (cur ? '/' + cur.id : '') + '" target="_blank" rel="noopener" title="Código abierto en GitHub"><svg viewBox="0 0 24 24"><path d="M8 7l-5 5 5 5M16 7l5 5-5 5M14 4l-4 16"/></svg>Código</a></div>';
    const header = document.querySelector('header');
    if (header && header.parentNode) { header.parentNode.insertBefore(bar, header.nextSibling); return; }
    // páginas a pantalla completa (juegos, visores sin encabezado): botón flotante con panel
    const f = document.createElement('div'); f.className = 'geo-eco-f';
    f.innerHTML = '<button type="button" aria-expanded="false">◆ Ecosistema GeoIAN</button><div class="pn">' + APPS.map(a => '<a href="' + href(a) + '" title="' + a.d + '"' + (cur && cur.id === a.id ? ' class="on"' : '') + '><svg viewBox="0 0 24 24"><path d="' + a.i + '"/></svg>' + a.t + '</a>').join('') + '</div>';
    const btn = f.querySelector('button'); btn.onclick = e => { e.stopPropagation(); const o = f.classList.toggle('open'); btn.setAttribute('aria-expanded', o); };
    document.addEventListener('click', e => { if (!f.contains(e.target)) f.classList.remove('open'); });
    document.body.appendChild(f);
  }
  window.GeoIANEcosistema = { APPS, href };
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', mount); else mount();
})();
