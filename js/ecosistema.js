/* GeoIAN · "Ecosistema GeoIAN": enlaces entre todos los visualizadores publicados.
   v2 (dic 2026): ya no hay barra superior ni botón flotante; los enlaces se muestran
   como pie de página al final del contenido, para no tapar botones en el celular.
   Copia idéntica en cada repositorio (funciona sin conexión entre repos y también en local).
   Para agregar un visualizador nuevo, súmalo a la lista APPS en TODAS las copias.
   Opcional: <div id="geo-eco"></div> donde se quiera ubicar el pie; si no existe,
   se inserta antes del <footer> final de la página o al final de <body>.
   Autor: Ian Arias Carrasco (GeoIAN) · Licencia MIT */
(function () {
  'use strict';
  const BASE = 'https://ayam-arias.github.io/';
  const APPS = [
    { id: 'clasificador-lidar', t: 'Clasificador LiDAR', d: 'IA, aéreo, batimetría, SLAM y red eléctrica · perfiles · geometrías', i: 'M5 18h.01M9 14h.01M13 16h.01M17 10h.01M8 8h.01M15 6h.01M19 15h.01' },
    { id: 'visor-bim', t: 'Visor BIM', d: 'IFC 2x3 · 4 · 4.3 · 4D/5D · choques', i: 'M4 20V9l8-5 8 5v11M4 20h16M9 20v-6h6v6' },
    { id: 'topoblox', t: 'Topoblox', d: 'Juego de geomensura por bloques · by GeoIAN', i: 'M12 3l8 4.5v9L12 21l-8-4.5v-9zM12 12l8-4.5M12 12v9M12 12L4 7.5' },
    { id: 'mensuralab', t: 'MensuraLab', d: 'Laboratorio virtual de instrumental y GNSS', i: 'M12 3v4M12 7l-6 14M12 7l6 14M8 15h8' },
    { id: 'gnss-cti00335', t: 'GNSS, datum y proyecciones', d: 'Material interactivo · CTI00335', i: 'M12 3a9 9 0 1 0 0 18 9 9 0 0 0 0-18zM3 12h18M12 3c3 3 3 15 0 18' },
    { id: 'tbc-cti00335', t: 'TBC · Procesamiento GNSS', d: 'Guías de Trimble Business Center', i: 'M4 6h16M4 12h16M4 18h10' },
    { id: 'fotogrametria-aerocursos', t: 'Fotogrametría con drones', d: 'Curso modular RPAS', i: 'M4 9h4l2-3h4l2 3h4v10H4zM12 16a3 3 0 1 0 0-6 3 3 0 0 0 0 6z' },
    { id: 'monitor-sinluz', t: 'Monitor de cortes de luz', d: 'Datos SEC en tiempo casi real', i: 'M13 2L4 14h7l-1 8 9-12h-7z' },
    { id: 'geoia-geomatica-general-2026', t: 'Geomática General 2026', d: 'Libro abierto GeoIA', i: 'M4 5a2 2 0 0 1 2-2h13v16H6a2 2 0 0 0-2 2zM4 19V5' }
  ];
  // agregado el 26-12-2026
  APPS.push({ id: 'santiago-a-bordo', t: 'Santiago a Bordo', d: 'Gemelo digital jugable de la Región Metropolitana', i: 'M4 5h16v12H4zM4 11h16M7 17v2M17 17v2M8 14h.01M16 14h.01' });
  const here = location.pathname.split('/').filter(Boolean);
  const cur = APPS.find(a => here.includes(a.id));
  // en local (python servidor_geoian.py) los repos hermanos se sirven desde la misma raíz
  const local = /^(localhost|127\.0\.0\.1|\[::1\])$/.test(location.hostname);
  const href = a => local ? '/' + a.id + '/' : BASE + a.id + '/';
  const css = `
  .geo-eco{background:#0b1324;border-top:1px solid rgba(255,255,255,.08);font-family:Inter,"Segoe UI",system-ui,sans-serif;position:relative;z-index:1;clear:both;width:100%;box-sizing:border-box}
  .geo-eco .in{max-width:1200px;margin:0 auto;padding:22px 18px 26px;box-sizing:border-box}
  .geo-eco .lb{display:block;color:#9fb3d6;font-size:11px;letter-spacing:.9px;text-transform:uppercase;font-weight:700;margin:0 0 12px}
  .geo-eco .gr{display:grid;grid-template-columns:repeat(auto-fill,minmax(210px,1fr));gap:8px}
  .geo-eco a{display:flex!important;align-items:center;gap:8px;text-decoration:none;color:#e6ecf5;font-size:13px;line-height:1.25!important;padding:8px 10px;border-radius:10px;background:rgba(255,255,255,.04);border:1px solid rgba(255,255,255,.08);transition:background .15s,border-color .15s;position:static!important;width:auto!important;height:auto!important;box-sizing:border-box}
  .geo-eco a small{display:block;color:#8ea1c0;font-size:11px;margin-top:2px}
  .geo-eco a:hover{background:rgba(34,211,238,.10);border-color:#22d3ee}
  .geo-eco a.on{border-color:#ff8a1f;background:rgba(255,138,31,.12);pointer-events:none}
  .geo-eco svg{width:18px;height:18px;fill:none;stroke:currentColor;stroke-width:1.9;stroke-linecap:round;stroke-linejoin:round;flex:none;position:static!important;margin:0!important;display:inline-block!important}
  .geo-eco .ft{display:flex;flex-wrap:wrap;gap:6px 16px;margin-top:14px;font-size:12px;color:#8ea1c0}
  .geo-eco .ft a{display:inline!important;padding:0;background:none;border:0;color:#9fd8ea;font-size:12px}
  .geo-eco .ft a:hover{background:none;text-decoration:underline}
  @media(max-width:520px){.geo-eco .gr{grid-template-columns:1fr 1fr}.geo-eco a small{display:none}}
  @media print{.geo-eco{display:none}}`;
  function mount() {
    if (document.querySelector('.geo-eco')) return;
    const st = document.createElement('style'); st.textContent = css; document.head.appendChild(st);
    const nav = document.createElement('nav'); nav.className = 'geo-eco'; nav.setAttribute('aria-label', 'Ecosistema de visualizadores GeoIAN');
    nav.innerHTML = '<div class="in"><span class="lb">Ecosistema GeoIAN · más visualizadores</span><div class="gr">' +
      APPS.map(a => '<a href="' + href(a) + '" title="' + a.d + '"' + (cur && cur.id === a.id ? ' class="on" aria-current="page"' : '') + '><svg viewBox="0 0 24 24"><path d="' + a.i + '"/></svg><span>' + a.t + '<small>' + a.d + '</small></span></a>').join('') +
      '</div><div class="ft"><a href="https://github.com/ayam-arias' + (cur ? '/' + cur.id : '') + '" target="_blank" rel="noopener">Código en GitHub</a>' +
      '<a href="https://www.linkedin.com/in/ian-arias/" target="_blank" rel="noopener">LinkedIn</a>' +
      '<a href="https://ayam-arias.github.io" target="_blank" rel="noopener">Portafolio</a></div></div>';
    const slot = document.getElementById('geo-eco');
    if (slot) { slot.replaceWith(nav); return; }
    const foots = document.querySelectorAll('body > footer');
    const last = foots[foots.length - 1];
    if (last) { last.parentNode.insertBefore(nav, last); return; }
    document.body.appendChild(nav);
  }
  window.GeoIANEcosistema = { APPS, href };
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', mount); else mount();
})();
