"""GeoIAN · servidor local del ecosistema de visualizadores + motor de clasificación con GPU.

Uso (desde la carpeta que contiene los repositorios, p. ej. Documentos/GITHUB):
    python clasificador-lidar/local/servidor_geoian.py            # abre http://localhost:8765/clasificador-lidar/
    python clasificador-lidar/local/servidor_geoian.py --puerto 9000 --raiz D:/repos

- Sirve como archivos estáticos todas las carpetas hermanas (clasificador-lidar, visor-bim, ...).
  Si un visualizador no está clonado en local, redirige a su versión publicada en GitHub Pages.
- GET  /api/estado      -> motor disponible (GPU NVIDIA con CuPy o CPU con NumPy)
- POST /api/clasificar  -> cuerpo binario: X, Y, Z float64 contiguos; ?modo=als|bati|tls&prm=<json>
                           respuesta: [uint32 largo JSON][JSON][relleno a 8][cls uint8][relleno a 4][hag f32][prof f32?][relleno a 8][znew f64?]
Sólo escucha en 127.0.0.1: nada sale de tu computador.
Autor: Ian Arias Carrasco (GeoIAN) · Licencia MIT
"""
from __future__ import annotations
import argparse, json, os, struct, sys, threading, traceback, webbrowser
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler
from pathlib import Path
from urllib.parse import urlparse, parse_qs

import numpy as np

AQUI = Path(__file__).resolve().parent
sys.path.insert(0, str(AQUI))
import motor_gpu as motor  # noqa: E402

PUBLICADOS = {"clasificador-lidar", "visor-bim", "geoian-terreno", "mensuralab", "gnss-cti00335", "tbc-cti00335",
              "fotogrametria-aerocursos", "monitor-sinluz", "geoia-geomatica-general-2026"}
ALIAS = {"geoian-terreno": "ayam-arias.github.io/geoian-terreno"}  # vive dentro del repo del sitio
LOCK = threading.Lock()  # una clasificación a la vez (la GPU es una sola)


class Handler(SimpleHTTPRequestHandler):
    raiz: Path = AQUI.parent.parent
    extensions_map = {**SimpleHTTPRequestHandler.extensions_map, ".js": "text/javascript", ".mjs": "text/javascript", ".wasm": "application/wasm", ".json": "application/json", ".glb": "model/gltf-binary"}

    def __init__(self, *a, **k):
        super().__init__(*a, directory=str(self.raiz), **k)

    def log_message(self, fmt, *args):  # registro breve
        if "/api/" in self.path:
            sys.stderr.write("[GeoIAN] " + (fmt % args) + "\n")

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def _json(self, obj, code=200):
        b = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/api/estado":
            return self._json(motor.estado())
        if u.path in ("/", ""):
            self.send_response(302); self.send_header("Location", "/clasificador-lidar/"); self.end_headers(); return
        top = u.path.strip("/").split("/")[0]
        if top in ALIAS and not (self.raiz / top).exists() and (self.raiz / ALIAS[top]).exists():
            self.path = "/" + ALIAS[top] + u.path[len(top) + 1:]
        elif top in PUBLICADOS and not (self.raiz / top).exists():
            self.send_response(302); self.send_header("Location", "https://ayam-arias.github.io" + u.path); self.end_headers(); return
        return super().do_GET()

    def do_POST(self):
        u = urlparse(self.path)
        if u.path != "/api/clasificar":
            return self._json({"error": "ruta desconocida"}, 404)
        try:
            q = parse_qs(u.query)
            modo = q.get("modo", ["als"])[0]
            prm = json.loads(q.get("prm", ["{}"])[0])
            n_bytes = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(n_bytes)
            a = np.frombuffer(raw, dtype=np.float64)
            n = a.size // 3
            with LOCK:
                r = motor.clasificar(a[:n].copy(), a[n:2 * n].copy(), a[2 * n:].copy(), modo, prm)
            meta = {"log": r["log"], "secs": r["secs"], "prof": r["prof"] is not None, "znew": r["znew"] is not None, "water": r["water"], "backend": motor.BACKEND}
            js = json.dumps(meta, ensure_ascii=False).encode()
            out = bytearray(struct.pack("<I", len(js)) + js)
            out += b"\0" * ((8 - len(out) % 8) % 8)
            out += r["cls"].tobytes()
            out += b"\0" * ((4 - len(out) % 4) % 4)
            out += r["hag"].tobytes()
            if r["prof"] is not None:
                out += r["prof"].tobytes()
            if r["znew"] is not None:
                out += b"\0" * ((8 - len(out) % 8) % 8)
                out += r["znew"].tobytes()
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Content-Length", str(len(out)))
            self.end_headers()
            self.wfile.write(bytes(out))
            sys.stderr.write(f"[GeoIAN] {modo}: {n:,} puntos en {r['secs']:.2f} s ({motor.BACKEND})\n")
        except Exception as e:  # el error vuelve al navegador
            traceback.print_exc()
            b = ("Error del motor local: " + str(e)).encode()
            self.send_response(500); self.send_header("Content-Type", "text/plain; charset=utf-8"); self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)


def main():
    ap = argparse.ArgumentParser(description="Servidor local GeoIAN (visualizadores + motor GPU)")
    ap.add_argument("--puerto", type=int, default=8765)
    ap.add_argument("--raiz", default=str(AQUI.parent.parent), help="carpeta que contiene los repositorios")
    ap.add_argument("--no-abrir", action="store_true", help="no abrir el navegador")
    a = ap.parse_args()
    Handler.raiz = Path(a.raiz).resolve()
    srv = ThreadingHTTPServer(("127.0.0.1", a.puerto), Handler)
    url = f"http://localhost:{a.puerto}/clasificador-lidar/"
    est = motor.estado()
    print("=" * 64)
    print(" GeoIAN · servidor local")
    print(f" Raíz:   {Handler.raiz}")
    print(f" Motor:  {'GPU ' + est['dispositivo'] if est['gpu'] else 'CPU'} ({est['backend']})")
    print(f" Abrir:  {url}")
    print(" Detener: Ctrl + C")
    print("=" * 64)
    if not a.no_abrir:
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nServidor detenido.")


if __name__ == "__main__":
    main()
