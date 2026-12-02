"""GeoIAN · clasificación por lotes desde la línea de comandos (sin navegador, sin límite de puntos del navegador).

Ejemplos:
    python geoian_lidar.py nube.laz                         # -> nube_clasificada.las (módulo aéreo)
    python geoian_lidar.py C:/vuelos/*.las --modo als --celda 15
    python geoian_lidar.py batimetria.las --modo bati --bNivel 2.4
    python geoian_lidar.py escaneo_slam.laz --modo tls --tR 0.3 --salida C:/resultados

Lee LAS/LAZ con laspy (+ lazrs para LAZ), clasifica en la GPU (CuPy) o CPU (NumPy) y escribe LAS 1.4
conservando todos los atributos del original. Las clases > 31 (batimetría, SLAM) requieren formato 6-10:
si el original es 0-5 se convierte a 6/7 automáticamente.
Autor: Ian Arias Carrasco (GeoIAN) · Licencia MIT
"""
from __future__ import annotations
import argparse, glob, sys, time
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import motor_gpu as motor  # noqa: E402


def procesar(ruta: Path, modo: str, prm: dict, salida: Path | None):
    import laspy
    t = time.time()
    las = laspy.read(str(ruta))
    n = len(las.points)
    print(f"→ {ruta.name}: {n:,} puntos · formato {las.header.point_format.id} · {motor.BACKEND}")
    r = motor.clasificar(np.asarray(las.x, dtype=np.float64), np.asarray(las.y, dtype=np.float64), np.asarray(las.z, dtype=np.float64), modo, prm)
    for linea in r["log"]:
        print("   ", linea)
    cls = r["cls"]
    if int(cls.max()) > 31 and las.header.point_format.id < 6:
        las = laspy.convert(las, point_format_id=7 if las.header.point_format.id in (2, 3, 5) else 6, file_version="1.4")
    if r["znew"] is not None:
        las.z = r["znew"]
    las.classification = cls
    destino = (salida or ruta.parent) / (ruta.stem + "_clasificada.las")
    destino.parent.mkdir(parents=True, exist_ok=True)
    las.write(str(destino))
    u, c = np.unique(cls, return_counts=True)
    print("    clases:", ", ".join(f"{a}:{b:,}" for a, b in zip(u, c)))
    print(f"   ✓ {destino}  ({time.time() - t:.1f} s)")


def main():
    ap = argparse.ArgumentParser(description="Clasificación LiDAR por lotes · GeoIAN")
    ap.add_argument("archivos", nargs="+", help="LAS/LAZ (acepta comodines)")
    ap.add_argument("--modo", choices=["als", "bati", "tls"], default="als", help="als = aéreo · bati = batimetría · tls = terrestre/SLAM")
    ap.add_argument("--salida", type=Path, default=None, help="carpeta de salida (por defecto, la del archivo)")
    for k, v in motor.DEF.items():
        if isinstance(v, bool):
            ap.add_argument("--" + k, action="store_true")
        else:
            ap.add_argument("--" + k, type=float, default=None)
    a = ap.parse_args()
    prm = {k: getattr(a, k) for k in motor.DEF if getattr(a, k) not in (None, False)}
    print(f"GeoIAN · motor {'GPU ' + motor.DISPOSITIVO if motor.GPU else 'CPU'} ({motor.BACKEND})")
    rutas = [Path(p) for patron in a.archivos for p in (glob.glob(patron) or [patron])]
    for ruta in rutas:
        try:
            procesar(ruta, a.modo, prm, a.salida)
        except Exception as e:
            print(f"   ✗ {ruta}: {e}")


if __name__ == "__main__":
    main()
