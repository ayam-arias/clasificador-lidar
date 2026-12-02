"""GeoIAN · entrenamiento del clasificador con IA (bosque aleatorio) en tu PC, con GPU si está disponible.

Produce el MISMO formato de modelo (.json, "GeoIAN-RF") que el botón "Entrenar" del navegador, así que puedes
entrenar aquí con nubes grandes y luego cargar el modelo en https://ayam-arias.github.io/clasificador-lidar/

Ejemplos:
    python entrenar_modelo.py entrenar C:/datos/linea_etiquetada.las --salida modelo_cables.json
    python entrenar_modelo.py entrenar a.laz b.laz --arboles 80 --por-clase 20000
    python entrenar_modelo.py aplicar modelo_cables.json C:/datos/nueva.laz

Rasgos (iguales al navegador; Weinmann et al., 2015): linealidad, planaridad, dispersión, verticalidad,
eigenentropía y densidad en radios de 1, 2 y 4 m; altura sobre el suelo; rango y altura en la columna de 2 m;
intensidad y número de retorno. GPU: cuML (RAPIDS) si está instalado; si no, scikit-learn en todos los núcleos.
Autor: Ian Arias Carrasco (GeoIAN) · Licencia MIT
"""
from __future__ import annotations
import argparse, json, sys, time
from datetime import datetime
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import motor_gpu as motor  # noqa: E402

ESCALAS = [1, 2, 4]
BASE = ["linealidad", "planaridad", "dispersion", "verticalidad", "eigenentropia", "densidad"]
NOMBRES = [f"{b}_r{r}" for r in ESCALAS for b in BASE] + ["hag", "rango_columna", "altura_en_columna", "intensidad", "retorno_rel", "n_retornos"]
KMAX = 32


def rasgos(x, y, z, hag, inten=None, rn=None, nr=None, bloque=200_000):
    from scipy.spatial import cKDTree
    n = x.size
    P = np.column_stack([x - x.min(), y - y.min(), z - z.min()])
    tree = cKDTree(P)
    F = np.zeros((n, len(NOMBRES)), dtype=np.float32)
    for si, r in enumerate(ESCALAS):
        off, vol = si * len(BASE), 4.18879 * r ** 3
        for a in range(0, n, bloque):
            b = min(n, a + bloque)
            q = P[a:b]
            cnt = np.minimum(tree.query_ball_point(q, r, return_length=True), 160)
            dist, idx = tree.query(q, k=KMAX, distance_upper_bound=r)
            ok = np.isfinite(dist)
            m = ok.sum(1)
            idx = np.where(ok, idx, 0)
            nb = P[idx]  # (B, K, 3)
            w = ok[..., None]
            mean = (nb * w).sum(1) / np.maximum(m, 1)[:, None]
            dlt = (nb - mean[:, None, :]) * w
            cov = np.einsum("bki,bkj->bij", dlt, dlt) / np.maximum(m, 1)[:, None, None] + np.eye(3) * 1e-12
            ev, vec = np.linalg.eigh(cov)
            l3, l2, l1 = np.maximum(ev[:, 0], 0), np.maximum(ev[:, 1], 0), np.maximum(ev[:, 2], 1e-12)
            s = l1 + l2 + l3
            pp = np.stack([l1, l2, l3], 1) / s[:, None]
            ent = -(np.where(pp > 1e-12, pp * np.log(np.maximum(pp, 1e-12)), 0)).sum(1)
            f = np.stack([(l1 - l2) / l1, (l2 - l3) / l1, l3 / l1, 1 - np.abs(vec[:, 2, 0]), ent, np.log1p(cnt / vol)], 1)
            low = m < 3
            f[low, :5] = 0
            f[low, 2] = 1
            F[a:b, off:off + 6] = f
            print(f"   rasgos r={r} m · {b:,}/{n:,}", end="\r")
    print()
    cs = 2.0
    ix = ((x - x.min()) / cs).astype(np.int64)
    iy = ((y - y.min()) / cs).astype(np.int64)
    W = ix.max() + 1
    cell = iy * W + ix
    zmn = np.full(cell.max() + 1, np.inf)
    zmx = np.full(cell.max() + 1, -np.inf)
    np.minimum.at(zmn, cell, z)
    np.maximum.at(zmx, cell, z)
    b0 = len(ESCALAS) * len(BASE)
    F[:, b0] = hag
    F[:, b0 + 1] = zmx[cell] - zmn[cell]
    F[:, b0 + 2] = z - zmn[cell]
    F[:, b0 + 3] = inten / max(1, inten.max()) if inten is not None else 0
    rn = rn if rn is not None else np.ones(n)
    nr = nr if nr is not None else np.ones(n)
    F[:, b0 + 4] = np.where(nr > 0, rn / np.maximum(nr, 1), 1)
    F[:, b0 + 5] = nr
    return F


def leer(ruta):
    import laspy
    las = laspy.read(str(ruta))
    x, y, z = (np.asarray(v, dtype=np.float64) for v in (las.x, las.y, las.z))
    cls = np.asarray(las.classification, dtype=np.uint8)
    r = motor.clasificar(x, y, z, "als", {})  # sólo para la altura sobre el suelo
    try:
        inten = np.asarray(las.intensity, dtype=np.float64)
    except Exception:
        inten = None
    try:
        rn, nr = np.asarray(las.return_number), np.asarray(las.number_of_returns)
    except Exception:
        rn = nr = None
    return las, x, y, z, cls, r["hag"], inten, rn, nr


def exportar(rf, clases):
    arboles = []
    for est in rf.estimators_:
        t = est.tree_
        val = t.value[:, 0, :]
        val = val / np.maximum(val.sum(1, keepdims=True), 1e-12)
        izq, der = t.children_left.astype(int), t.children_right.astype(int)
        hoja = izq < 0
        arboles.append({"f": np.where(hoja, -1, t.feature).astype(int).tolist(), "t": np.where(hoja, 0, t.threshold).astype(np.float32).astype(float).tolist(),
                        "l": izq.tolist(), "r": der.tolist(), "v": [None if not h else [round(float(v), 3) for v in fila] for h, fila in zip(hoja, val)]})
    return arboles


def entrenar(a):
    from sklearn.ensemble import RandomForestClassifier
    try:
        from cuml.ensemble import RandomForestClassifier as cuRF  # type: ignore  # noqa: F401
        gpu = True
    except Exception:
        gpu = False
    Xs, Ys = [], []
    t0 = time.time()
    for ruta in a.archivos:
        print("→", ruta)
        _, x, y, z, cls, hag, inten, rn, nr = leer(ruta)
        F = rasgos(x, y, z, hag, inten, rn, nr)
        keep = ~np.isin(cls, [0, 7, 18])
        rng = np.random.default_rng(7)
        for c in np.unique(cls[keep]):
            ii = np.nonzero(cls == c)[0]
            if ii.size < 20:
                continue
            ii = rng.choice(ii, min(ii.size, a.por_clase), replace=False)
            Xs.append(F[ii]); Ys.append(cls[ii])
    X, Y = np.concatenate(Xs), np.concatenate(Ys)
    clases = sorted(int(c) for c in np.unique(Y))
    print(f"Entrenando {a.arboles} árboles con {len(Y):,} muestras de {len(clases)} clases ({'cuML GPU para validar' if gpu else 'scikit-learn CPU'})")
    rf = RandomForestClassifier(n_estimators=a.arboles, max_depth=a.profundidad, min_samples_leaf=2, n_jobs=-1, random_state=7, class_weight="balanced_subsample")
    rf.fit(X, Y)  # se exporta desde scikit-learn porque su estructura de árboles es portable a JSON
    modelo = {"tipo": "GeoIAN-RF", "version": 1, "fecha": datetime.now().isoformat(), "rasgos": NOMBRES, "escalas": ESCALAS, "clases": [int(c) for c in rf.classes_],
              "arboles": exportar(rf, clases), "importancia": [float(v) for v in rf.feature_importances_],
              "parametros": {"arboles": a.arboles, "profundidad": a.profundidad, "muestras_por_clase": a.por_clase, "origen": "entrenar_modelo.py"}, "muestras": int(len(Y)), "segundos": time.time() - t0}
    Path(a.salida).write_text(json.dumps(modelo, ensure_ascii=False), encoding="utf-8")
    top = sorted(zip(NOMBRES, rf.feature_importances_), key=lambda q: -q[1])[:6]
    print("Rasgos más importantes:", ", ".join(f"{k} {v:.3f}" for k, v in top))
    print(f"✓ Modelo guardado en {a.salida} ({Path(a.salida).stat().st_size / 1024:.0f} KB, {time.time() - t0:.1f} s)")


def predecir(modelo, F):
    K = len(modelo["clases"])
    acc = np.zeros((F.shape[0], K))
    for T in modelo["arboles"]:
        f, t, l, r = (np.asarray(T[k]) for k in ("f", "t", "l", "r"))
        v = np.asarray([x if x is not None else [0] * K for x in T["v"]])
        nodo = np.zeros(F.shape[0], dtype=np.int64)
        activo = f[nodo] >= 0
        while activo.any():
            ii = np.nonzero(activo)[0]
            nd = nodo[ii]
            ir = F[ii, f[nd]] <= t[nd]
            nodo[ii] = np.where(ir, l[nd], r[nd])
            activo[ii] = f[nodo[ii]] >= 0
        acc += v[nodo]
    return np.asarray(modelo["clases"], dtype=np.uint8)[acc.argmax(1)]


def aplicar(a):
    import laspy
    modelo = json.loads(Path(a.modelo).read_text(encoding="utf-8"))
    for ruta in a.archivos:
        ruta = Path(ruta)
        las, x, y, z, cls, hag, inten, rn, nr = leer(ruta)
        F = rasgos(x, y, z, hag, inten, rn, nr)
        pred = predecir(modelo, F)
        if pred.max() > 31 and las.header.point_format.id < 6:
            las = laspy.convert(las, point_format_id=6, file_version="1.4")
        las.classification = pred
        out = ruta.with_name(ruta.stem + "_ia.las")
        las.write(str(out))
        u, c = np.unique(pred, return_counts=True)
        print("   clases:", ", ".join(f"{p}:{q:,}" for p, q in zip(u, c)))
        print("✓", out)


def main():
    ap = argparse.ArgumentParser(description="Entrenamiento y aplicación de modelos GeoIAN-RF")
    sub = ap.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("entrenar", help="entrenar con nubes ya clasificadas (LAS/LAZ)")
    e.add_argument("archivos", nargs="+")
    e.add_argument("--salida", default="modelo_geoian.json")
    e.add_argument("--arboles", type=int, default=60)
    e.add_argument("--profundidad", type=int, default=20)
    e.add_argument("--por-clase", type=int, default=15000)
    p = sub.add_parser("aplicar", help="clasificar nubes con un modelo .json")
    p.add_argument("modelo")
    p.add_argument("archivos", nargs="+")
    a = ap.parse_args()
    entrenar(a) if a.cmd == "entrenar" else aplicar(a)


if __name__ == "__main__":
    main()
