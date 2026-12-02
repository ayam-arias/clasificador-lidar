"""GeoIAN · Clasificador LiDAR — motor de clasificación para el PC local (GPU con CuPy o CPU con NumPy).

Los algoritmos están escritos sobre arreglos (sin bucles por punto), así que la misma función corre
en la tarjeta gráfica NVIDIA (CuPy + CUDA) o en el procesador (NumPy/SciPy) sin cambios.

  · Aéreo (ALS):  ruido por vóxeles · suelo por filtro morfológico progresivo (Zhang et al., 2003)
                  · altura sobre el suelo · edificación por planaridad local
  · Batimetría:   lámina de agua (41), fondo (40), objetos sumergidos (43) y zona terrestre
  · Terrestre / SLAM: ruido por densidad · piso · muros (65), cielos (19), postes (64), vegetación por PCA

Autor: Ian Arias Carrasco (GeoIAN) · Licencia MIT
"""
from __future__ import annotations
import time
import numpy as np

# ---------------------------------------------------------------- backend
try:
    import cupy as cp  # type: ignore
    import cupyx.scipy.ndimage as ndi  # type: ignore
    cp.cuda.runtime.getDeviceCount()
    xp = cp
    GPU = True
    try:
        DISPOSITIVO = cp.cuda.runtime.getDeviceProperties(0)["name"].decode()
    except Exception:  # pragma: no cover
        DISPOSITIVO = "NVIDIA CUDA"
    BACKEND = "CuPy " + cp.__version__
except Exception:  # sin GPU NVIDIA o sin CuPy: CPU
    import scipy.ndimage as ndi  # type: ignore
    xp = np
    GPU = False
    DISPOSITIVO = "CPU"
    BACKEND = "NumPy " + np.__version__


def nf(v):
    return f"{int(v):,}".replace(",", ".")


def a_host(a):
    """Devuelve un arreglo NumPy (copia desde la GPU si hace falta)."""
    return cp.asnumpy(a) if GPU else np.asarray(a)


DEF = dict(ruidoR=3.0, celda=10.0, dz=0.5, hBaja=0.2, hMedia=1.0, hAlta=3.0, edifH=2.0, edifR=2.5, edifRMS=0.25,
           bCelda=4.0, bTol=0.15, bProfMin=0.3, bNivel=None, bRefr=False, bDzFondo=0.35, bObjH=0.6,
           tSorK=8, tSorS=2.5, tCelda=3.0, tDz=0.15, tR=0.35, tPlan=0.45, tLin=0.75, tHTecho=2.2)


# ---------------------------------------------------------------- utilidades
def _grid_index(x, y, x0, y0, cs, W, H):
    ix = xp.clip(((x - x0) / cs).astype(xp.int64), 0, W - 1)
    iy = xp.clip(((y - y0) / cs).astype(xp.int64), 0, H - 1)
    return ix, iy, iy * W + ix


def _cell_min(cell, z, ncell):
    """Mínimo de z por celda (NaN si vacía) usando ordenamiento (funciona igual en GPU)."""
    order = xp.lexsort(xp.stack([z, cell]))
    c, zz = cell[order], z[order]
    first = xp.ones(c.shape[0], dtype=bool)
    first[1:] = c[1:] != c[:-1]
    out = xp.full(ncell, xp.nan, dtype=xp.float64)
    out[c[first]] = zz[first]
    return out


def _fill_nearest(g):
    """Rellena NaN con el valor de la celda válida más cercana."""
    mask = xp.isnan(g)
    if not bool(mask.any()):
        return g
    if bool(mask.all()):
        return xp.zeros_like(g)
    _, ind = ndi.distance_transform_edt(mask, return_indices=True)
    return g[tuple(ind)]


def _bilinear(G, x, y, x0, y0, cs):
    H, W = G.shape
    fx = xp.clip((x - x0) / cs - 0.5, 0, W - 1.0001)
    fy = xp.clip((y - y0) / cs - 0.5, 0, H - 1.0001)
    ix, iy = xp.floor(fx).astype(xp.int64), xp.floor(fy).astype(xp.int64)
    tx, ty = fx - ix, fy - iy
    ix1, iy1 = xp.minimum(ix + 1, W - 1), xp.minimum(iy + 1, H - 1)
    return (G[iy, ix] * (1 - tx) * (1 - ty) + G[iy, ix1] * tx * (1 - ty) + G[iy1, ix] * (1 - tx) * ty + G[iy1, ix1] * tx * ty)


def _voxel_keys(x, y, z, size):
    b0 = (x.min(), y.min(), z.min())
    ix = ((x - b0[0]) / size).astype(xp.int64) + 1
    iy = ((y - b0[1]) / size).astype(xp.int64) + 1
    iz = ((z - b0[2]) / size).astype(xp.int64) + 1
    NX, NY = int(ix.max()) + 2, int(iy.max()) + 2
    return ix, iy, iz, NX, NY


def _neighbor_counts(x, y, z, size):
    """Puntos en los 27 vóxeles vecinos de cada punto (incluido el propio)."""
    ix, iy, iz, NX, NY = _voxel_keys(x, y, z, size)
    key = ix + NX * (iy + NY * iz)
    uk, inv, cnt = xp.unique(key, return_inverse=True, return_counts=True)
    tot = xp.zeros(uk.shape[0], dtype=xp.int64)
    ux = uk % NX
    r = uk // NX
    uy, uz = r % NY, r // NY
    for dz in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                q = (ux + dx) + NX * ((uy + dy) + NY * (uz + dz))
                pos = xp.searchsorted(uk, q)
                pos = xp.clip(pos, 0, uk.shape[0] - 1)
                hit = uk[pos] == q
                tot += xp.where(hit, cnt[pos], 0)
    return tot[inv.ravel()]


# ---------------------------------------------------------------- suelo (PMF)
def ground_pmf(x, y, z, celda=10.0, dz=0.5, cs=None, slope=0.3, dh0=0.3, dhmax=3.0):
    """Filtro morfológico progresivo (Zhang et al., 2003) sobre la grilla de mínimos.
    Devuelve (es_suelo, MDT, x0, y0, cs)."""
    n = x.shape[0]
    x0, y0 = float(x.min()), float(y.min())
    area = max(1.0, float((x.max() - x0) * (y.max() - y0)))
    if cs is None:
        cs = float(np.clip(np.sqrt(area / max(n, 1)) * 2.0, 0.25, 2.0))
    W = int((float(x.max()) - x0) / cs) + 1
    H = int((float(y.max()) - y0) / cs) + 1
    _, _, cell = _grid_index(x, y, x0, y0, cs, W, H)
    zmin = _cell_min(cell, z, W * H).reshape(H, W)
    surf = _fill_nearest(zmin)
    flag = xp.zeros((H, W), dtype=bool)
    wmax = max(3, int(celda / cs) | 1)
    w_prev, w, k = 1, 3, 0
    while True:
        opened = ndi.grey_opening(surf, size=(w, w))
        dh = min(dhmax, dh0 + slope * (w - w_prev) * cs)
        flag |= (surf - opened) > dh
        surf = opened
        if w >= wmax:
            break
        w_prev, w, k = w, min(wmax, 2 * w - 1 if k else 5), k + 1
    gz = xp.where(flag | xp.isnan(zmin), xp.nan, zmin)
    mdt = _fill_nearest(gz)
    mdt = ndi.uniform_filter(mdt, size=3)
    zg = _bilinear(mdt, x, y, x0, y0, cs)
    return (z - zg) <= dz, mdt, x0, y0, cs


# ---------------------------------------------------------------- ALS
def classify_als(x, y, z, p, log):
    n = x.shape[0]
    cls = xp.zeros(n, dtype=xp.uint8)
    # 1) ruido: sin vecinos en los 27 vóxeles de lado = radio
    cnt = _neighbor_counts(x, y, z, max(0.25, p["ruidoR"]))
    noise = cnt <= 1
    if bool(noise.any()):
        x0, y0 = float(x.min()), float(y.min())
        W, H = int((float(x.max()) - x0) / 6) + 1, int((float(y.max()) - y0) / 6) + 1
        _, _, c6 = _grid_index(x, y, x0, y0, 6.0, W, H)
        s = xp.bincount(c6, weights=z, minlength=W * H)
        m = xp.bincount(c6, minlength=W * H)
        mean = s / xp.maximum(m, 1)
        cls[noise] = xp.where(z[noise] < mean[c6[noise]], 7, 18).astype(xp.uint8)
    log.append(f"Ruido: {nf(noise.sum())} puntos aislados (vóxel {p['ruidoR']} m)")
    ok = ~noise
    # 2) suelo
    g, mdt, gx0, gy0, gcs = ground_pmf(x[ok], y[ok], z[ok], celda=p["celda"], dz=p["dz"])
    zg = _bilinear(mdt, x, y, gx0, gy0, gcs)
    hag = (z - zg).astype(xp.float32)
    log.append(f"Suelo: filtro morfológico progresivo (Zhang et al., 2003) · celda {gcs:.2f} m · ventana máx. {p['celda']} m")
    # 3) HAG
    idx = xp.nonzero(ok)[0]
    gi = idx[g]
    h = hag
    c = xp.where(h < p["hBaja"], 2, xp.where(h < p["hMedia"], 3, xp.where(h < p["hAlta"], 4, 5))).astype(xp.uint8)
    c[gi] = 2
    cls = xp.where(ok, c, cls)
    # 4) edificación por planaridad por celdas (vecindario 3x3)
    hi = ok & (h >= p["edifH"]) & (cls != 2)
    nb = 0
    if int(hi.sum()) > 10:
        hx, hy, hz = x[hi], y[hi], z[hi]
        cs = max(0.5, p["edifR"])
        x0, y0 = float(hx.min()), float(hy.min())
        W, H = int((float(hx.max()) - x0) / cs) + 1, int((float(hy.max()) - y0) / cs) + 1
        _, _, cc = _grid_index(hx, hy, x0, y0, cs, W, H)
        u, v = hx - x0, hy - y0
        S = {}
        for nm, val in (("n", xp.ones_like(hz)), ("u", u), ("v", v), ("z", hz), ("uu", u * u), ("uv", u * v), ("vv", v * v), ("uz", u * hz), ("vz", v * hz)):
            S[nm] = ndi.uniform_filter(xp.bincount(cc, weights=val, minlength=W * H).reshape(H, W), size=3, mode="constant") * 9
        N = xp.maximum(S["n"], 1)
        mu, mv, mz = S["u"] / N, S["v"] / N, S["z"] / N
        sxx, sxy, syy = S["uu"] / N - mu * mu, S["uv"] / N - mu * mv, S["vv"] / N - mv * mv
        sxz, syz = S["uz"] / N - mu * mz, S["vz"] / N - mv * mz
        det = sxx * syy - sxy * sxy
        det = xp.where(xp.abs(det) < 1e-9, xp.nan, det)
        a = (sxz * syy - syz * sxy) / det
        b = (syz * sxx - sxz * sxy) / det
        tr, disc = sxx + syy, xp.sqrt(xp.maximum(0, (sxx - syy) ** 2 / 4 + sxy * sxy))
        ratio = (tr / 2 - disc) / xp.maximum(tr / 2 + disc, 1e-12)
        af, bf, muf, mvf, mzf = (q.ravel()[cc] for q in (a, b, mu, mv, mz))
        r = (hz - mzf) - af * (u - muf) - bf * (v - mvf)
        rms = xp.sqrt(xp.maximum(0, ndi.uniform_filter(xp.bincount(cc, weights=r * r, minlength=W * H).reshape(H, W), size=3, mode="constant") * 9 / N))
        planar = (rms <= p["edifRMS"]) & (ratio >= 0.15) & (S["n"] >= 5)
        isb = planar.ravel()[cc] & (xp.abs(r) <= 2 * p["edifRMS"]) & ~xp.isnan(r)
        hidx = xp.nonzero(hi)[0]
        cls[hidx[isb]] = 6
        nb = int(isb.sum())
    log.append(f"Edificación: {nf(nb)} puntos en vecindarios planos (RMS ≤ {p['edifRMS']} m)")
    return cls, hag


# ---------------------------------------------------------------- Batimetría
def classify_bathy(x, y, z, p, log):
    n = x.shape[0]
    cls = xp.zeros(n, dtype=xp.uint8)
    hag = xp.zeros(n, dtype=xp.float32)
    prof = xp.full(n, xp.nan, dtype=xp.float32)
    cs = max(0.5, p["bCelda"])
    x0, y0 = float(x.min()), float(y.min())
    W, H = int((float(x.max()) - x0) / cs) + 1, int((float(y.max()) - y0) / cs) + 1
    _, _, cell = _grid_index(x, y, x0, y0, cs, W, H)
    M = W * H
    cnt = xp.bincount(cell, minlength=M)
    # percentil 95 por celda (ordenando por celda y cota)
    order = xp.lexsort(xp.stack([z, cell]))
    start = xp.concatenate([xp.zeros(1, dtype=xp.int64), xp.cumsum(cnt)[:-1]])
    pos = start + xp.clip((0.95 * (cnt - 1)).round().astype(xp.int64), 0, None)
    top = xp.full(M, xp.nan)
    has = cnt >= 4
    top[has] = z[order[pos[has]]]
    tp = top[cell]
    sheet = xp.abs(z - tp) <= 2 * p["bTol"]
    def agg(w):
        return xp.bincount(cell, weights=w, minlength=M)
    ns = agg(sheet.astype(xp.float64))
    Ns = xp.maximum(ns, 1)
    mz = agg(xp.where(sheet, z, 0)) / Ns
    vz = agg(xp.where(sheet, z * z, 0)) / Ns - mz * mz
    mx_ = agg(xp.where(sheet, x - x0, 0)) / Ns
    vx = agg(xp.where(sheet, (x - x0) ** 2, 0)) / Ns - mx_ ** 2
    my_ = agg(xp.where(sheet, y - y0, 0)) / Ns
    vy = agg(xp.where(sheet, (y - y0) ** 2, 0)) / Ns - my_ ** 2
    below = z < (mz[cell] - p["bProfMin"])
    nbw = agg(below.astype(xp.float64))
    Nb = xp.maximum(nbw, 1)
    bx = agg(xp.where(below, x - x0, 0)) / Nb
    bvx = agg(xp.where(below, (x - x0) ** 2, 0)) / Nb - bx ** 2
    by = agg(xp.where(below, y - y0, 0)) / Nb
    bvy = agg(xp.where(below, (y - y0) ** 2, 0)) / Nb - by ** 2
    manual = p.get("bNivel") is not None
    cand = has & (ns >= 3) & (xp.sqrt(xp.maximum(vz, 0)) <= p["bTol"]) & (xp.sqrt(xp.maximum(vx, 0)) >= cs * 0.18) & (xp.sqrt(xp.maximum(vy, 0)) >= cs * 0.18)
    if manual:
        cand &= xp.abs(top - p["bNivel"]) <= max(3 * p["bTol"], 0.5)
    else:
        cand &= (nbw >= 3) & (nbw / xp.maximum(cnt, 1) >= 0.15) & (xp.sqrt(xp.maximum(bvx, 0)) >= cs * 0.15) & (xp.sqrt(xp.maximum(bvy, 0)) >= cs * 0.15)
    lvl = xp.full(M, p["bNivel"] if manual else 0.0) if manual else mz
    C = cand.reshape(H, W)
    lab, nl = ndi.label(C, structure=np.ones((3, 3)) if not GPU else cp.ones((3, 3)))
    if nl:
        sizes = xp.bincount(lab.ravel(), minlength=nl + 1)
        keep = sizes >= 4
        keep[0] = False
        big = int(xp.argmax(xp.where(keep, sizes, 0)))
        lv = xp.bincount(lab.ravel(), weights=xp.where(C, lvl.reshape(H, W), 0).ravel(), minlength=nl + 1) / xp.maximum(sizes, 1)
        keep &= ~((xp.arange(nl + 1) != big) & (sizes < 0.1 * sizes[big]) & (xp.abs(lv - lv[big]) > 1))
        C = keep[lab]
    C = ndi.binary_closing(C, iterations=1) | C
    L = xp.where(C, lvl.reshape(H, W), xp.nan)
    L = xp.where(C & xp.isnan(L), xp.nan, L)
    Lf = _fill_nearest(L)
    num = ndi.uniform_filter(xp.where(C, Lf, 0), size=3)
    den = ndi.uniform_filter(C.astype(xp.float64), size=3)
    ws_grid = xp.where(C, num / xp.maximum(den, 1e-9), xp.nan)
    nW = int(C.sum())
    if nW:
        log.append(f"Agua: {nf(nW)} celdas de {cs} m ({nW * cs * cs / 1e4:.2f} ha)")
    else:
        log.append("Batimetría: no se detectó lámina de agua (indica el nivel del agua o cambia la celda).")
    inw = C.ravel()[cell]
    ws = _bilinear(_fill_nearest(ws_grid) if nW else xp.zeros((H, W)), x, y, x0, y0, cs)
    d = ws - z
    surf = inw & (xp.abs(d) <= p["bTol"])
    under = inw & (d > p["bTol"])
    land = ~(surf | under)
    cls[surf] = 41
    prof[surf] = 0
    znew = None
    zc = z
    if p.get("bRefr") and bool(under.any()):
        zc = xp.where(under, ws - d / 1.33, z)
        znew = zc
    log.append(f"Superficie de agua (41): {nf(surf.sum())} pts")
    if int(under.sum()) > 10:
        ui = xp.nonzero(under)[0]
        ux, uy, uz = x[ui], y[ui], zc[ui]
        g, mdt, gx0, gy0, gcs = ground_pmf(ux, uy, uz, celda=max(cs * 2, 8), dz=p["bDzFondo"])
        hb = (uz - _bilinear(mdt, ux, uy, gx0, gy0, gcs)).astype(xp.float32)
        c = xp.where(g | (hb < p["bObjH"]), 40, 43).astype(xp.uint8)
        # objetos sumergidos aislados -> ruido de la columna de agua
        obj = c == 43
        if bool(obj.any()):
            nc = _neighbor_counts(ux[obj], uy[obj], uz[obj], 1.0)
            oi = xp.nonzero(obj)[0]
            c[oi[nc < 5]] = 7
        cls[ui] = c
        hag[ui] = hb
        prof[ui] = (ws[ui] - zc[ui]).astype(xp.float32)
        log.append(f"Fondo (40): {nf((c == 40).sum())} · objetos sumergidos (43): {nf((c == 43).sum())} · ruido en la columna (7): {nf((c == 7).sum())}")
    if int(land.sum()) > 10:
        li = xp.nonzero(land)[0]
        sub = []
        cl, hl = classify_als(x[li], y[li], z[li], p, sub)
        cls[li] = cl
        hag[li] = hl
        log.append("Zona terrestre: " + " · ".join(sub))
    water = None
    if nW:
        wz = a_host(ws_grid).astype(float)
        water = dict(x0=x0, y0=y0, cs=cs, W=W, H=H, z=[None if not np.isfinite(v) else round(float(v), 3) for v in wz.ravel()])
    return cls, hag, prof, water, znew


# ---------------------------------------------------------------- Terrestre / SLAM
def classify_tls(x, y, z, p, log):
    n = x.shape[0]
    cls = xp.zeros(n, dtype=xp.uint8)
    # 1) ruido por densidad local (análogo vectorizado del SOR)
    cnt = _neighbor_counts(x, y, z, max(0.05, p["tR"])).astype(xp.float64)
    lc = xp.log(cnt)
    thr = float(lc.mean() - p["tSorS"] * lc.std())
    noise = (lc < thr) | (cnt < 3)
    cls[noise] = 7
    log.append(f"Ruido por densidad (≈SOR, {p['tSorS']} σ): {nf(noise.sum())} pts")
    ok = ~noise
    oi = xp.nonzero(ok)[0]
    g, mdt, gx0, gy0, gcs = ground_pmf(x[oi], y[oi], z[oi], celda=p["tCelda"], dz=p["tDz"], cs=max(0.1, p["tCelda"] / 12))
    hag = (z - _bilinear(mdt, x, y, gx0, gy0, gcs)).astype(xp.float32)
    cls[oi[g]] = 2
    log.append(f"Suelo / piso (2): {nf(g.sum())} pts")
    # 2) PCA por vóxel (lado 2·radio) con covarianzas acumuladas
    rest = ok & (cls != 2)
    ri = xp.nonzero(rest)[0]
    if ri.shape[0] > 10:
        rx, ry, rz = x[ri], y[ri], z[ri]
        ix, iy, iz, NX, NY = _voxel_keys(rx, ry, rz, 2 * p["tR"])
        key = ix + NX * (iy + NY * iz)
        uk, inv = xp.unique(key, return_inverse=True)
        inv = inv.ravel()
        m = uk.shape[0]
        def s(w):
            return xp.bincount(inv, weights=w, minlength=m)
        N = s(xp.ones_like(rx))
        cx, cy, cz = rx - rx.mean(), ry - ry.mean(), rz - rz.mean()
        mx, my, mz = s(cx) / N, s(cy) / N, s(cz) / N
        cov = xp.empty((m, 3, 3))
        cov[:, 0, 0] = s(cx * cx) / N - mx * mx
        cov[:, 0, 1] = cov[:, 1, 0] = s(cx * cy) / N - mx * my
        cov[:, 0, 2] = cov[:, 2, 0] = s(cx * cz) / N - mx * mz
        cov[:, 1, 1] = s(cy * cy) / N - my * my
        cov[:, 1, 2] = cov[:, 2, 1] = s(cy * cz) / N - my * mz
        cov[:, 2, 2] = s(cz * cz) / N - mz * mz
        cov += xp.eye(3) * 1e-12
        w, v = xp.linalg.eigh(cov)  # ascendente: w[:,0] = λ3
        l1, l2, l3 = xp.maximum(w[:, 2], 1e-12), w[:, 1], w[:, 0]
        lin, plan = (l1 - l2) / l1, (l2 - l3) / l1
        nz, pz = xp.abs(v[:, 2, 0]), xp.abs(v[:, 2, 2])
        h = hag[ri]
        L, P, NZ, PZ, NN = lin[inv], plan[inv], nz[inv], pz[inv], N[inv]
        out = xp.ones(ri.shape[0], dtype=xp.uint8)
        veg = (P < p["tPlan"]) & (L < p["tLin"]) & (h > 0.2)
        out = xp.where(veg, xp.where(h < 1, 3, xp.where(h < 3, 4, 5)), out)
        out = xp.where((P >= p["tPlan"]) & (NZ > 0.9) & (h > p["tHTecho"]), 19, out)
        out = xp.where((P >= p["tPlan"]) & (NZ < 0.3) & (h > 0.25), 65, out)
        out = xp.where((L >= p["tLin"]) & (PZ > 0.85) & (h > 0.3), 64, out)
        out = xp.where(NN < 6, 1, out).astype(xp.uint8)
        cls[ri] = out
        vals = a_host(out)
        cnts = {k: int((vals == k).sum()) for k in (65, 19, 64)}
        log.append(f"Muros (65): {nf(cnts[65])} · Cielos (19): {nf(cnts[19])} · Postes (64): {nf(cnts[64])} · Vegetación: {nf(((vals >= 3) & (vals <= 5)).sum())}")
        log.append(f"PCA por vóxel de {2 * p['tR']:.2f} m (Weinmann et al., 2015)")
    return cls, hag


# ---------------------------------------------------------------- API
def clasificar(X, Y, Z, modo="als", prm=None):
    """X, Y, Z: arreglos NumPy float64. Devuelve dict con cls (uint8), hag (float32), prof, water, znew, log, secs."""
    t = time.time()
    p = dict(DEF)
    p.update({k: v for k, v in (prm or {}).items() if v is not None or k == "bNivel"})
    # trabajar en coordenadas locales: más precisión en float64 y en la GPU
    ox, oy = float(np.min(X)), float(np.min(Y))
    x, y, z = xp.asarray(X - ox), xp.asarray(Y - oy), xp.asarray(Z)
    log: list[str] = []
    prof = water = znew = None
    if modo == "bati":
        cls, hag, prof, water, znew = classify_bathy(x, y, z, p, log)
        if water:
            water["x0"] += ox
            water["y0"] += oy
    elif modo == "tls":
        cls, hag = classify_tls(x, y, z, p, log)
    else:
        cls, hag = classify_als(x, y, z, p, log)
    if GPU:
        cp.cuda.Stream.null.synchronize()
    return dict(cls=a_host(cls).astype(np.uint8), hag=a_host(hag).astype(np.float32),
                prof=None if prof is None else a_host(prof).astype(np.float32), water=water,
                znew=None if znew is None else a_host(znew).astype(np.float64), log=log, secs=time.time() - t)


def estado():
    return dict(ok=True, gpu=GPU, dispositivo=DISPOSITIVO, backend=BACKEND, max_pts=60_000_000 if GPU else 20_000_000, version="2.0")
