"""Monde en grille d'occupation : piste RÉELLE reconstruite à partir d'un essai enregistré.

Même interface que tracks.SegWorld (raycast / collides / clearance) : twin.run_twin s'en sert tel
quel via Track.grid. La grille est fabriquée par tools/build_track.py (scans + poses d'un essai).
Chaque case occupée est un carré plein de côté `res` ; le reste (libre ou jamais vu) est vide.
numpy seul, pas de ROS.

    piste = load_track('data/pistes/coin_reel_essai4.npz')
    resultat = run_twin(piste, duration=90)

Auto-test (précision et vitesse du lancer de rayons) : python -m au516_nav.nav_core.gridworld
"""

import math

import numpy as np

from .tracks import Track

_SKIP_MAX = 120  # plus grand saut (en cases) du lancer de rayons
_CORNERS = np.array([[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]])


class GridWorld:
    """Grille d'occupation occupied[j = y, i = x] ; la case (i, j) couvre
    [x0 + i*res, x0 + (i+1)*res] x [y0 + j*res, y0 + (j+1)*res]."""

    def __init__(self, occupied, res, x0=0.0, y0=0.0):
        self.occ = np.ascontiguousarray(occupied, dtype=bool)
        if self.occ.ndim != 2:
            raise ValueError('grille 2-D attendue')
        self.res, self.x0, self.y0 = float(res), float(x0), float(y0)
        self.h, self.w = self.occ.shape
        self._skip = _free_blocks(self.occ)
        # cases occupées qui touchent du vide : les seules utiles pour le dégagement
        p = np.pad(self.occ, 1)
        self._edge = self.occ & ~(p[:-2, 1:-1] & p[2:, 1:-1] & p[1:-1, :-2] & p[1:-1, 2:])
        jj, ii = np.nonzero(self._edge)
        self._edge_xy = np.column_stack(
            (self.x0 + (ii + 0.5) * self.res, self.y0 + (jj + 0.5) * self.res)
        )

    # ------------------------------------------------------------------ géométrie de la grille
    @property
    def bounds(self):
        """(x0, y0, x1, y1) de la grille, en mètres."""
        return (self.x0, self.y0, self.x0 + self.w * self.res, self.y0 + self.h * self.res)

    def cell(self, x, y):
        """Indices (i, j) de la case contenant le point (x, y)."""
        return (
            int(math.floor((x - self.x0) / self.res)),
            int(math.floor((y - self.y0) / self.res)),
        )

    def occupied_at(self, x, y):
        i, j = self.cell(x, y)
        return bool(0 <= i < self.w and 0 <= j < self.h and self.occ[j, i])

    def outline(self):
        """Contour des zones occupées en segments (x1, y1, x2, y2) : faces de cases entre occupé
        et vide, les faces alignées étant fusionnées. Sert aux tracés (Track.segments)."""
        p = np.pad(self.occ, 1)
        segs = []
        horiz = p[1:, 1:-1] != p[:-1, 1:-1]  # (h+1, w) : face sous la ligne j
        for j, i0, i1 in _runs(horiz):
            y = self.y0 + j * self.res
            segs.append((self.x0 + i0 * self.res, y, self.x0 + i1 * self.res, y))
        vert = p[1:-1, 1:] != p[1:-1, :-1]  # (h, w+1) : face à gauche de la colonne i
        for i, j0, j1 in _runs(vert.T):
            x = self.x0 + i * self.res
            segs.append((x, self.y0 + j0 * self.res, x, self.y0 + j1 * self.res))
        return segs

    # ------------------------------------------------------------------ LiDAR
    def raycast(self, x, y, yaw, n_beams=360, r_max=12.0, noise=0.0, rng=None):
        """Comme sim2d.World.raycast : (distances, angle_min = -pi, pas angulaire) ; inf = rien."""
        ang = yaw + np.linspace(-math.pi, math.pi, n_beams, endpoint=False)
        r = self.cast(x, y, ang, r_max)
        if noise > 0 and rng is not None:
            r = r + rng.normal(0, noise, r.shape)
        r[r > r_max] = np.inf
        return r, -math.pi, 2 * math.pi / n_beams

    def cast(self, x, y, angles, r_max=12.0):
        """Distance (m) du point (x, y) à la première case occupée dans chaque direction `angles`
        (rad, repère de la carte) ; inf si rien avant r_max ou la sortie de la grille.

        Parcours EXACT de la grille (pas d'échantillonnage : la distance est celle de la face du
        carré touché). Pour aller vite, chaque rayon saute d'un coup le bloc de cases vides qui
        l'entoure : `_skip` donne, pour chaque case, la distance (en cases, norme du max) à la
        case occupée la plus proche.
        """
        ang = np.asarray(angles, dtype=float).ravel()
        n = ang.size
        dx, dy = np.cos(ang), np.sin(ang)
        zx, zy = dx == 0.0, dy == 0.0
        ix, iy = 1.0 / np.where(zx, 1.0, dx), 1.0 / np.where(zy, 1.0, dy)
        ox, oy = (x - self.x0) / self.res, (y - self.y0) / self.res  # en cases
        out = np.full(n, np.inf)
        t = np.zeros(n)
        act = np.arange(n)
        if not (0.0 <= ox < self.w and 0.0 <= oy < self.h):
            # origine hors de la grille : on avance jusqu'à l'entrée (ou le rayon la manque)
            ax, bx = (0.0 - ox) * ix, (self.w - ox) * ix
            ay, by = (0.0 - oy) * iy, (self.h - oy) * iy
            inx, iny = (0.0 <= ox < self.w), (0.0 <= oy < self.h)
            lo_x = np.where(zx, -np.inf if inx else np.inf, np.minimum(ax, bx))
            hi_x = np.where(zx, np.inf if inx else -np.inf, np.maximum(ax, bx))
            lo_y = np.where(zy, -np.inf if iny else np.inf, np.minimum(ay, by))
            hi_y = np.where(zy, np.inf if iny else -np.inf, np.maximum(ay, by))
            t_in = np.maximum(np.maximum(lo_x, lo_y), 0.0)
            ok = t_in < np.minimum(hi_x, hi_y)
            t = np.where(ok, t_in, 0.0)
            act = act[ok]
        i = np.clip(np.floor(ox + t * dx), 0, self.w - 1).astype(np.int64)
        j = np.clip(np.floor(oy + t * dy), 0, self.h - 1).astype(np.int64)
        t_max = r_max / self.res
        skip = self._skip
        # départ dans une case occupée : distance nulle (ou distance d'entrée dans la grille)
        start = skip[j[act], i[act]] == 0
        out[act[start]] = t[act[start]] * self.res
        act = act[~start & (t[act] <= t_max)]
        sx = np.where(dx > 0, 1, -1)
        sy = np.where(dy > 0, 1, -1)
        px, py = (dx > 0).astype(np.int64), (dy > 0).astype(np.int64)
        while act.size:
            ia, ja, da_x, da_y = i[act], j[act], dx[act], dy[act]
            c = skip[ja, ia].astype(np.int64)  # bloc vide : cases ia-c+1 .. ia+c-1 (idem en j)
            # sortie du bloc : première des deux faces atteinte
            tx = np.where(zx[act], np.inf, (ia - c + 1 + (2 * c - 1) * px[act] - ox) * ix[act])
            ty = np.where(zy[act], np.inf, (ja - c + 1 + (2 * c - 1) * py[act] - oy) * iy[act])
            tn = np.minimum(tx, ty)
            fi = np.clip(np.floor(ox + tn * da_x).astype(np.int64), ia - c + 1, ia + c - 1)
            fj = np.clip(np.floor(oy + tn * da_y).astype(np.int64), ja - c + 1, ja + c - 1)
            ia = np.where(tx <= ty, ia + c * sx[act], fi)
            ja = np.where(ty <= tx, ja + c * sy[act], fj)
            t[act], i[act], j[act] = tn, ia, ja
            ok = (ia >= 0) & (ia < self.w) & (ja >= 0) & (ja < self.h) & (tn <= t_max)
            hit = np.zeros(act.size, dtype=bool)
            hit[ok] = skip[ja[ok], ia[ok]] == 0
            out[act[hit]] = tn[hit] * self.res
            act = act[ok & ~hit]
        return out

    # ------------------------------------------------------------------ carrosserie
    def _cells(self, lo, hi, mask):
        """Centres (N, 2) des cases de `mask` qui recoupent le rectangle [lo, hi] (mètres)."""
        i0 = max(0, int(math.floor((lo[0] - self.x0) / self.res)))
        j0 = max(0, int(math.floor((lo[1] - self.y0) / self.res)))
        i1 = min(self.w, int(math.floor((hi[0] - self.x0) / self.res)) + 1)
        j1 = min(self.h, int(math.floor((hi[1] - self.y0) / self.res)) + 1)
        if i0 >= i1 or j0 >= j1:
            return np.zeros((0, 2))
        jj, ii = np.nonzero(mask[j0:j1, i0:i1])
        return np.column_stack(
            (self.x0 + (ii + i0 + 0.5) * self.res, self.y0 + (jj + j0 + 0.5) * self.res)
        )

    def collides(self, poly):
        """Vrai si le polygone convexe `poly` (4, 2) touche une case occupée."""
        poly = np.asarray(poly, dtype=float)
        c = self._cells(poly.min(axis=0), poly.max(axis=0), self.occ)
        return bool(c.shape[0]) and bool(_overlap(poly, c, self.res / 2).any())

    def clearance(self, poly, search=0.35):
        """Distance mini (m) entre le rectangle `poly` (4, 2) et les cases occupées (carrés pleins) ;
        0 s'ils se touchent, inf si la grille est vide."""
        poly = np.asarray(poly, dtype=float)
        if self.collides(poly):
            return 0.0
        d = _distance(poly, self._cells(poly.min(axis=0) - search, poly.max(axis=0) + search,
                                        self._edge), self.res / 2)
        if d > search:  # rien à moins de `search` : on cherche dans toute la grille
            d = _distance(poly, self._edge_xy, self.res / 2)
        return d

    # ------------------------------------------------------------------ fichiers
    def save(self, path, *, name='piste', start=(0.0, 0.0, 0.0), goal=None, center=None,
             cw=True, width=0.0, **extra):
        """Écrit la grille et les données de piste dans un .npz (relu par load / load_track).
        `extra` : tableaux supplémentaires (cases vues libres, trajectoire réelle, pose d'arrêt...)."""
        x0, y0, x1, y1 = self.bounds
        np.savez_compressed(
            path,
            grid=self.occ.astype(np.uint8),
            res=self.res,
            x0=self.x0,
            y0=self.y0,
            name=str(name),
            start=np.asarray(start, dtype=float),
            goal=np.asarray(goal if goal is not None else (np.nan,) * 3, dtype=float),
            center=np.asarray(center if center is not None else ((x0 + x1) / 2, (y0 + y1) / 2),
                              dtype=float),
            cw=bool(cw),
            width=float(width),
            **extra,
        )


def load(path):
    """(GridWorld, dict des autres champs du fichier) à partir d'un .npz écrit par GridWorld.save."""
    with np.load(path, allow_pickle=False) as d:
        meta = {k: d[k] for k in d.files if k not in ('grid', 'res', 'x0', 'y0')}
        world = GridWorld(d['grid'].astype(bool), float(d['res']), float(d['x0']), float(d['y0']))
    return world, meta


def load_track(path, outline=True):
    """tracks.Track d'une piste réelle enregistrée (.npz de tools/build_track.py).

    Track.grid = le GridWorld (c'est lui que Track.world() renvoie) ; goal = (x, y, rayon) si la
    piste est ouverte. Track.segments = contour des murs (pour les tracés seulement ; [] si
    outline=False)."""
    world, meta = load(path)
    goal = tuple(float(v) for v in meta['goal'])
    return Track(
        name=str(meta['name']),
        segments=world.outline() if outline else [],
        start=tuple(float(v) for v in meta['start']),
        center=tuple(float(v) for v in meta['center']),
        cw=bool(meta['cw']),
        width=float(meta['width']),
        bounds=world.bounds,
        goal=None if any(math.isnan(v) for v in goal) else goal,
        grid=world,
    )


# ---------------------------------------------------------------------- outils internes
def _free_blocks(occ, cap=_SKIP_MAX):
    """Pour chaque case : distance (en cases, norme du max) à la case occupée la plus proche,
    0 si elle est occupée, cap + 1 au-delà. Le carré de (2d - 1) cases centré sur elle est vide."""
    d = np.zeros(occ.shape, dtype=np.int16)
    cur = occ.copy()
    k = 0
    while k < cap and not cur.all():
        k += 1
        p = np.pad(cur, 1)
        row = p[:, :-2] | p[:, 1:-1] | p[:, 2:]
        nxt = row[:-2] | row[1:-1] | row[2:]
        d[nxt & ~cur] = k
        cur = nxt
    d[~cur] = cap + 1
    return d


def _runs(mask):
    """Suites de True de chaque ligne d'un tableau 2-D : (ligne, début, fin exclue)."""
    out = []
    for j in np.nonzero(mask.any(axis=1))[0]:
        e = np.diff(np.concatenate(([0], mask[j].astype(np.int8), [0])))
        out += [(int(j), int(a), int(b)) for a, b in zip(np.nonzero(e == 1)[0], np.nonzero(e == -1)[0])]
    return out


def _normals(poly):
    """Normales unitaires extérieures des côtés d'un polygone convexe (sens quelconque)."""
    e = np.roll(poly, -1, axis=0) - poly
    n = np.column_stack((e[:, 1], -e[:, 0]))
    area2 = float((poly[:, 0] * np.roll(poly[:, 1], -1) - np.roll(poly[:, 0], -1) * poly[:, 1]).sum())
    if area2 < 0:
        n = -n
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)


def _overlap(poly, c, half):
    """Carrés (centres c (N, 2), demi-côté half) qui touchent le polygone convexe `poly` : test des
    axes séparateurs. Les axes x et y sont déjà traités (carrés pris dans la boîte du polygone)."""
    n = _normals(poly)
    s = (c[:, None, 0] - poly[None, :, 0]) * n[None, :, 0] + (c[:, None, 1] - poly[None, :, 1]) * n[None, :, 1]
    return (s - half * (np.abs(n[:, 0]) + np.abs(n[:, 1]))[None] <= 0.0).all(axis=1)


def _distance(poly, c, half):
    """Distance mini entre le polygone convexe `poly` et des carrés disjoints de lui (centres c).
    Entre deux convexes disjoints, le plus court chemin part toujours d'un sommet de l'un."""
    if c.shape[0] == 0:
        return float('inf')
    # 1) sommets de la voiture -> carrés
    d = np.abs(poly[:, None, :] - c[None]) - half
    d1 = np.hypot(np.maximum(d[..., 0], 0.0), np.maximum(d[..., 1], 0.0)).min()
    # 2) coins des carrés -> côtés de la voiture
    pts = (c[:, None, :] + half * _CORNERS[None]).reshape(-1, 2)
    a = poly
    ab = np.roll(poly, -1, axis=0) - a
    l2 = np.maximum((ab**2).sum(axis=1), 1e-12)
    t = np.clip(((pts[:, None, :] - a[None]) * ab[None]).sum(axis=2) / l2[None], 0.0, 1.0)
    d2 = np.linalg.norm(pts[:, None, :] - (a[None] + t[..., None] * ab[None]), axis=2).min()
    return float(min(d1, d2))


# ---------------------------------------------------------------------- auto-test
def _autotest():
    import time

    from .tracks import SegWorld, make_track

    rng = np.random.default_rng(0)
    print('--- GridWorld : auto-test ---')
    # 1) mur aligne sur les axes : distance exacte attendue
    res = 0.0125
    occ = np.zeros((240, 240), dtype=bool)  # 3 x 3 m
    occ[:, 200:204] = True  # mur vertical, face a x = 2.5
    occ[40:44, :] = True  # mur horizontal, face haute a y = 0.55
    gw = GridWorld(occ, res)
    ang = np.radians(np.arange(-60.0, 60.5, 0.5))
    err = 0.0
    for _ in range(50):
        x, y = rng.uniform(0.3, 2.2), rng.uniform(0.8, 2.7)
        r = gw.cast(x, y, ang)
        exact = np.minimum((2.5 - x) / np.cos(ang),
                           np.where(np.sin(ang) < 0, (0.55 - y) / np.minimum(np.sin(ang), -1e-12), np.inf))
        exact = np.where(exact * np.sin(ang) + y > 3.0, np.inf, exact)  # sortie par le haut
        m = np.isfinite(exact)
        assert np.array_equal(np.isfinite(r), m)
        err = max(err, float(np.abs(r[m] - exact[m]).max()))
    print('mur axial, 50 positions x 241 rayons : erreur max %.2e m' % err)
    assert err < 1e-9

    # 2) piste du banc convertie en grille : comparaison avec le monde en segments
    track = make_track('pince', 0.40)
    x0, y0, x1, y1 = track.bounds
    m = 0.1
    w, h = int(math.ceil((x1 - x0 + 2 * m) / res)), int(math.ceil((y1 - y0 + 2 * m) / res))
    occ = np.zeros((h, w), dtype=bool)
    for sx1, sy1, sx2, sy2 in track.segments:  # mur = cases traversees par le segment
        k = int(math.hypot(sx2 - sx1, sy2 - sy1) / (res / 4)) + 2
        px, py = np.linspace(sx1, sx2, k), np.linspace(sy1, sy2, k)
        occ[np.floor((py - (y0 - m)) / res).astype(int), np.floor((px - (x0 - m)) / res).astype(int)] = True
    gw = GridWorld(occ, res, x0 - m, y0 - m)
    seg = SegWorld(track.segments)
    sx, sy, syaw = track.start
    dts, errs = [], []
    for _ in range(200):
        x, y = sx + rng.uniform(-0.4, 0.4), sy + rng.uniform(-0.1, 0.1)
        yaw = rng.uniform(-math.pi, math.pi)
        t0 = time.perf_counter()
        r, amin, inc = gw.raycast(x, y, yaw, n_beams=720, r_max=8.0)
        dts.append(time.perf_counter() - t0)
        rs, _, _ = seg.raycast(x, y, yaw, n_beams=720, r_max=8.0)
        both = np.isfinite(r) & np.isfinite(rs)
        errs.append(np.abs(r[both] - rs[both]))
    errs = np.concatenate(errs)
    dts = 1000 * np.asarray(dts)
    print('piste "pince" 40 cm en grille %dx%d (%.2f x %.2f m), 200 scans de 720 rayons :' % (w, h, w * res, h * res))
    print('  ecart grille/segments : median %.4f m, p99 %.4f m (attendu <= 1 case = %.4f m)'
          % (np.median(errs), np.percentile(errs, 99), res))
    print('  temps par scan : moyenne %.2f ms, p99 %.2f ms, max %.2f ms' % (dts.mean(), np.percentile(dts, 99), dts.max()))

    # 3) lancer exact contre une recherche brute sur une grille aleatoire
    occ = rng.random((60, 80)) < 0.03
    gw = GridWorld(occ, 0.05, -1.0, -2.0)
    worst = 0.0
    for _ in range(30):
        x, y = rng.uniform(-1.5, 3.5), rng.uniform(-2.5, 1.5)
        a = rng.uniform(-math.pi, math.pi, 64)
        r = gw.cast(x, y, a, r_max=20.0)
        worst = max(worst, float(np.nanmax(np.abs(np.where(np.isfinite(r), r, 0) - _brute(gw, x, y, a)))))
    print('grille aleatoire, origine dedans ou dehors : ecart max avec la recherche brute %.2e m' % worst)
    assert worst < 1e-9

    # 4) collision et degagement contre un calcul brut (points denses sur le contour)
    from .params import VehicleParams
    from .sim2d import Car

    occ = np.zeros((120, 120), dtype=bool)
    occ[rng.integers(0, 120, 60), rng.integers(0, 120, 60)] = True
    gw = GridWorld(occ, 0.025, 0.0, 0.0)
    worst, ncol, dts = 0.0, 0, []
    for _ in range(300):
        car = Car(VehicleParams(), rng.uniform(0.3, 2.7), rng.uniform(0.3, 2.7), rng.uniform(-3.14, 3.14))
        poly = car.polygon()
        t0 = time.perf_counter()
        d = gw.clearance(poly)
        dts.append(time.perf_counter() - t0)
        ref = _brute_clearance(gw, poly)
        col = gw.collides(poly)
        ncol += col
        assert col == (ref == 0.0), (col, ref)
        assert (d == 0.0) == col
        worst = max(worst, abs(d - ref))
    print('degagement : 300 poses (%d en collision), ecart max avec le calcul brut %.4f m ; %.3f ms par appel'
          % (ncol, worst, 1000 * np.mean(dts)))
    assert worst < 2e-3
    print('OK')


def _brute(gw, x, y, angles):
    """Distance au premier carré occupé par intersection rayon/carré sur toutes les cases."""
    jj, ii = np.nonzero(gw.occ)
    lo = np.column_stack((gw.x0 + ii * gw.res, gw.y0 + jj * gw.res))
    hi = lo + gw.res
    out = np.zeros(len(angles))
    for k, a in enumerate(angles):
        d = np.array([math.cos(a), math.sin(a)])
        with np.errstate(divide='ignore', invalid='ignore'):
            t1, t2 = (lo - (x, y)) / d, (hi - (x, y)) / d
        tn, tf = np.minimum(t1, t2).max(axis=1), np.maximum(t1, t2).min(axis=1)
        ok = (tn <= tf) & (tf >= 0)
        out[k] = np.maximum(tn[ok], 0.0).min() if ok.any() else 0.0
    return out


def _brute_clearance(gw, poly):
    """Dégagement par échantillonnage dense du contour (2 mm) ; 0 si un carré est touché."""
    jj, ii = np.nonzero(gw.occ)
    c = np.column_stack((gw.x0 + (ii + 0.5) * gw.res, gw.y0 + (jj + 0.5) * gw.res))
    if _overlap(poly, c, gw.res / 2)[
        (np.abs(c[:, 0] - (poly[:, 0].min() + poly[:, 0].max()) / 2) <= (np.ptp(poly[:, 0]) + gw.res) / 2)
        & (np.abs(c[:, 1] - (poly[:, 1].min() + poly[:, 1].max()) / 2) <= (np.ptp(poly[:, 1]) + gw.res) / 2)
    ].any():
        return 0.0
    s = np.linspace(0.0, 1.0, 200, endpoint=False)[:, None]
    pts = np.concatenate([poly[k] + s * (poly[(k + 1) % 4] - poly[k]) for k in range(4)])
    d = np.abs(pts[:, None, :] - c[None]) - gw.res / 2
    return float(np.hypot(np.maximum(d[..., 0], 0.0), np.maximum(d[..., 1], 0.0)).min())


if __name__ == '__main__':
    _autotest()
