"""Carte LiDAR « maison » (remplace slam_toolbox), numpy seul : utilisable sur le Pi et testable sur PC.

Pourquoi : sur la piste (boucle d'environ 3 x 1,5 m), slam_toolbox fait tourner sa carte de 5 à
40°/tour, et sa fermeture de boucle ne se déclenche jamais (essais du 2026-12-14). L'odométrie
corrigée (nav_core/steer_odom.py) tient le cap à ~1°/tour. Ici, on s'en sert comme amorce.

Fonctionnement, en deux phases :
  1. Tour 1, CARTOGRAPHIE : chaque scan est recalé contre la sous-carte des derniers keyframes
     (champ de vraisemblance lissé ; recherche corrélative puis Gauss-Newton). Keyframe tous les
     10 cm ou 5°.
  2. Retour au départ : FERMETURE DE BOUCLE, une seule fois. Le scan courant est recalé sur les
     keyframes du début du tour, l'écart est réparti sur tout le tour , et la
     carte du tour 1 est FIGÉE.
  3. Ensuite, LOCALISATION : chaque scan est recalé sur cette carte figée. Le repère map ne peut
     plus dériver, tour après tour.

Hors ligne (essai du 2026-10-10, 7,7 tours), la méthode « carte du tour 1 + localisation » a donné
0,9° d'erreur de cap médiane et 3 cm d'erreur de position aux repassages. Code repris de
runs/essai_20261010_125027/analyse_carte/carte_maison/carte_maison.py.

Carte d'occupation (/map) : grille fixe centrée sur le départ, mise à jour par lancer de rayons
tous les 15 cm / 8° (comptes impacts / passages, comme slam_toolbox). Elle est recalculée en
entier avec les poses corrigées après la fermeture de boucle.
"""

import math
import time

import numpy as np

# ============================================================================ SE(2)


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def compose(a, b):
    """a (+) b, poses (x, y, th)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], float(wrap(a[2] + b[2]))])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])


def between(a, b):
    """a^-1 (+) b : pose de b dans le repère de a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, float(wrap(b[2] - a[2]))])


def transform(pose, pts):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.column_stack((c * pts[:, 0] - s * pts[:, 1] + pose[0], s * pts[:, 0] + c * pts[:, 1] + pose[1]))


# ============================================================================ scans


def scan_to_base(ranges, amin, inc, rmin=0.15, rmax=4.0, laser_x=0.22, laser_y=0.0, laser_yaw=math.pi,
                 body=(-0.06, 0.30, 0.10), with_frac=False):
    """Scan brut -> points (N, 2) dans base_link (même convention que nav_core.geometry.scan_to_points).
    Les retours sur la carrosserie sont retirés. with_frac : renvoie aussi, pour chaque point, sa
    place dans le tour du LiDAR (indice du faisceau / nombre de faisceaux, de 0 à 1), pour deskew()."""
    r = np.asarray(ranges, dtype=float)
    i = np.arange(r.size)
    ok = np.isfinite(r) & (r >= rmin) & (r <= rmax)
    r, i = r[ok], i[ok]
    a = amin + inc * i + laser_yaw
    pts = np.column_stack((r * np.cos(a) + laser_x, r * np.sin(a) + laser_y))
    inb = (pts[:, 0] > body[0]) & (pts[:, 0] < body[1]) & (np.abs(pts[:, 1]) < body[2])
    if with_frac:
        return pts[~inb], (i / max(np.asarray(ranges).size, 1))[~inb]
    return pts[~inb]


def deskew(pts, frac, vel, scan_time, ref=0.5, sign=1.0):
    """Correction de mouvement : chaque point est ramené à l'instant de référence du scan (fraction
    `ref` du tour), la voiture se déplaçant à `vel` = (vx, vy, w) dans son repère pendant `scan_time` s.
    À 0,78 m/s la voiture avance de 8 cm pendant un tour du LiDAR ; en virage serré, à 0,2 m/s, elle
    tourne déjà de ~7°."""
    tau = sign * (np.asarray(frac) - ref) * scan_time
    th = vel[2] * tau
    c, s = np.cos(th), np.sin(th)
    return np.column_stack((c * pts[:, 0] - s * pts[:, 1] + vel[0] * tau,
                            s * pts[:, 0] + c * pts[:, 1] + vel[1] * tau))


def voxel(pts, size):
    """Sous-échantillonnage : un point par case de `size` m."""
    if pts.shape[0] == 0:
        return pts
    q = np.floor(pts / size).astype(np.int64)
    key = q[:, 0] * 1000003 + q[:, 1]
    _, first = np.unique(key, return_index=True)
    return pts[np.sort(first)]


# ============================================================================ champ de vraisemblance


def _gauss_kernel(sigma_cells):
    K = max(1, int(math.ceil(3 * sigma_cells)))
    x = np.arange(-K, K + 1)
    g = np.exp(-0.5 * (x / sigma_cells) ** 2)
    return g / g.sum()


def _blur(grid, g):
    """Flou gaussien séparable (par décalages)."""
    K = g.size // 2
    p = np.pad(grid, K)
    tmp = np.zeros((p.shape[0], grid.shape[1]))
    for k in range(g.size):
        tmp += g[k] * p[:, k:k + grid.shape[1]]
    out = np.zeros(grid.shape)
    for k in range(g.size):
        out += g[k] * tmp[k:k + grid.shape[0], :]
    return out


class Field:
    """Champ de vraisemblance lisse M(x, y) dans [0, 1], construit à partir de points-monde."""

    def __init__(self, pts, res=0.025, sigma=0.04, margin=0.6, bounds=None):
        self.res = res
        if bounds is None:
            lo = pts.min(0) - margin
            hi = pts.max(0) + margin
        else:
            lo, hi = np.asarray(bounds[0], float), np.asarray(bounds[1], float)
        self.ox, self.oy = lo
        self.w = int(math.ceil((hi[0] - lo[0]) / res)) + 1
        self.h = int(math.ceil((hi[1] - lo[1]) / res)) + 1
        hit = np.zeros((self.h, self.w))
        ix = np.floor((pts[:, 0] - self.ox) / res).astype(int)
        iy = np.floor((pts[:, 1] - self.oy) / res).astype(int)
        ok = (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)
        hit[iy[ok], ix[ok]] = 1.0
        g = _gauss_kernel(sigma / res)
        self.M = np.clip(_blur(hit, g) / g[g.size // 2], 0.0, 1.0)

    def sample(self, xy, grad=False):
        u = (xy[:, 0] - self.ox) / self.res - 0.5
        v = (xy[:, 1] - self.oy) / self.res - 0.5
        i0 = np.floor(u).astype(int)
        j0 = np.floor(v).astype(int)
        fu, fv = u - i0, v - j0
        ok = (i0 >= 0) & (i0 < self.w - 1) & (j0 >= 0) & (j0 < self.h - 1)
        i0c, j0c = np.clip(i0, 0, self.w - 2), np.clip(j0, 0, self.h - 2)
        M = self.M
        m00, m10 = M[j0c, i0c], M[j0c, i0c + 1]
        m01, m11 = M[j0c + 1, i0c], M[j0c + 1, i0c + 1]
        val = np.where(ok, (1 - fv) * ((1 - fu) * m00 + fu * m10) + fv * ((1 - fu) * m01 + fu * m11), 0.0)
        if not grad:
            return val
        dx = ((1 - fv) * (m10 - m00) + fv * (m11 - m01)) / self.res
        dy = ((1 - fu) * (m01 - m00) + fu * (m11 - m10)) / self.res
        return val, np.where(ok, dx, 0.0), np.where(ok, dy, 0.0)

    def cells(self, xy):
        return (np.floor((xy[:, 0] - self.ox) / self.res).astype(int),
                np.floor((xy[:, 1] - self.oy) / self.res).astype(int))


def make_field(pts, res=0.025, sigma=0.04, coarse=False):
    f = Field(pts, res=res, sigma=sigma)
    if coarse:
        f.coarse = Field(pts, res=0.05, sigma=0.07, bounds=((f.ox, f.oy), (f.ox + f.w * res, f.oy + f.h * res)))
    return f


# ============================================================================ recalage


def correlative(field, pts, init, lin=0.10, ang=math.radians(6), dang=math.radians(1.0), topk=1):
    """Recherche exhaustive angle x translation (pas d'une case) ; renvoie [(score, pose), ...] triés."""
    res = field.res
    W = int(round(lin / res))
    offs = np.arange(-W, W + 1)
    DX, DY = np.meshgrid(offs, offs)
    DX, DY = DX.ravel(), DY.ravel()
    angles = init[2] + np.arange(-ang, ang + 1e-9, dang)
    n = pts.shape[0]
    Mpad = np.pad(field.M, W + 1)
    P = W + 1
    S = np.empty((angles.size, DX.size))
    for a, th in enumerate(angles):
        c, s = math.cos(th), math.sin(th)
        x = c * pts[:, 0] - s * pts[:, 1] + init[0]
        y = s * pts[:, 0] + c * pts[:, 1] + init[1]
        ix, iy = field.cells(np.column_stack((x, y)))
        ok = (ix >= 0) & (ix < field.w) & (iy >= 0) & (iy < field.h)
        vals = Mpad[iy[ok][:, None] + P + DY[None, :], ix[ok][:, None] + P + DX[None, :]]
        S[a] = vals.sum(0) / max(n, 1)
    flat = np.argsort(S.ravel())[::-1][:max(topk, 1) * 20]
    out = []
    for f in flat:
        a, o = divmod(int(f), DX.size)
        out.append((float(S[a, o]), np.array([init[0] + DX[o] * res, init[1] + DY[o] * res, angles[a]])))
    return out, S, (angles, DX * res, DY * res)


def gauss_newton(field, pts, init, iters=10, yaw_prior=None):
    """Raffinement : min sum (1 - M(T p))^2 [+ w (yaw - yaw0)^2 si yaw_prior = (yaw0, w)]."""
    pose = np.array(init, float)
    for _ in range(iters):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        x = c * pts[:, 0] - s * pts[:, 1] + pose[0]
        y = s * pts[:, 0] + c * pts[:, 1] + pose[1]
        m, gx, gy = field.sample(np.column_stack((x, y)), grad=True)
        r = 1.0 - m
        J = np.column_stack((gx, gy, gx * (-s * pts[:, 0] - c * pts[:, 1]) + gy * (c * pts[:, 0] - s * pts[:, 1])))
        if yaw_prior is not None:  # cap prédit par l'odométrie : terme d'attache
            sw = math.sqrt(yaw_prior[1])
            J = np.vstack((J, [0.0, 0.0, sw]))
            r = np.r_[r, sw * float(wrap(yaw_prior[0] - pose[2]))]
        try:
            dp = np.linalg.solve(J.T @ J + 1e-6 * np.eye(3), J.T @ r)
        except np.linalg.LinAlgError:
            break
        pose = pose + dp
        pose[2] = float(wrap(pose[2]))
        if np.all(np.abs(dp) < 1e-4):
            break
    return pose, float(np.mean(field.sample(transform(pose, pts))))


def match(field, pts, init, lin=0.08, ang=math.radians(5), dang=math.radians(1.0), fast_score=None, gn_iters=10,
          yaw_prior=None):
    """Recalage local. fast_score : si Gauss-Newton lancé depuis `init` atteint ce score sans trop
    s'éloigner, on saute la recherche corrélative (plus rapide)."""
    if fast_score is not None:
        p1, s1 = gauss_newton(field, pts, init, iters=gn_iters, yaw_prior=yaw_prior)
        d = p1 - init
        if s1 >= fast_score and math.hypot(d[0], d[1]) < lin and abs(wrap(d[2])) < ang:
            return p1, s1
    out, _, _ = correlative(field, pts, init, lin=lin, ang=ang, dang=dang)
    sc, pose = out[0]
    p2, sc2 = gauss_newton(field, pts, pose, iters=gn_iters, yaw_prior=yaw_prior)
    if sc2 >= sc - 1e-3 and np.hypot(*(p2[:2] - pose[:2])) < 2 * field.res + lin:
        return p2, sc2
    return pose, sc


def match_wide(field, pts, init, lin=0.3, ang=math.radians(15), sep_lin=0.15, sep_ang=math.radians(6)):
    """Recalage large (champ grossier puis fin). Renvoie pose, score, ambiguïté (2e pic éloigné / 1er)."""
    f0 = getattr(field, 'coarse', field)
    out, S, (angles, dxs, dys) = correlative(f0, voxel(pts, 0.05), init, lin=lin, ang=ang,
                                              dang=math.radians(2.0), topk=50)
    best_sc, best = out[0]
    A, O = np.meshgrid(angles, np.arange(dxs.size), indexing='ij')
    far = (np.hypot(init[0] + dxs[O] - best[0], init[1] + dys[O] - best[1]) > sep_lin) | \
          (np.abs(wrap(A - best[2])) > sep_ang)
    second = float(S[far].max()) if far.any() else 0.0
    pose, sc = match(field, pts, best, lin=0.06, ang=math.radians(2.5), dang=math.radians(0.5))
    return pose, sc, second / max(best_sc, 1e-9)


# ============================================================================ graphe de poses


def _edges_error(X, I, J, Z):
    """Erreurs (m,3) et jacobiennes (m,3,3) des liens I -> J de mesures Z = between(X[I], X[J]) attendues."""
    xi, xj = X[I], X[J]
    ci, si = np.cos(xi[:, 2]), np.sin(xi[:, 2])
    cz, sz = np.cos(Z[:, 2]), np.sin(Z[:, 2])
    dx, dy = xj[:, 0] - xi[:, 0], xj[:, 1] - xi[:, 1]
    lx, ly = ci * dx + si * dy - Z[:, 0], -si * dx + ci * dy - Z[:, 1]   # RiT dt - zt
    m = len(I)
    E = np.empty((m, 3))
    E[:, 0], E[:, 1] = cz * lx + sz * ly, -sz * lx + cz * ly
    E[:, 2] = wrap(xj[:, 2] - xi[:, 2] - Z[:, 2])
    RzT = np.empty((m, 2, 2)); RzT[:, 0, 0], RzT[:, 0, 1], RzT[:, 1, 0], RzT[:, 1, 1] = cz, sz, -sz, cz
    RiT = np.empty((m, 2, 2)); RiT[:, 0, 0], RiT[:, 0, 1], RiT[:, 1, 0], RiT[:, 1, 1] = ci, si, -si, ci
    M = RzT @ RiT
    dR = np.stack((-si * dx + ci * dy, -ci * dx - si * dy), axis=1)        # d(RiT)/dyaw @ dt
    A = np.zeros((m, 3, 3)); B = np.zeros((m, 3, 3))
    A[:, :2, :2] = -M
    A[:, :2, 2] = np.einsum('kab,kb->ka', RzT, dR)
    A[:, 2, 2] = -1.0
    B[:, :2, :2] = M
    B[:, 2, 2] = 1.0
    return E, A, B


def optimize_graph(X0, I, J, Z, info, iters=6, fix=0):
    """Graphe de poses SE(2) par Gauss-Newton, assemblage vectorisé et matrice pleine (n <= ~400
    keyframes : quelques dizaines de ms ; pas de scipy sur le Pi). Liens I -> J, mesures Z (m,3),
    informations (m,3,3). Le noeud `fix` est figé."""
    X = np.array(X0, float).copy()
    I, J, Z, info = np.asarray(I), np.asarray(J), np.asarray(Z, float), np.asarray(info, float)
    n = X.shape[0]
    for _ in range(iters):
        E, A, B = _edges_error(X, I, J, Z)
        At, Bt = A.transpose(0, 2, 1) @ info, B.transpose(0, 2, 1) @ info
        Hb = np.zeros((n, n, 3, 3))
        np.add.at(Hb, (I, I), At @ A); np.add.at(Hb, (I, J), At @ B)
        np.add.at(Hb, (J, I), Bt @ A); np.add.at(Hb, (J, J), Bt @ B)
        b = np.zeros((n, 3))
        np.add.at(b, I, np.einsum('kab,kb->ka', At, E)); np.add.at(b, J, np.einsum('kab,kb->ka', Bt, E))
        H = Hb.transpose(0, 2, 1, 3).reshape(3 * n, 3 * n)
        H[3 * fix:3 * fix + 3, 3 * fix:3 * fix + 3] += 1e9 * np.eye(3)
        dx = np.linalg.solve(H, -b.ravel()).reshape(-1, 3)
        X += dx
        X[:, 2] = wrap(X[:, 2])
        if np.abs(dx).max() < 1e-5:
            break
    return X


# ============================================================================ carte d'occupation


class Occupancy:
    """Grille fixe (comptes impacts / passages), mise à jour par lancer de rayons."""

    def __init__(self, center, size=12.0, res=0.025, max_range=3.5, occ_thr=0.1, min_pass=2):
        self.res, self.max_range, self.occ_thr, self.min_pass = res, max_range, occ_thr, min_pass
        self.n = int(round(size / res))
        self.ox = center[0] - size / 2
        self.oy = center[1] - size / 2
        self.clear()

    def clear(self):
        self.hits = np.zeros(self.n * self.n, np.int32)
        self.passes = np.zeros(self.n * self.n, np.int32)

    def add(self, pose, pts, lidar=(0.22, 0.0)):
        res, n = self.res, self.n
        o = transform(pose, np.array([lidar]))[0]
        P = transform(pose, pts)
        d = P - o
        L = np.hypot(d[:, 0], d[:, 1])
        keep = (L <= self.max_range) & (L > 1e-3)
        P, d, L = P[keep], d[keep], L[keep]
        if L.size == 0:
            return
        s = np.arange(int(math.ceil(L.max() / res))) * res
        valid = s[None, :] < (L[:, None] - res * 0.5)
        S = s[None, :] / L[:, None]
        ix = np.floor((o[0] + d[:, 0:1] * S - self.ox)[valid] / res).astype(int)
        iy = np.floor((o[1] + d[:, 1:2] * S - self.oy)[valid] / res).astype(int)
        ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        self.passes[np.unique(iy[ok] * n + ix[ok])] += 1
        hx = np.floor((P[:, 0] - self.ox) / res).astype(int)
        hy = np.floor((P[:, 1] - self.oy) / res).astype(int)
        ok = (hx >= 0) & (hx < n) & (hy >= 0) & (hy < n)
        hc = np.unique(hy[ok] * n + hx[ok])
        self.hits[hc] += 1
        self.passes[hc] += 1

    def grid(self):
        """int8 (n, n) : -1 inconnu, 0 libre, 100 occupé (convention nav_msgs/OccupancyGrid)."""
        g = np.full(self.n * self.n, -1, np.int8)
        known = self.passes >= self.min_pass
        occ = self.hits > self.occ_thr * np.maximum(self.passes, 1)
        g[known & occ] = 100
        g[known & ~occ] = 0
        return g.reshape(self.n, self.n)


# ============================================================================ cartographe complet


class LidarMapper:
    """Tour 1 : cartographie ; retour au départ : boucle fermée, carte figée ; ensuite : localisation.

    step(pts, odom) avec pts = points du scan dans base_link, odom = pose odom->base_link (x, y, yaw)
    à l'instant du scan. Renvoie la pose map->base_link. map_T_odom() donne la TF à publier.
    """

    # Réglages du 2026-12-14 (nouvelle piste ~4 x 4 m) :
    # - fast_score=None : le raccourci Gauss-Newton seul faisait glisser la carte (murs dédoublés) ;
    # - tour 1 : cap pris sur l'odométrie (yaw_w énorme, recherche d'angle nulle), position par le LiDAR.
    #   Le recalage scan à scan dérivait de 45 à 53° par tour sur cette piste, l'odométrie de 9 à 23° ;
    # - toute boucle acceptée corrige le graphe de poses ; la carte n'est figée qu'au retour au départ ;
    # - en localisation (carte figée), cap 100 % LiDAR, mais 30 % du recalage pris à chaque scan (le reste
    #   par l'odométrie) : sauts de 24-35 mm/scan -> 5-8 mm, même précision aux repassages (essai 162956).
    # Rejeu des 9 essais : boucle fermée au premier retour au départ partout, cap à ±4° aux repassages
    # (±9° sur 125027, enregistré avant la correction de l'odométrie).
    def __init__(self, kf_dist=0.10, kf_ang=math.radians(5), submap_kf=25, res=0.025, sigma=0.04,
                 voxel_size=0.03, lin=0.08, ang=math.radians(5), fast_score=None, gn_iters=6,
                 loop_min_travel=5.0, loop_radius=1.0, loop_ang=math.pi, loop_ref_dist=1.5,
                 loop_score=0.80, loop_max_shift=1.0, loop_max_rot=math.radians(50), loop_agree=(0.06, math.radians(3)),
                 lost_score=0.55, occ_every=0.15, occ_ang=math.radians(8),
                 occ_size=12.0, occ_range=3.5, deskew_ref=0.5, deskew_sign=1.0, yaw_w=1e7, yaw_ang=1e-4,
                 rmax=None, loop_start=2.0, loop_cooldown=1.0, graph_step=5, loc_alpha=0.3, log=None):
        self.p = dict(kf_dist=kf_dist, kf_ang=kf_ang, submap_kf=submap_kf, res=res, sigma=sigma,
                      voxel_size=voxel_size, lin=lin, ang=ang, fast_score=fast_score, gn_iters=gn_iters)
        self.loop_min_travel, self.loop_radius, self.loop_ang = loop_min_travel, loop_radius, loop_ang
        self.loop_ref_dist, self.loop_score = loop_ref_dist, loop_score
        self.loop_max_shift, self.loop_max_rot, self.loop_agree = loop_max_shift, loop_max_rot, loop_agree
        self.lost_score = lost_score
        self.occ_every, self.occ_ang, self.occ_size, self.occ_range = occ_every, occ_ang, occ_size, occ_range
        self.deskew_ref, self.deskew_sign = deskew_ref, deskew_sign
        # attache au cap odométrique (poids par point) et recherche d'angle réduite autour de lui
        self.yaw_w, self.yaw_ang, self.rmax = yaw_w, yaw_ang, rmax
        # plusieurs boucles au tour 1 (croisements) : graphe de poses ; carte figée seulement quand la
        # boucle ramène à moins de loop_start m (parcours) du départ. graph_step : un noeud tous les N kf.
        self.loop_start, self.loop_cooldown, self.graph_step = loop_start, loop_cooldown, graph_step
        self.loc_alpha = loc_alpha  # part du recalage LiDAR prise à chaque scan en localisation
        self.log = log or (lambda s: None)
        self.reset()

    def reset(self):
        self.mode = 'carto'          # 'carto' (tour 1) puis 'loc' (carte figée)
        self.kf = []                 # keyframes du tour 1 : dict(pose, pts, travel)
        self.field = None            # sous-carte courante (carto) ou carte figée (loc)
        self.pose = None             # pose map -> base_link
        self.odom = None             # dernière pose odom -> base_link
        self.travel = 0.0            # distance parcourue (m, selon la pose map)
        self.occ = None
        self.occ_last = None
        self.occ_version = 0
        self.loop = None             # infos de la fermeture de boucle
        self.loop_cand = None        # dernier recalage de boucle accepté (j, correction), en attente de confirmation
        self.loops = []              # boucles du tour 1 : (j, i, mesure between(kf j, kf i))
        self.loop_last = -1e9        # parcours à la dernière boucle (pas deux boucles au même endroit)
        self.n_lost = 0
        self.timing = []
        self.t = None                # instant du dernier scan (s), pour la vitesse de la voiture

    # ---------------------------------------------------------------- interface
    def map_T_odom(self):
        if self.pose is None:
            return np.zeros(3)
        return compose(self.pose, inverse(self.odom))

    def step(self, pts, odom, t=None, frac=None, scan_time=0.1):
        """t (s), frac (scan_to_base(with_frac=True)) : points corrigés du mouvement pendant le scan."""
        t0 = time.perf_counter()
        odom = np.asarray(odom, float)
        if frac is not None and t is not None and self.t is not None and 0.02 < t - self.t < 0.5:
            vel = between(self.odom, odom) / (t - self.t)
            pts = deskew(pts, frac, vel, scan_time, self.deskew_ref, self.deskew_sign)
        self.t = t
        if self.rmax is not None:  # portée utile (murs bas : la pièce vue par-dessus brouille le recalage)
            pts = pts[np.hypot(pts[:, 0] - 0.22, pts[:, 1]) <= self.rmax]
        p = voxel(pts, self.p['voxel_size'])
        if self.pose is None:  # le repère map part de la pose odom initiale (comme slam_toolbox)
            pred = odom.copy()
            self.occ = Occupancy(odom[:2], self.occ_size, self.p['res'], self.occ_range)
        else:
            pred = compose(self.pose, between(self.odom, odom))
        score = float('nan')
        if self.field is not None and p.shape[0] >= 20:
            carto_prior = bool(self.yaw_w) and self.mode == 'carto'  # cap odométrique : tour 1 seulement
            prior = (pred[2], self.yaw_w * p.shape[0]) if carto_prior else None
            pose, score = match(self.field, p, pred, lin=self.p['lin'],
                                ang=self.yaw_ang if carto_prior and self.yaw_ang is not None else self.p['ang'],
                                fast_score=self.p['fast_score'], gn_iters=self.p['gn_iters'], yaw_prior=prior)
            if self.mode == 'loc' and score < self.lost_score:
                pw, sw, _ = match_wide(self.field, p, pred)
                if sw > score:
                    pose, score = pw, sw
                self.n_lost += 1
            elif self.mode == 'loc' and self.loc_alpha < 1.0:
                # carte figée : le recalage d'un scan sautille de ~10 cm par endroits (zones ambiguës) ;
                # on n'en prend qu'une part, l'odométrie porte le reste (filtre complémentaire)
                a = self.loc_alpha
                pose = np.array([pred[0] + a * (pose[0] - pred[0]), pred[1] + a * (pose[1] - pred[1]),
                                 float(wrap(pred[2] + a * float(wrap(pose[2] - pred[2]))))])
        else:
            pose = pred
        if self.pose is not None:
            self.travel += math.hypot(pose[0] - self.pose[0], pose[1] - self.pose[1])
        self.pose, self.odom = pose, odom
        if self.mode == 'carto' and p.shape[0] >= 20:
            self._keyframe(p)
        self._occupancy(pts)
        self.timing.append(time.perf_counter() - t0)
        return pose, score

    # ---------------------------------------------------------------- tour 1
    def _keyframe(self, p):
        if self.kf:
            d = between(self.kf[-1]['pose'], self.pose)
            if math.hypot(d[0], d[1]) <= self.p['kf_dist'] and abs(d[2]) <= self.p['kf_ang']:
                return
        rel = between(self.kf[-1]['pose'], self.pose) if self.kf else np.zeros(3)
        # parcours compté de keyframe en keyframe : le bruit du recalage à l'arrêt (minutes d'attente
        # avant l'essai) ne s'accumule pas, le départ reste à 0 m
        travel = self.kf[-1]['travel'] + math.hypot(rel[0], rel[1]) if self.kf else 0.0
        self.kf.append(dict(pose=self.pose.copy(), pts=p, travel=travel, rel=rel))
        sub = self.kf[-self.p['submap_kf']:]
        self.field = make_field(np.vstack([transform(k['pose'], k['pts']) for k in sub]),
                                self.p['res'], self.p['sigma'])
        self._try_loop()

    def _try_loop(self):
        """Repassage : le keyframe courant est-il près d'un keyframe d'au moins loop_min_travel m plus tôt ?
        La voiture peut partir d'un point qu'elle ne retraverse pas : on accepte n'importe quel keyframe
        ancien, pas seulement le premier. Deux recalages successifs concordants sont exigés."""
        cur = self.kf[-1]
        if cur['travel'] - self.loop_last < self.loop_cooldown:
            return
        old = [j for j, k in enumerate(self.kf) if k['travel'] < cur['travel'] - self.loop_min_travel]
        if not old:
            return
        X = np.array([self.kf[j]['pose'] for j in old])
        d = np.hypot(X[:, 0] - cur['pose'][0], X[:, 1] - cur['pose'][1])
        a = np.abs(wrap(X[:, 2] - cur['pose'][2]))
        d[a > self.loop_ang] = np.inf
        b = int(np.argmin(d))
        if not np.isfinite(d[b]) or d[b] > self.loop_radius:
            self.loop_cand = None
            return
        j = old[b]
        tj = self.kf[j]['travel']
        ref = [k for k in self.kf if abs(k['travel'] - tj) <= self.loop_ref_dist / 2
               and k['travel'] < cur['travel'] - self.loop_min_travel]
        if len(ref) < 3:
            return
        F = make_field(np.vstack([transform(k['pose'], k['pts']) for k in ref]), self.p['res'], self.p['sigma'],
                       coarse=True)
        pose, sc, amb = match_wide(F, cur['pts'], cur['pose'], lin=self.loop_max_shift, ang=self.loop_max_rot)
        # Pas de test d'ambiguïté : dans un couloir, un glissement le long des murs donne toujours un
        # 2e pic presque aussi bon (0,83 à 0,99 mesuré). On exige un bon score, un écart plausible, et
        # le même écart sur deux keyframes successifs.
        corr = compose(pose, inverse(cur['pose']))   # correction à appliquer au repère du tour 1
        shift = math.hypot(*(pose[:2] - cur['pose'][:2]))
        rot = abs(float(wrap(pose[2] - cur['pose'][2])))
        ok = sc >= self.loop_score and shift <= self.loop_max_shift and rot <= self.loop_max_rot
        agree = False
        if ok and self.loop_cand is not None:
            dc = between(self.loop_cand, corr)
            agree = math.hypot(dc[0], dc[1]) <= self.loop_agree[0] and abs(dc[2]) <= self.loop_agree[1]
        self.log('boucle (kf %d -> %d) : score %.2f ambiguite %.2f ecart %.1f cm %.1f deg -> %s' % (
            j, len(self.kf) - 1, sc, amb, 100 * shift, math.degrees(rot),
            'fermee' if agree else ('a confirmer' if ok else 'refusee')))
        self.loop_cand = corr if ok else None
        if agree:
            self._add_loop(j, pose, sc)

    def _add_loop(self, j, loop_pose, score):
        """Boucle acceptée : lien j -> keyframe courant, graphe de poses résolu sur un noeud tous les
        graph_step keyframes (plus les extrémités des boucles), corrections interpolées entre noeuds."""
        n = len(self.kf)
        X0 = np.array([k['pose'] for k in self.kf])
        self.loops.append((j, n - 1, between(X0[j], loop_pose)))
        self.loop_last = self.kf[-1]['travel']
        self.loop_cand = None
        keep = set(range(0, n, self.graph_step)) | {n - 1}
        for a, b, _ in self.loops:
            keep |= {a, b}
        nodes = sorted(keep)
        idx = {k: q for q, k in enumerate(nodes)}
        I, J, Z, INF = [], [], [], []
        seq = np.diag([1 / 0.02 ** 2, 1 / 0.02 ** 2, 1 / math.radians(1.0) ** 2])  # par keyframe
        for a, b in zip(nodes[:-1], nodes[1:]):
            z = np.zeros(3)
            for k in range(a + 1, b + 1):  # mesures du front-end enchaînées
                z = compose(z, self.kf[k]['rel'])
            I.append(idx[a]); J.append(idx[b]); Z.append(z); INF.append(seq / (b - a))
        lp = np.diag([1 / 0.05 ** 2, 1 / 0.05 ** 2, 1 / math.radians(2.0) ** 2])
        for a, b, z in self.loops:
            I.append(idx[a]); J.append(idx[b]); Z.append(z); INF.append(lp)
        Xn = optimize_graph(X0[nodes], I, J, np.array(Z), np.array(INF))
        # correction de chaque keyframe : celle de ses deux noeuds, au prorata du parcours
        C = np.array([compose(Xn[q], inverse(X0[k])) for q, k in enumerate(nodes)])
        X = X0.copy()
        for a, b, qa in zip(nodes[:-1], nodes[1:], range(len(nodes) - 1)):
            ta, tb = self.kf[a]['travel'], self.kf[b]['travel']
            for k in range(a, b):
                w = (self.kf[k]['travel'] - ta) / max(tb - ta, 1e-6)
                c = (1 - w) * C[qa] + w * C[qa + 1]
                c[2] = float(wrap(C[qa][2] + w * float(wrap(C[qa + 1][2] - C[qa][2]))))
                X[k] = compose(c, X0[k])
        X[n - 1] = Xn[idx[n - 1]]
        last_old = X0[-1]
        for k, x in zip(self.kf, X):
            k['pose'] = x
        self.pose = compose(X[-1], between(last_old, self.pose))
        shift = float(np.hypot(*(X[-1][:2] - last_old[:2])))
        rot = math.degrees(float(wrap(X[-1][2] - last_old[2])))
        start = self.kf[j]['travel'] <= self.loop_start
        self.log('graphe : boucle %d (kf %d -> %d), %d noeuds, correction %.1f cm %.1f deg%s' % (
            len(self.loops), j, n - 1, len(nodes), 100 * shift, rot, ' -> retour au depart' if start else ''))
        if start:
            self._close(j, X[-1], score, shift, rot)
        else:
            sub = self.kf[-self.p['submap_kf']:]
            self.field = make_field(np.vstack([transform(k['pose'], k['pts']) for k in sub]),
                                    self.p['res'], self.p['sigma'])
            self._rebuild_occ()

    def _close(self, j, loop_pose, score, shift=0.0, rot=0.0):
        """Retour au départ : les poses sont déjà corrigées par le graphe ; la carte est figée."""
        n = len(self.kf)
        W = np.vstack([transform(k['pose'], k['pts']) for k in self.kf])
        self.field = make_field(W, self.p['res'], self.p['sigma'], coarse=True)
        self.mode = 'loc'
        self.loop = dict(score=score, n_kf=n, travel=self.travel, shift=shift, rot=rot, n_loops=len(self.loops))
        self._rebuild_occ()
        self.log('carte du tour 1 figee : %d keyframes, %.1f m, %d boucle(s), correction %.1f cm %.1f deg' % (
            n, self.travel, len(self.loops), 100 * shift, rot))

    def _rebuild_occ(self):
        """Carte d'occupation refaite avec les poses corrigées (un keyframe tous les occ_every m)."""
        self.occ.clear()
        last = None
        for k in self.kf:
            if last is None or math.hypot(*(k['pose'][:2] - last[:2])) >= self.occ_every:
                self.occ.add(k['pose'], k['pts'])
                last = k['pose']
        self.occ_last = self.pose.copy()
        self.occ_version += 1

    # ---------------------------------------------------------------- /map
    def _occupancy(self, pts):
        if self.occ_last is not None:
            d = between(self.occ_last, self.pose)
            if math.hypot(d[0], d[1]) < self.occ_every and abs(d[2]) < self.occ_ang:
                return
        self.occ.add(self.pose, pts)
        self.occ_last = self.pose.copy()
        self.occ_version += 1
