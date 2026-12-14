"""carte_maison.py - SLAM 2D "maison" pour la voiture AU516 (sans slam_toolbox). NUMPY SEUL.

Chaîne (tout est embarquable sur le Pi : aucune dépendance hors numpy) :
  1. scan_to_base : scan -> points dans base_link (convention de nav_core.geometry.scan_to_points).
     deskew : redressement optionnel (vitesse constante) ; inutile une fois les boucles fermées.
  2. FrontEnd : odométrie lidar. Chaque scan est recalé contre la sous-carte des 25 derniers keyframes
     (champ de vraisemblance lissé, sigma 4 cm) : recherche corrélative +-8 cm / +-5° (pas 1°) puis
     Gauss-Newton bilinéaire. L'odométrie roues ne sert QUE d'amorce (son cap est faux de ~15 %).
     Keyframe tous les 10 cm / 5°.
  3. Slam : fermeture de boucle à chaque repassage (keyframe à < 0,6 m d'un keyframe vieux de > 15 s) :
     recalage large +-0,3 m / +-12° contre la sous-carte de l'ancien keyframe, information = inverse de
     la covariance de la nappe de corrélation fine (un couloir ne contraint pas l'axe longitudinal),
     refus si écart-type de cap > 2°. Graphe de poses SE(2), Gauss-Newton dense vectorisé + Cauchy.
  4. Localizer : localisation sur carte figée (ex. carte du tour 1 corrigée), un recalage local par scan.
  5. occupancy : carte d'occupation façon Karto (impacts / passages > 0,1), int8 -1/0/100 comme /map.

Usage type (voir scenarios.py / slam_run.py) :
    S = Slam()
    for i, (t, ranges, odom_pose) in enumerate(flux):
        pts, _ = scan_to_base(ranges, amin, inc)
        pose_map, score, new_kf = S.step(i, t, pts, odom_pose)   # odom_pose = TF odom->base_link (x, y, yaw)
    S.optimize()
    grid, (ox, oy), _, _ = occupancy([k['pts'] for k in S.fe.kf], np.array(S.nodes))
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
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])


def between(a, b):
    """a^-1 (+) b : pose de b dans le repère de a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])])


def transform(pose, pts):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.column_stack((c * pts[:, 0] - s * pts[:, 1] + pose[0], s * pts[:, 0] + c * pts[:, 1] + pose[1]))


# ============================================================================ scans


def scan_to_base(ranges, amin, inc, rmin=0.15, rmax=6.0, laser_x=0.22, laser_y=0.0, laser_yaw=math.pi,
                 body=(-0.06, 0.30, 0.10)):
    """Scan brut -> (points (N,2) dans base_link, indices de faisceau (N,)). Convention identique à
    nav_core.geometry.scan_to_points (angle = amin + inc*i + laser_yaw, puis translation laser_x)."""
    r = np.asarray(ranges, dtype=float)
    i = np.arange(r.size)
    ok = np.isfinite(r) & (r >= rmin) & (r <= rmax)
    r, i = r[ok], i[ok]
    a = amin + inc * i + laser_yaw
    pts = np.column_stack((r * np.cos(a) + laser_x, r * np.sin(a) + laser_y))
    inb = (pts[:, 0] > body[0]) & (pts[:, 0] < body[1]) & (np.abs(pts[:, 1]) < body[2])
    return pts[~inb], i[~inb]


def deskew(pts, idx, n_beams, v, w, period=0.1, order=-1):
    """Ramène chaque point à la pose de base_link en fin de tour (vitesse v, w constantes).

    order = -1 : l'indice 0 est mesuré EN DERNIER (rplidar/sllidar : angle ROS = pi - angle brut,
    le lidar tourne en sens horaire) ; order = +1 : l'indice 0 est mesuré en premier.
    """
    if order == 0 or pts.shape[0] == 0:
        return pts
    frac = idx / float(n_beams)
    dt = -frac * period if order < 0 else -(1.0 - frac) * period  # temps de mesure - fin du tour (<= 0)
    th = w * dt
    # déplacement de base_link entre t_mesure et t_fin, exprimé dans base_link(t_fin) : pose(dt) = exp((v,0,w) dt)
    with np.errstate(invalid='ignore', divide='ignore'):
        k = np.where(np.abs(th) > 1e-9, np.sin(th) / np.where(np.abs(th) > 1e-9, w, 1.0), v * 0 + dt)
        k2 = np.where(np.abs(th) > 1e-9, (1 - np.cos(th)) / np.where(np.abs(th) > 1e-9, w, 1.0), 0.0)
    tx = v * k
    ty = v * k2
    c, s = np.cos(th), np.sin(th)
    x = c * pts[:, 0] - s * pts[:, 1] + tx
    y = s * pts[:, 0] + c * pts[:, 1] + ty
    return np.column_stack((x, y))


def voxel(pts, size):
    """Sous-échantillonnage : un point (le premier) par case de `size` m."""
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
    """Flou gaussien séparable (numpy seul, par décalages)."""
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
    """Champ de vraisemblance lisse M(x, y) in [0, 1] construit à partir de points-monde."""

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
        b = _blur(hit, g)
        self.M = np.clip(b / g[g.size // 2], 0.0, 1.0)  # une ligne continue de cases occupées -> 1

    # -- interpolation bilinéaire + gradient (coordonnées monde)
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
        val = (1 - fv) * ((1 - fu) * m00 + fu * m10) + fv * ((1 - fu) * m01 + fu * m11)
        val = np.where(ok, val, 0.0)
        if not grad:
            return val
        dx = ((1 - fv) * (m10 - m00) + fv * (m11 - m01)) / self.res
        dy = ((1 - fu) * (m01 - m00) + fu * (m11 - m10)) / self.res
        return val, np.where(ok, dx, 0.0), np.where(ok, dy, 0.0)

    def cells(self, xy):
        ix = np.floor((xy[:, 0] - self.ox) / self.res).astype(int)
        iy = np.floor((xy[:, 1] - self.oy) / self.res).astype(int)
        return ix, iy


# ============================================================================ recalage


def correlative(field, pts, init, lin=0.10, ang=math.radians(6), dang=math.radians(1.0), stride=1, topk=1):
    """Recherche exhaustive (angle x translation en pas de cases) ; renvoie [(score, pose), ...] triés."""
    res = field.res
    W = int(round(lin / res / stride))
    offs = np.arange(-W, W + 1) * stride
    DX, DY = np.meshgrid(offs, offs)
    DX, DY = DX.ravel(), DY.ravel()
    angles = init[2] + np.arange(-ang, ang + 1e-9, dang)
    n = pts.shape[0]
    results = []
    Mpad = np.pad(field.M, W * stride + 1)
    P = W * stride + 1
    for th in angles:
        c, s = math.cos(th), math.sin(th)
        x = c * pts[:, 0] - s * pts[:, 1] + init[0]
        y = s * pts[:, 0] + c * pts[:, 1] + init[1]
        ix, iy = field.cells(np.column_stack((x, y)))
        ok = (ix >= 0) & (ix < field.w) & (iy >= 0) & (iy < field.h)
        ixo, iyo = ix[ok] + P, iy[ok] + P
        vals = Mpad[iyo[:, None] + DY[None, :], ixo[:, None] + DX[None, :]]  # (n_ok, n_offsets)
        sc = vals.sum(0) / max(n, 1)
        results.append(sc)
    S = np.array(results)  # (n_ang, n_off)
    flat = np.argsort(S.ravel())[::-1][:max(topk, 1) * 20]
    out = []
    for f in flat:
        a, o = divmod(int(f), DX.size)
        pose = np.array([init[0] + DX[o] * res, init[1] + DY[o] * res, angles[a]])
        out.append((float(S[a, o]), pose))
    return out, S, (angles, DX * res, DY * res)


def gauss_newton(field, pts, init, iters=10, w_prior=None, prior=None):
    """Raffinement (Hector) : min sum (1 - M(T p))^2 (+ prior optionnel)."""
    pose = np.array(init, float)
    for _ in range(iters):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        x = c * pts[:, 0] - s * pts[:, 1] + pose[0]
        y = s * pts[:, 0] + c * pts[:, 1] + pose[1]
        m, gx, gy = field.sample(np.column_stack((x, y)), grad=True)
        r = 1.0 - m
        dth_x = -s * pts[:, 0] - c * pts[:, 1]
        dth_y = c * pts[:, 0] - s * pts[:, 1]
        J = np.column_stack((gx, gy, gx * dth_x + gy * dth_y))
        H = J.T @ J + 1e-6 * np.eye(3)
        b = J.T @ r
        if w_prior is not None:
            d = pose - prior
            d[2] = wrap(d[2])
            H += np.diag(w_prior)
            b -= w_prior * d
        try:
            dp = np.linalg.solve(H, b)
        except np.linalg.LinAlgError:
            break
        pose = pose + dp
        pose[2] = float(wrap(pose[2]))
        if abs(dp[0]) < 1e-4 and abs(dp[1]) < 1e-4 and abs(dp[2]) < 1e-4:
            break
    return pose, float(np.mean(field.sample(transform(pose, pts))))


def match(field, pts, init, lin=0.08, ang=math.radians(5), dang=math.radians(1.0), refine=True, fast_score=None,
          gn_iters=10):
    """Recalage local. fast_score : si le Gauss-Newton lancé directement depuis `init` atteint ce score
    (et ne s'éloigne pas de plus de lin/ang), on saute la recherche corrélative (chemin rapide)."""
    if fast_score is not None:
        p1, s1 = gauss_newton(field, pts, init, iters=gn_iters)
        d = p1 - init
        if s1 >= fast_score and math.hypot(d[0], d[1]) < lin and abs(wrap(d[2])) < ang:
            return p1, s1
    out, _, _ = correlative(field, pts, init, lin=lin, ang=ang, dang=dang)
    sc, pose = out[0]
    if refine:
        p2, sc2 = gauss_newton(field, pts, pose, iters=gn_iters)
        if sc2 >= sc - 1e-3 and np.hypot(*(p2[:2] - pose[:2])) < 2 * field.res + lin:
            return p2, sc2
    return pose, sc


def match_wide(field, pts, init, lin=0.4, ang=math.radians(20), sep_lin=0.15, sep_ang=math.radians(6)):
    """Recalage large en deux niveaux (champ grossier puis fin). Renvoie pose, score, ambiguïté
    (rapport du 2e meilleur pic éloigné au meilleur)."""
    coarse = field.coarse if hasattr(field, 'coarse') else None
    f0 = coarse if coarse is not None else field
    pts_c = voxel(pts, 0.05)
    out, S, (angles, dxs, dys) = correlative(f0, pts_c, init, lin=lin, ang=ang, dang=math.radians(2.0),
                                              stride=1, topk=50)
    best_sc, best = out[0]
    # 2e pic éloigné (ambiguïté)
    second = 0.0
    for sc, p in out[1:]:
        if np.hypot(*(p[:2] - best[:2])) > sep_lin or abs(wrap(p[2] - best[2])) > sep_ang:
            second = sc
            break
    if second == 0.0:  # cherche dans toute la nappe
        A, O = np.meshgrid(angles, np.arange(dxs.size), indexing='ij')
        far = (np.hypot(init[0] + dxs[O] - best[0], init[1] + dys[O] - best[1]) > sep_lin) | \
              (np.abs(wrap(A - best[2])) > sep_ang)
        second = float(S[far].max()) if far.any() else 0.0
    pose, sc = match(field, pts, best, lin=0.06, ang=math.radians(2.5), dang=math.radians(0.5))
    return pose, sc, second / max(best_sc, 1e-9), best_sc


def surface_cov(S, grid, best_pose, frac=0.97, floor=(0.02, 0.02, math.radians(0.5))):
    """Covariance (x, y, th) de la nappe de corrélation : cellules dont le score >= frac * max.
    Une nappe allongée (couloir) donne une grande variance le long du couloir (contrainte faible),
    une nappe ponctuelle donne une contrainte forte dans toutes les directions."""
    angles, dxs, dys, init = grid
    smax = S.max()
    a, o = np.nonzero(S >= frac * smax)
    w = S[a, o] - frac * smax + 1e-6
    X = np.column_stack((init[0] + dxs[o], init[1] + dys[o], wrap(angles[a] - best_pose[2]) + best_pose[2]))
    m = (w[:, None] * X).sum(0) / w.sum()
    D = X - m
    C = (w[:, None, None] * D[:, :, None] * D[:, None, :]).sum(0) / w.sum()
    return C + np.diag(np.square(floor))


def match_loop(field, pts, init, lin=0.3, ang=math.radians(12), frac=0.97, fine_lin=0.15):
    """Recalage de fermeture de boucle : pose fine + covariance de la nappe grossière."""
    f0 = field.coarse if hasattr(field, 'coarse') else field
    pts_c = voxel(pts, 0.05)
    out, S, (angles, dxs, dys) = correlative(f0, pts_c, init, lin=lin, ang=ang, dang=math.radians(2.0))
    best_sc, best = out[0]
    pose, sc = match(field, pts, best, lin=0.06, ang=math.radians(2.5), dang=math.radians(0.5))
    # nappe fine autour de la solution (cases de 2,5 cm, pas de 0,5°) pour la covariance
    pf = voxel(pts, 0.03)
    _, Sf, (af, dxf, dyf) = correlative(field, pf, pose, lin=fine_lin, ang=math.radians(4), dang=math.radians(0.5))
    C = surface_cov(Sf, (af, dxf, dyf, pose), pose, frac=frac)
    return pose, sc, C, best_sc


def make_field(pts, res=0.025, sigma=0.04, coarse=False):
    f = Field(pts, res=res, sigma=sigma)
    if coarse:
        f.coarse = Field(pts, res=0.05, sigma=0.07, bounds=((f.ox, f.oy), (f.ox + f.w * res, f.oy + f.h * res)))
    return f


# ============================================================================ front-end


class FrontEnd:
    """Odométrie lidar : recalage de chaque scan contre la sous-carte des derniers keyframes."""

    def __init__(self, kf_dist=0.10, kf_ang=math.radians(5), submap_kf=25, res=0.025, sigma=0.04,
                 voxel_size=0.03, lin=0.08, ang=math.radians(5), dang=math.radians(1.0), fast_score=None,
                 gn_iters=10):
        self.kf_dist, self.kf_ang, self.submap_kf = kf_dist, kf_ang, submap_kf
        self.fast_score, self.gn_iters = fast_score, gn_iters
        self.res, self.sigma, self.voxel_size = res, sigma, voxel_size
        self.lin, self.ang, self.dang = lin, ang, dang
        self.kf = []  # dicts: i (scan), pose, pts (base, sous-échantillonnés)
        self.field = None
        self.pose = np.zeros(3)
        self.prev_odom = None
        self.timing = []

    def _rebuild(self):
        sub = self.kf[-self.submap_kf:]
        W = np.vstack([transform(k['pose'], k['pts']) for k in sub])
        self.field = make_field(W, self.res, self.sigma)

    def step(self, i, pts, odom):
        t0 = time.perf_counter()
        p = voxel(pts, self.voxel_size)
        if self.prev_odom is None:
            pred = self.pose.copy()
        else:
            pred = compose(self.pose, between(self.prev_odom, odom))
        self.prev_odom = odom
        if self.field is None or p.shape[0] < 20:
            pose, score = pred, float('nan')
        else:
            pose, score = match(self.field, p, pred, lin=self.lin, ang=self.ang, dang=self.dang,
                                fast_score=self.fast_score, gn_iters=self.gn_iters)
        self.pose = pose
        new_kf = False
        if not self.kf:
            new_kf = True
        else:
            d = between(self.kf[-1]['pose'], pose)
            new_kf = math.hypot(d[0], d[1]) > self.kf_dist or abs(d[2]) > self.kf_ang
        if new_kf and p.shape[0] >= 20:
            self.kf.append(dict(i=i, pose=pose.copy(), pts=p))
            self._rebuild()
        self.timing.append(time.perf_counter() - t0)
        return pose, score, new_kf


# ============================================================================ graphe de poses


def optimize_graph(poses, edges, iters=15, fix=0, robust=None, verbose=False, tol=1e-5):
    """Gauss-Newton sur SE(2), assemblage vectorisé (numpy seul), résolution dense.
    edges : (i, j, z (3,), info (3,3)). robust : échelle de Cauchy (écart normalisé) ou None.
    Renvoie les poses optimisées et le poids final de chaque arête."""
    X = np.array(poses, float).copy()
    n = X.shape[0]
    if not edges:
        return X, np.zeros(0)
    I = np.array([e[0] for e in edges]); J = np.array([e[1] for e in edges])
    Z = np.array([e[2] for e in edges], float)
    INF = np.array([e[3] for e in edges], float)
    m = len(edges)
    cz, sz = np.cos(Z[:, 2]), np.sin(Z[:, 2])
    RzT = np.stack([np.stack([cz, sz], -1), np.stack([-sz, cz], -1)], 1)  # (m,2,2)
    rows = np.concatenate([3 * I[:, None] + np.arange(3), 3 * J[:, None] + np.arange(3)], 1)  # (m,6)
    RR = np.repeat(rows, 6, 1).ravel(); CC = np.tile(rows, (1, 6)).ravel()
    wts = np.ones(m)
    for it in range(iters):
        xi, xj = X[I], X[J]
        ci, si = np.cos(xi[:, 2]), np.sin(xi[:, 2])
        RiT = np.stack([np.stack([ci, si], -1), np.stack([-si, ci], -1)], 1)
        dRiT = np.stack([np.stack([-si, ci], -1), np.stack([-ci, -si], -1)], 1)
        dt = xj[:, :2] - xi[:, :2]
        R = np.einsum('mab,mbc->mac', RzT, RiT)
        e = np.empty((m, 3))
        e[:, :2] = np.einsum('mab,mb->ma', RzT, np.einsum('mab,mb->ma', RiT, dt) - Z[:, :2])
        e[:, 2] = wrap(xj[:, 2] - xi[:, 2] - Z[:, 2])
        Jac = np.zeros((m, 3, 6))
        Jac[:, :2, :2] = -R
        Jac[:, :2, 2] = np.einsum('mab,mb->ma', RzT, np.einsum('mab,mb->ma', dRiT, dt))
        Jac[:, 2, 2] = -1.0
        Jac[:, :2, 3:5] = R
        Jac[:, 2, 5] = 1.0
        c2 = np.einsum('ma,mab,mb->m', e, INF, e)
        wts = 1.0 / (1.0 + c2 / robust ** 2) if robust is not None else np.ones(m)
        Om = INF * wts[:, None, None]
        JtO = np.einsum('mai,mab->mib', Jac, Om)  # (m,6,3)
        Hb = np.einsum('mib,mbj->mij', JtO, Jac)  # (m,6,6)
        bb = np.einsum('mib,mb->mi', JtO, e)  # (m,6)
        H = np.zeros(3 * n * 3 * n)
        np.add.at(H, RR * (3 * n) + CC, Hb.ravel())
        H = H.reshape(3 * n, 3 * n)
        b = np.zeros(3 * n)
        np.add.at(b, rows.ravel(), bb.ravel())
        f3 = slice(3 * fix, 3 * fix + 3)
        H[f3, f3] += 1e9 * np.eye(3)
        dx = np.linalg.solve(H, -b)
        X += dx.reshape(-1, 3)
        X[:, 2] = wrap(X[:, 2])
        if verbose:
            print('  GN it %d chi2 %.1f |dx| %.2e' % (it, float(c2.sum()), np.abs(dx).max()))
        if np.abs(dx).max() < tol:
            break
    return X, wts


# ============================================================================ carte d'occupation


def occupancy(scan_pts_list, poses, res=0.025, bounds=None, origin_xy=None, min_pass=2, occ_thr=0.1,
              max_range=4.0, step=None, origins=None):
    """Carte façon Karto/slam_toolbox : comptes de passage / d'impact, case occupée si
    impacts/passages > occ_thr (passages >= min_pass). Renvoie grid int8 (-1/0/100), (ox, oy), hits, passes.
    scan_pts_list : points dans base_link ; origins : origine des rayons dans base_link (lidar)."""
    if bounds is None:
        allp = np.vstack([transform(p, s) for p, s in zip(poses, scan_pts_list)])
        lo, hi = allp.min(0) - 0.3, allp.max(0) + 0.3
    else:
        lo, hi = np.asarray(bounds[0]), np.asarray(bounds[1])
    w = int(math.ceil((hi[0] - lo[0]) / res))
    h = int(math.ceil((hi[1] - lo[1]) / res))
    hits = np.zeros(h * w, np.int32)
    passes = np.zeros(h * w, np.int32)
    step = step or res * 0.5
    lid = np.array([0.22, 0.0]) if origins is None else np.asarray(origins)
    for pose, pts in zip(poses, scan_pts_list):
        if pts.shape[0] == 0:
            continue
        o = transform(pose, lid[None, :])[0]
        P = transform(pose, pts)
        d = P - o
        L = np.hypot(d[:, 0], d[:, 1])
        keep = L <= max_range
        P, d, L = P[keep], d[keep], L[keep]
        n = np.ceil(L / step).astype(int)
        nmax = int(n.max()) if n.size else 0
        if nmax == 0:
            continue
        s = np.arange(nmax) * step
        S = s[None, :] / np.maximum(L[:, None], 1e-9)
        valid = s[None, :] < (L[:, None] - res * 0.5)
        X = o[0] + d[:, 0:1] * S
        Y = o[1] + d[:, 1:2] * S
        ix = np.floor((X[valid] - lo[0]) / res).astype(int)
        iy = np.floor((Y[valid] - lo[1]) / res).astype(int)
        ok = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        cells = np.unique(iy[ok] * w + ix[ok])
        passes[cells] += 1
        hx = np.floor((P[:, 0] - lo[0]) / res).astype(int)
        hy = np.floor((P[:, 1] - lo[1]) / res).astype(int)
        ok = (hx >= 0) & (hx < w) & (hy >= 0) & (hy < h)
        hc = np.unique(hy[ok] * w + hx[ok])
        hits[hc] += 1
        passes[hc] += 1
    grid = np.full(h * w, -1, np.int8)
    known = passes >= min_pass
    ratio = np.where(passes > 0, hits / np.maximum(passes, 1), 0)
    grid[known & (ratio > occ_thr)] = 100
    grid[known & (ratio <= occ_thr)] = 0
    return grid.reshape(h, w), (lo[0], lo[1]), hits.reshape(h, w), passes.reshape(h, w)


# ============================================================================ SLAM complet (front-end + boucles + graphe)


class Slam:
    """Front-end lidar + détection de boucles par repassage + graphe de poses.

    Deux repères : `fe` (odométrie lidar, continue, dérive lentement) et `map` (optimisé).
    map_T_fe = correction courante ; pose carte d'un scan = map_T_fe (+) pose_fe.
    """

    def __init__(self, fe=None, lc_every=3, lc_radius=0.6, lc_min_dt=15.0, lc_lin=0.30,
                 lc_ang=math.radians(12), lc_win=12, lc_score=0.55, lc_amb=0.92, lc_max_cand=2,
                 sig_odo=(0.02, 0.02, math.radians(0.5)), sig_lc=(0.03, 0.03, math.radians(1.0)),
                 robust=3.0, optimize_every=1, verbose=False, use_cov=True, lc_max_sth=math.radians(2.0)):
        self.fe = fe or FrontEnd()
        self.lc_every, self.lc_radius, self.lc_min_dt = lc_every, lc_radius, lc_min_dt
        self.lc_lin, self.lc_ang, self.lc_win = lc_lin, lc_ang, lc_win
        self.lc_score, self.lc_amb, self.lc_max_cand = lc_score, lc_amb, lc_max_cand
        self.info_odo = np.diag(1.0 / np.square(sig_odo))
        self.info_lc = np.diag(1.0 / np.square(sig_lc))
        self.robust, self.optimize_every = robust, optimize_every
        self.use_cov, self.lc_max_sth = use_cov, lc_max_sth
        self.nodes = []  # pose carte optimisée de chaque keyframe
        self.edges = []  # (i, j, z, info)
        self.loops = []  # (i, j, score, amb)
        self.times = []  # temps de chaque keyframe
        self.map_T_fe = np.zeros(3)
        self.pending = 0
        self.verbose = verbose
        self.t_lc, self.t_opt = [], []

    def step(self, i, t, pts, odom):
        pose_fe, score, new_kf = self.fe.step(i, pts, odom)
        if new_kf and len(self.fe.kf) > len(self.nodes):
            self._add_node(t)
        return compose(self.map_T_fe, pose_fe), score, new_kf

    def _add_node(self, t):
        kf = self.fe.kf
        k = len(kf) - 1
        self.times.append(t)
        if k == 0:
            self.nodes.append(kf[0]['pose'].copy())
            return
        z = between(kf[k - 1]['pose'], kf[k]['pose'])
        self.edges.append((k - 1, k, z, self.info_odo))
        self.nodes.append(compose(self.nodes[k - 1], z))
        if k % self.lc_every == 0:
            t0 = time.perf_counter()
            self._try_loops(k)
            self.t_lc.append(time.perf_counter() - t0)
        if self.pending >= self.optimize_every:
            self.optimize()

    def _try_loops(self, k):
        N = np.array(self.nodes)
        T = np.array(self.times)
        old = np.where(T < T[k] - self.lc_min_dt)[0]
        if old.size == 0:
            return
        d = np.hypot(N[old, 0] - N[k, 0], N[old, 1] - N[k, 1])
        near = old[d < self.lc_radius]
        if near.size == 0:
            return
        # un candidat par "passage" (groupes séparés dans le temps), le plus proche d'abord
        order = near[np.argsort(d[d < self.lc_radius])]
        chosen = []
        for j in order:
            if all(abs(T[j] - T[c]) > self.lc_min_dt / 2 for c in chosen):
                chosen.append(j)
            if len(chosen) >= self.lc_max_cand:
                break
        kf = self.fe.kf
        for j in chosen:
            lo, hi = max(0, j - self.lc_win), min(len(kf), j + self.lc_win + 1)
            lo = max(lo, 0)
            idx = [m for m in range(lo, hi) if T[m] < T[k] - self.lc_min_dt]
            W = np.vstack([transform(N[m], kf[m]['pts']) for m in idx])
            F = make_field(W, self.fe.res, self.fe.sigma, coarse=True)
            if self.use_cov:
                pose, sc, C, _ = match_loop(F, kf[k]['pts'], N[k], lin=self.lc_lin, ang=self.lc_ang)
                sth = math.sqrt(C[2, 2])
                ok = sc >= self.lc_score and sth <= self.lc_max_sth
                # covariance exprimée dans le repère de j (l'arête est relative à j)
                c, s = math.cos(N[j][2]), math.sin(N[j][2])
                R = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1.0]])
                info = np.linalg.inv(R @ C @ R.T)
                amb = sth
            else:
                pose, sc, amb, _ = match_wide(F, kf[k]['pts'], N[k], lin=self.lc_lin, ang=self.lc_ang)
                ok = sc >= self.lc_score and amb <= self.lc_amb
                info = self.info_lc
            if self.verbose:
                print('  boucle %d<-%d score %.2f amb/sth %.3f %s' % (j, k, sc, amb, 'OK' if ok else '--'))
            if ok:
                self.edges.append((j, k, between(N[j], pose), info))
                self.loops.append((j, k, sc, amb))
                self.pending += 1

    def optimize(self, iters=10):
        t0 = time.perf_counter()
        X, w = optimize_graph(self.nodes, self.edges, iters=iters, robust=self.robust)
        self.nodes = [x for x in X]
        self.weights = w
        last = len(self.nodes) - 1
        self.map_T_fe = compose(self.nodes[last], inverse(self.fe.kf[last]['pose']))
        self.pending = 0
        self.t_opt.append(time.perf_counter() - t0)

    def scan_poses(self, kf_of_scan, fe_poses):
        """Pose carte de chaque scan : rattachée à son dernier keyframe."""
        out = np.zeros((len(fe_poses), 3))
        for s, (k, pfe) in enumerate(zip(kf_of_scan, fe_poses)):
            if k < 0:
                out[s] = pfe
            else:
                out[s] = compose(self.nodes[k], between(self.fe.kf[k]['pose'], pfe))
        return out


# ============================================================================ localisation sur carte figée


class Localizer:
    """Localisation scan -> carte figée (ex. carte du tour 1 corrigée), amorcée par l'odométrie.
    Coût : un recalage local par scan (champ précalculé une fois)."""

    def __init__(self, map_pts, pose0, res=0.025, sigma=0.04, voxel_size=0.03, lin=0.08, ang=math.radians(5),
                 dang=math.radians(1.0), lost_score=0.55, wide_lin=0.30, wide_ang=math.radians(15), fast_score=None,
                 gn_iters=10):
        self.field = make_field(map_pts, res, sigma, coarse=True)
        self.pose = np.array(pose0, float)
        self.voxel_size, self.lin, self.ang, self.dang = voxel_size, lin, ang, dang
        self.lost_score, self.wide_lin, self.wide_ang = lost_score, wide_lin, wide_ang
        self.fast_score, self.gn_iters = fast_score, gn_iters
        self.prev_odom = None
        self.timing, self.n_wide = [], 0

    def step(self, pts, odom):
        t0 = time.perf_counter()
        p = voxel(pts, self.voxel_size)
        pred = self.pose if self.prev_odom is None else compose(self.pose, between(self.prev_odom, odom))
        self.prev_odom = odom
        if p.shape[0] < 20:
            self.pose = pred
            self.timing.append(time.perf_counter() - t0)
            return pred, float('nan')
        pose, sc = match(self.field, p, pred, lin=self.lin, ang=self.ang, dang=self.dang,
                         fast_score=self.fast_score, gn_iters=self.gn_iters)
        if sc < self.lost_score:  # recherche élargie (perte de suivi possible)
            pw, sw, _, _ = match_wide(self.field, p, pred, lin=self.wide_lin, ang=self.wide_ang)
            self.n_wide += 1
            if sw > sc:
                pose, sc = pw, sw
        self.pose = pose
        self.timing.append(time.perf_counter() - t0)
        return pose, sc


def map_points(slam, max_kf=None):
    """Nuage de points-monde de la carte (keyframes, poses optimisées)."""
    n = len(slam.nodes) if max_kf is None else min(max_kf, len(slam.nodes))
    return np.vstack([transform(slam.nodes[k], slam.fe.kf[k]['pts']) for k in range(n)])
