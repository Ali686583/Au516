"""Épreuve en deux tours (sans dépendance ROS).

Tour 1 (découverte) : la piste est inconnue ; PlanNavigator la parcourt pendant que SLAM la cartographie.
Fin du tour 1 = l'avant de la voiture recoupe la ligne de départ. La voiture s'arrête, puis :
  1. RacePlanner cherche sur la carte SLAM le tour complet le plus RAPIDE (recherche A* sur des arcs
     avant/arrière : les virages trop serrés pour un seul arc sont planifiés en manœuvres, avec le
     moins possible de changements de sens) ;
  2. chaque tronçon en marche avant est lissé (trajectoire de course : on coupe les virages autant que
     les murs le permettent) puis reçoit un profil de vitesse (ligne droite, virage, freinage) ;
Tour 2 (rapide) : la voiture suit cette trajectoire (poursuite de point, marche avant et arrière),
en surveillant le scan. Écart trop grand ou obstacle imprévu -> le navigateur local reprend la main
jusqu'à pouvoir rejoindre la trajectoire. Après race_laps tours rapides, la voiture s'arrête.
"""

import heapq
from collections import deque
import math
import threading
import time
from dataclasses import dataclass

import numpy as np

from .control import clamp
from .geometry import arc_free
from .navigator import NavOutput
from .planner import STEER_ONLY_V, PlanNavigator, _wrap, footprint_samples

try:
    from scipy.ndimage import distance_transform_edt as _scipy_edt
except Exception:  # pragma: no cover
    _scipy_edt = None

DISCOVER, PLANNING, RACE, FALLBACK, FINISHED = 'DISCOVER', 'PLANNING', 'RACE', 'FALLBACK', 'FINISHED'


def distance_field(occ, res, cap=0.40):
    """Distance (m) de chaque case au plus proche obstacle (plafonnée à `cap`)."""
    if not occ.any():
        return np.full(occ.shape, cap)
    if _scipy_edt is not None:
        return np.minimum(_scipy_edt(~occ) * res, cap)
    return _edt_numpy(occ, res, cap)


def _edt_numpy(occ, res, cap):
    """Distance euclidienne exacte (plafonnée) sans scipy : distance horizontale par balayages, puis
    minimum sur les décalages verticaux |dy| <= cap (2 x cap/res décalages au lieu de (cap/res)²)."""
    r = int(math.ceil(cap / res))
    big = r + 1
    ny, nx = occ.shape
    g = np.empty(occ.shape, np.float64)
    g[:, 0] = np.where(occ[:, 0], 0.0, big)
    for i in range(1, nx):
        g[:, i] = np.where(occ[:, i], 0.0, np.minimum(g[:, i - 1] + 1.0, big))
    for i in range(nx - 2, -1, -1):
        np.minimum(g[:, i], g[:, i + 1] + 1.0, out=g[:, i])
    g2 = g * g
    d2 = g2.copy()
    for dy in range(1, min(r, ny - 1) + 1):
        c = float(dy * dy)
        np.minimum(d2[dy:], g2[:-dy] + c, out=d2[dy:])
        np.minimum(d2[:-dy], g2[dy:] + c, out=d2[:-dy])
    return np.minimum(np.sqrt(d2) * res, cap)


class RaceMap:
    """Carte du tour 1 prête pour la planification : dégagement aux murs et chemin restant jusqu'à
    l'arrivée, avec une barrière virtuelle juste derrière la voiture (on fait le tour, on ne recule pas
    pour franchir la ligne)."""

    # tolérance de contrôle : un point de la carrosserie est admis s'il est à EPS dans l'espace sûr
    EPS = 0.006

    def __init__(self, gridmap, pose, veh, margin=0.02, trail=None, geo_clear=0.05, up=2, trail_grow=0.015,
                 scan=None, scan_radius=0.7, scan_margin=0.02):
        """Espace sûr = surface balayée par la carrosserie au tour 1 (`trail` = poses parcourues, libre à
        coup sûr) + cases que la carte SLAM donne libres à au moins `margin` de tout mur ou zone
        inconnue. Grille `up` fois plus fine que la carte SLAM. self.dist = distance (m) au bord."""
        self.res = gridmap.res / up
        self.ox, self.oy, self.oyaw = gridmap.ox, gridmap.oy, gridmap.oyaw
        self.c, self.s = math.cos(-self.oyaw), math.sin(-self.oyaw)
        g = np.repeat(np.repeat(gridmap.grid, up, axis=0), up, axis=1)
        self.h, self.w = g.shape
        occ = (g > 50) | (g < 0)  # case inconnue = obstacle (jamais vue au tour 1)
        trusted = np.zeros(occ.shape, dtype=bool)
        if trail:
            jj, ii = np.mgrid[0:self.h, 0:self.w]
            cx, cy = self.center(ii, jj)
            e = trail_grow  # au tour 1 le planificateur garde plan_margin (3 cm) : surface élargie de la moitié
            lo_u, hi_u, hw = -veh.rear_overhang - e, veh.front_overhang + e, veh.width / 2 + e
            r = max(hi_u, -lo_u, hw) + 0.01
            for (x, y, yaw) in trail:
                i0, j0 = self.cell(x, y)
                n = int(r / self.res) + 2
                a0, a1, b0, b1 = max(0, j0 - n), min(self.h, j0 + n + 1), max(0, i0 - n), min(self.w, i0 + n + 1)
                if a0 >= a1 or b0 >= b1:
                    continue
                c_, s_ = math.cos(yaw), math.sin(yaw)
                dx, dy = cx[a0:a1, b0:b1] - x, cy[a0:a1, b0:b1] - y
                u, v = c_ * dx + s_ * dy, -s_ * dx + c_ * dy
                trusted[a0:a1, b0:b1] |= (u > lo_u) & (u < hi_u) & (np.abs(v) < hw)
        if scan is not None and scan.shape[0] > 20:
            trusted |= self._scan_free(pose, veh, scan, scan_radius, scan_margin)
        self.n_visited = int(trusted.sum())
        self.trusted = trusted
        blocked = occ & ~trusted
        x, y, yaw = pose
        hx, hy = math.cos(yaw), math.sin(yaw)
        nx_, ny_ = -hy, hx
        bx, by = x - (veh.rear_overhang + 0.06) * hx, y - (veh.rear_overhang + 0.06) * hy
        # barrière : de part et d'autre de la voiture jusqu'au premier mur (0,7 m maxi)
        ends = []
        for sgn in (1, -1):
            t = 0.0
            while t < 0.7:
                i, j = self.cell(bx + sgn * t * nx_, by + sgn * t * ny_)
                if not (0 <= i < self.w and 0 <= j < self.h) or blocked[j, i]:
                    break
                t += self.res / 2
            ends.append(t + self.res)
        self.barrier = ((bx + ends[0] * nx_, by + ends[0] * ny_), (bx - ends[1] * nx_, by - ends[1] * ny_))
        bar = np.zeros(occ.shape, dtype=bool)
        for t in np.arange(-ends[1], ends[0] + 1e-9, self.res / 3):
            for back in (0.0, 0.7 * self.res):
                i, j = self.cell(bx + t * nx_ - back * hx, by + t * ny_ - back * hy)
                if 0 <= i < self.w and 0 <= j < self.h:
                    bar[j, i] = True
        self.dist_map = np.maximum(distance_field(occ | bar, self.res) - self.res / 2, 0.0)
        allowed = ((trusted | (self.dist_map >= margin)) & ~bar)
        self.allowed = allowed
        self.dist = np.where(allowed, np.maximum(distance_field(~allowed, self.res) - self.res / 2, 0.0), 0.0)
        # chemin restant : Dijkstra depuis les cases juste derrière la barrière (côté arrivée)
        jj, ii = np.mgrid[0:self.h, 0:self.w]
        cx, cy = self.center(ii, jj)
        sd = (cx - bx) * hx + (cy - by) * hy
        lat = (cx - bx) * nx_ + (cy - by) * ny_
        free = self.dist >= geo_clear
        goal = free & (sd < -0.02) & (sd > -0.12) & (lat < ends[0]) & (lat > -ends[1])
        self.geo = self._dijkstra(free, goal)
        self.lap_len = self.geo_near(*self._front(pose, veh))

    def _scan_free(self, pose, veh, pts, radius, margin):
        """Cases que le scan courant voit libres (rayon par rayon), à `margin` de tout point du scan."""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        lx, ly = x + veh.laser_x * c, y + veh.laser_x * s
        wx = x + c * pts[:, 0] - s * pts[:, 1]
        wy = y + s * pts[:, 0] + c * pts[:, 1]
        rng = np.hypot(wx - lx, wy - ly)
        nb = 360
        b = (np.floor((np.arctan2(wy - ly, wx - lx) + math.pi) / (2 * math.pi) * nb).astype(int)) % nb
        rmin = np.full(nb, -1.0)  # -1 : aucun retour dans ce secteur (inconnu)
        order = np.argsort(-rng)
        rmin[b[order]] = rng[order]  # la plus petite distance l'emporte (écrite en dernier)
        near = np.minimum(np.minimum(rmin, np.roll(rmin, 1)), np.roll(rmin, -1))
        i0, j0 = self.cell(lx, ly)
        n = int(radius / self.res) + 1
        a0, a1, b0, b1 = max(0, j0 - n), min(self.h, j0 + n + 1), max(0, i0 - n), min(self.w, i0 + n + 1)
        out = np.zeros((self.h, self.w), dtype=bool)
        if a0 >= a1 or b0 >= b1:
            return out
        jj, ii = np.mgrid[a0:a1, b0:b1]
        cx, cy = self.center(ii, jj)
        r = np.hypot(cx - lx, cy - ly)
        cb = (np.floor((np.arctan2(cy - ly, cx - lx) + math.pi) / (2 * math.pi) * nb).astype(int)) % nb
        lim = near[cb]
        free = (r < radius) & (lim > 0) & (r < lim - margin)
        # et à `margin` de tout point du scan (murs vus en rasant)
        hit = np.zeros(free.shape, dtype=bool)
        dx, dy = wx - self.ox, wy - self.oy
        hi = np.floor((self.c * dx - self.s * dy) / self.res).astype(int) - b0
        hj = np.floor((self.s * dx + self.c * dy) / self.res).astype(int) - a0
        ok = (hi >= 0) & (hi < b1 - b0) & (hj >= 0) & (hj < a1 - a0)
        hit[hj[ok], hi[ok]] = True
        free &= distance_field(hit, self.res, cap=margin + 0.02) - self.res / 2 >= margin
        out[a0:a1, b0:b1] = free
        return out

    def cell(self, x, y):
        dx, dy = x - self.ox, y - self.oy
        return int(math.floor((self.c * dx - self.s * dy) / self.res)), int(math.floor((self.s * dx + self.c * dy) / self.res))

    def center(self, i, j):
        u, v = (np.asarray(i) + 0.5) * self.res, (np.asarray(j) + 0.5) * self.res
        c, s = math.cos(self.oyaw), math.sin(self.oyaw)
        return self.ox + c * u - s * v, self.oy + s * u + c * v

    def _front(self, pose, veh):
        return pose[0] + veh.front_overhang * math.cos(pose[2]), pose[1] + veh.front_overhang * math.sin(pose[2])

    def _dijkstra(self, free, goal):
        d = np.full(free.shape, np.inf)
        heap = []
        for j, i in zip(*np.nonzero(goal)):
            d[j, i] = 0.0
            heap.append((0.0, int(j), int(i)))
        heapq.heapify(heap)
        r, r2 = self.res, self.res * math.sqrt(2.0)
        nb = ((-1, 0, r), (1, 0, r), (0, -1, r), (0, 1, r), (-1, -1, r2), (-1, 1, r2), (1, -1, r2), (1, 1, r2))
        h, w = free.shape
        while heap:
            dd, j, i = heapq.heappop(heap)
            if dd > d[j, i]:
                continue
            for dj, di, c in nb:
                a, b = j + dj, i + di
                if 0 <= a < h and 0 <= b < w and free[a, b] and dd + c < d[a, b]:
                    d[a, b] = dd + c
                    heapq.heappush(heap, (dd + c, a, b))
        return d

    def geo_near(self, x, y, radius=0.15):
        """Chemin restant au point (x, y) ; s'il tombe sur une case trop près d'un mur, valeur de la
        case joignable la plus proche (+ la distance), dans `radius`."""
        g = float(self.at(self.geo, x, y))
        if math.isfinite(g):
            return g
        i, j = self.cell(x, y)
        r = int(radius / self.res)
        a0, a1, b0, b1 = max(0, j - r), min(self.h, j + r + 1), max(0, i - r), min(self.w, i + r + 1)
        sub = self.geo[a0:a1, b0:b1]
        if not np.isfinite(sub).any():
            return math.inf
        jj, ii = np.mgrid[a0:a1, b0:b1]
        tot = sub + np.hypot(jj - j, ii - i) * self.res
        return float(np.nanmin(np.where(np.isfinite(tot), tot, np.nan)))

    def at(self, field, x, y):
        """Valeur du champ (plus proche case) aux points (x, y) ; inf hors de la carte."""
        x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
        dx, dy = x - self.ox, y - self.oy
        i = np.floor((self.c * dx - self.s * dy) / self.res).astype(int)
        j = np.floor((self.s * dx + self.c * dy) / self.res).astype(int)
        inside = (i >= 0) & (i < self.w) & (j >= 0) & (j < self.h)
        out = np.zeros(i.shape) if field is self.dist else np.full(i.shape, np.inf)
        out[inside] = field[j[inside], i[inside]]
        return out

    def clear(self, x, y):
        """Dégagement (m) aux points (x, y), interpolé ; 0 hors de la carte."""
        x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
        dx, dy = x - self.ox, y - self.oy
        u = (self.c * dx - self.s * dy) / self.res - 0.5
        v = (self.s * dx + self.c * dy) / self.res - 0.5
        i0, j0 = np.floor(u).astype(int), np.floor(v).astype(int)
        a, b = u - i0, v - j0
        ok = (i0 >= 0) & (i0 < self.w - 1) & (j0 >= 0) & (j0 < self.h - 1)
        i0, j0 = np.clip(i0, 0, self.w - 2), np.clip(j0, 0, self.h - 2)
        d = self.dist
        val = (d[j0, i0] * (1 - a) * (1 - b) + d[j0, i0 + 1] * a * (1 - b)
               + d[j0 + 1, i0] * (1 - a) * b + d[j0 + 1, i0 + 1] * a * b)
        return np.where(ok, val, 0.0)


@dataclass
class Segment:
    gear: int  # +1 avant, -1 arrière
    xy: np.ndarray  # (n, 2) positions de l'essieu arrière (repère carte)
    yaw: np.ndarray  # (n,)
    s: np.ndarray  # (n,) abscisse curviligne
    kappa: np.ndarray  # (n,) courbure signée (par rapport au cap de la voiture)
    v: np.ndarray  # (n,) vitesse visée (m/s, positive)


class RacePlanner:
    """Tour le plus rapide sur la carte du tour 1 : A* sur des arcs avant/arrière, puis lissage et
    profil de vitesse."""

    def __init__(self, veh, params):
        self.veh, self.p = veh, params
        fp = footprint_samples(veh, step=0.04)
        self.fx, self.fy = fp[:, 0], fp[:, 1]
        dl, dr = veh.steer_limit(1), veh.steer_limit(-1)
        self.kmax_l, self.kmax_r = math.tan(dl) / veh.wheelbase, math.tan(dr) / veh.wheelbase
        # trajectoire suivie en boucle fermée : on garde 10 % de braquage pour corriger les écarts
        u = params.race_steer_use
        fl, fr = math.atan(u * math.tan(dl)), math.atan(u * math.tan(dr))
        self.kmax_l, self.kmax_r = u * self.kmax_l, u * self.kmax_r
        prims = [(1, d, 0.15) for d in (-fr, -fr / 2, 0.0, fl / 2, fl)]
        prims += [(-1, d, 0.09) for d in (-fr, 0.0, fl)]
        prims += [(1, d, 0.06) for d in (-dr, dl)] + [(-1, d, 0.05) for d in (-dr, dl)]
        self.prims = []
        for gear, d, L in prims:  # sous-pas (dx, dy, dyaw) dans le repère de départ du mouvement
            k = math.tan(d) / veh.wheelbase
            n = max(2, int(round(L / 0.03)))
            sarr = gear * L * np.arange(1, n + 1) / n
            th = k * sarr
            if abs(k) < 1e-9:
                dx, dy = sarr, np.zeros(n)
            else:
                dx, dy = np.sin(th) / k, (1 - np.cos(th)) / k
            self.prims.append((gear, d, L, k, dx, dy, th))
        # tables pour tester tous les mouvements d'un noeud en un seul appel
        nmax = max(pr[4].size for pr in self.prims)
        pad = lambda a: np.concatenate([a, np.full(nmax - a.size, a[-1])])
        DX = np.array([pad(pr[4]) for pr in self.prims])  # (M, n)
        DY = np.array([pad(pr[5]) for pr in self.prims])
        TH = np.array([pad(pr[6]) for pr in self.prims])
        ct, st = np.cos(TH)[:, :, None], np.sin(TH)[:, :, None]
        M = len(self.prims)
        self.OX = (DX[:, :, None] + ct * self.fx - st * self.fy).reshape(M, -1)
        self.OY = (DY[:, :, None] + st * self.fx + ct * self.fy).reshape(M, -1)
        self.EX = np.array([pr[4][-1] for pr in self.prims])
        self.EY = np.array([pr[5][-1] for pr in self.prims])
        self.ETH = np.array([pr[6][-1] for pr in self.prims])
        self.PG = np.array([pr[0] for pr in self.prims])
        self.PD = np.array([pr[1] for pr in self.prims])
        self.last_stats = {}
        self.w_h = 4.0  # poids de l'heuristique A* (calcul 3 à 4 fois plus court, tour à peine plus long)

    # ------------------------------------------------------------------ recherche
    def _v_arc(self, k):
        p = self.p
        return min(p.race_v_max, math.sqrt(p.race_a_lat / max(abs(k), 1e-3)))

    def plan(self, gridmap, pose, timeout=None, trail=None, scan=None):
        """Trajectoire du tour rapide depuis `pose` (voiture arrêtée), ou None."""
        p, veh = self.p, self.veh
        t0 = time.perf_counter()
        timeout = p.race_plan_timeout if timeout is None else timeout
        rm = RaceMap(gridmap, pose, veh, margin=p.race_margin, trail=trail, trail_grow=0.5 * p.plan_margin, scan=scan)
        if not math.isfinite(rm.lap_len):
            self.last_stats = {'erreur': 'arrivée injoignable sur la carte'}
            return None
        margin = RaceMap.EPS
        fo = veh.front_overhang
        w_h = self.w_h  # A* pondéré : un peu moins optimal, beaucoup plus rapide
        kxy, kyaw = p.race_key_xy, math.radians(p.race_key_yaw)  # résolution des états déjà visités
        nyaw_ = int(round(2 * math.pi / kyaw))
        kyaw = 2 * math.pi / nyaw_

        def heur(x, y, yaw):
            g = float(rm.at(rm.geo, x + fo * math.cos(yaw), y + fo * math.sin(yaw)))
            if not math.isfinite(g):
                g = rm.geo_near(x + fo * math.cos(yaw), y + fo * math.sin(yaw), 0.08)
            return g / p.race_v_max if math.isfinite(g) else None

        nodes = [(pose[0], pose[1], pose[2], 0, -1, -1)]  # x, y, yaw, sens, parent, mouvement
        h0 = heur(*pose)
        if h0 is None:
            self.last_stats = {'erreur': 'départ hors de la carte connue'}
            return None
        openq = [(w_h * h0, 0.0, 0)]
        base_cost = np.array([L / (self._v_arc(k) if pg > 0 else p.race_v_rev) for (pg, d, L, k, _, _, _) in self.prims])
        best_g = {}
        goal_id, expanded = None, 0
        while openq:
            f, g, nid = heapq.heappop(openq)
            x, y, yaw, gear, _, _ = nodes[nid]
            key = (round(x / kxy), round(y / kxy), round(yaw / kyaw) % nyaw_, gear)
            if best_g.get(key, np.inf) <= g - 1e-9:
                continue
            fx, fy = x + fo * math.cos(yaw), y + fo * math.sin(yaw)
            if nid > 0 and rm.at(rm.geo, fx, fy) <= 0.12:
                goal_id = nid
                break
            expanded += 1
            if expanded % 500 == 0 and time.perf_counter() - t0 > timeout:
                break
            c, s = math.cos(yaw), math.sin(yaw)
            cl = rm.clear(x + c * self.OX - s * self.OY, y + s * self.OX + c * self.OY).min(axis=1)
            ok = cl >= margin
            if not ok.any():
                continue
            cost = base_cost * (1.0 + np.maximum(0.0, p.race_clear_pref - cl) / p.race_clear_pref)
            if gear != 0:
                cost = cost + p.race_gear_time * (self.PG != gear)
            if nid > 0 and nodes[nid][5] >= 0:
                cost = cost + 0.03 * np.abs(self.PD - self.PD[nodes[nid][5]]) / max(veh.max_steer, 1e-3)
            NX, NY, NYAW = x + c * self.EX - s * self.EY, y + s * self.EX + c * self.EY, yaw + self.ETH
            GEO = rm.at(rm.geo, NX + fo * np.cos(NYAW), NY + fo * np.sin(NYAW))
            for m in np.nonzero(ok)[0]:
                gm_ = float(GEO[m])
                if not math.isfinite(gm_):
                    gm_ = rm.geo_near(NX[m] + fo * math.cos(NYAW[m]), NY[m] + fo * math.sin(NYAW[m]), 0.08)
                    if not math.isfinite(gm_):
                        continue
                ng = g + float(cost[m])
                nx, ny, nyaw, pg = float(NX[m]), float(NY[m]), float(NYAW[m]), int(self.PG[m])
                k2 = (round(nx / kxy), round(ny / kxy), round(nyaw / kyaw) % nyaw_, pg)
                if best_g.get(k2, np.inf) <= ng:
                    continue
                best_g[k2] = ng
                nodes.append((nx, ny, nyaw, pg, nid, int(m)))
                heapq.heappush(openq, (ng + w_h * gm_ / p.race_v_max, ng, len(nodes) - 1))
        self.last_stats = {'noeuds': expanded, 'calcul_s': round(time.perf_counter() - t0, 2),
                           'tour_carte_m': round(rm.lap_len, 2), 'cases_tour1': rm.n_visited}
        if goal_id is None:
            self.last_stats['erreur'] = 'pas de tour trouvé'
            return None
        # chemin brut : poses denses, découpées en tronçons de même sens
        chain = []
        nid = goal_id
        while nid > 0:
            chain.append(nid)
            nid = nodes[nid][4]
        chain.reverse()
        segs, cur, cur_gear = [], [(pose[0], pose[1], pose[2])], None
        for nid in chain:
            x0, y0, yaw0 = nodes[nodes[nid][4]][:3]
            pg, d, L, k, dx, dy, th = self.prims[nodes[nid][5]]
            if cur_gear is not None and pg != cur_gear:
                segs.append((cur_gear, cur))
                cur = [cur[-1]]
            cur_gear = pg
            c, s = math.cos(yaw0), math.sin(yaw0)
            cur += [(x0 + c * a - s * b, y0 + s * a + c * b, yaw0 + t) for a, b, t in zip(dx, dy, th)]
        segs.append((cur_gear, cur))
        out = []
        for gear, pts in segs:
            arr = np.array(pts)
            xy = arr[:, :2]
            if gear > 0 and len(pts) >= 6:
                xy = self._smooth(rm, xy, arr[:, 2])
                if self.p.race_mincurv:
                    xy = self._mincurv(rm, xy)
            out.append(self._finish_segment(rm, gear, xy, arr[:, 2]))
        self._speed_profile(out, rm)
        self.last_stats.update(changements_de_sens=len(out) - 1, longueur_m=round(sum(s.s[-1] for s in out), 2),
                               temps_prevu_s=round(self.predicted_time(out), 1),
                               calcul_s=round(time.perf_counter() - t0, 2))
        self.rm = rm
        return out

    # ------------------------------------------------------------------ lissage et vitesses
    @staticmethod
    def _resample(xy, step=0.03):
        d = np.r_[0.0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
        n = max(2, int(round(d[-1] / step)) + 1)
        t = np.linspace(0.0, d[-1], n)
        return np.column_stack((np.interp(t, d, xy[:, 0]), np.interp(t, d, xy[:, 1])))

    def _geom(self, xy, gear=1):
        """Cap (direction de la voiture) et courbure signée le long des points."""
        d = np.gradient(xy, axis=0)
        yaw = np.arctan2(d[:, 1], d[:, 0])
        if gear < 0:
            yaw = yaw + math.pi
        dd = np.gradient(d, axis=0)
        sp = np.hypot(d[:, 0], d[:, 1]) + 1e-9
        k = (d[:, 0] * dd[:, 1] - d[:, 1] * dd[:, 0]) / sp ** 3
        return yaw, k * gear  # en marche arrière, la courbure vue par la voiture change de signe

    def _ok(self, rm, xy, yaw, kappa, margin):
        cs, sn = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
        cl = rm.clear(xy[:, :1] + cs * self.fx - sn * self.fy, xy[:, 1:] + sn * self.fx + cs * self.fy).min(axis=1)
        kin = (kappa <= 1.02 * self.kmax_l) & (kappa >= -1.02 * self.kmax_r)
        return (cl >= margin) & kin, cl

    def _smooth(self, rm, xy, yaw0, iters=250):
        """Trajectoire de course : on tend le chemin (coupe des virages) tant que la carrosserie reste
        à race_margin des murs et que le braquage reste possible ; extrémités figées (arrêts)."""
        margin = RaceMap.EPS
        P = self._resample(xy)
        if P.shape[0] < 6:
            return xy
        orig = P.copy()

        def valid(P):  # points déjà douteux (chemin brut au ras des murs) : on ne les exige pas
            yaw, k = self._geom(P)
            ok, _ = self._ok(rm, P, yaw, k, margin)
            ok[:2] = ok[-2:] = True
            return ok

        def step(P, Q, ok0):
            """Accepte le déplacement Q là où il reste sûr. Autour d'un point devenu douteux, on garde P
            (et on revérifie : mélanger P et Q change la courbure des voisins)."""
            take = np.ones(P.shape[0], bool)
            take[:2] = take[-2:] = False
            for _ in range(6):
                R = np.where(take[:, None], Q, P)
                bad = ~valid(R) & ok0
                if not bad.any():
                    return R
                near = np.convolve(bad, np.ones(5), 'same') > 0
                if not (take & near).any():
                    return P
                take &= ~near
            return P

        ok0 = valid(P)
        for it in range(iters):  # 1) tension : coupe les virages
            Q = P.copy()
            Q[2:-2] += 0.3 * (P[1:-3] + P[3:-1] - 2 * P[2:-2])
            P = step(P, Q, ok0)
            if it % 40 == 39:
                P = self._resample(P)
                ok0 = valid(P)
        for it in range(self.p.race_curv_iters):  # 2) courbure continue : pas de cassure de braquage
            Q = P.copy()
            Q[2:-2] -= 0.08 * (P[:-4] - 4 * P[1:-3] + 6 * P[2:-2] - 4 * P[3:-1] + P[4:])
            P = step(P, Q, ok0)
        if (ok0 & ~valid(P)).any():  # sécurité : chemin d'origine si un point est devenu douteux
            return orig
        return P

    def _mincurv(self, rm, ref):
        """Trajectoire à courbure minimale (méthode du dossier navigation/au516_nav_integre, d'après
        Heilmeier et al. 2020) : chaque point glisse le long de sa normale dans l'espace où la carrosserie
        reste à race_margin des murs ; on minimise |D²p|² + mu·ds²·|Dp|² (virages ouverts + chemin court),
        gradient projeté accéléré (FISTA). Extrémités fixes (arrêts, changements de sens). Plusieurs mu,
        on garde le plus rapide ; si aucun n'est sûr, on garde ref."""
        p, eps = self.p, RaceMap.EPS
        P = self._resample(ref, p.race_opt_spacing)
        N = P.shape[0]
        if N < 8:
            return ref
        yaw, k = self._geom(P)
        nrm = np.column_stack((-np.sin(yaw), np.cos(yaw)))
        A = np.arange(-p.race_opt_max_shift, p.race_opt_max_shift + 1e-9, 0.01)
        cs, sn = np.cos(yaw), np.sin(yaw)
        ok = np.empty((N, A.size), bool)
        for j, a in enumerate(A):  # carrosserie décalée de a le long de la normale, même cap
            qx, qy = P[:, 0] + a * nrm[:, 0], P[:, 1] + a * nrm[:, 1]
            cl = rm.clear(qx[:, None] + cs[:, None] * self.fx - sn[:, None] * self.fy,
                          qy[:, None] + sn[:, None] * self.fx + cs[:, None] * self.fy).min(axis=1)
            ok[:, j] = cl >= eps
        lo, hi = np.zeros(N), np.zeros(N)
        j0 = int(np.argmin(np.abs(A)))
        for i in range(N):
            if not ok[i, j0]:
                continue
            a, b = j0, j0
            while a > 0 and ok[i, a - 1]:
                a -= 1
            while b < A.size - 1 and ok[i, b + 1]:
                b += 1
            lo[i], hi[i] = A[a], A[b]
        lo[:3] = hi[:3] = lo[-3:] = hi[-3:] = 0.0  # extrémités : arrêt / rebroussement prévus là
        lo, hi = 0.8 * lo, 0.8 * hi  # le cap change en se décalant : on garde de la marge

        def d2(X):
            out = np.zeros_like(X)
            out[1:-1] = X[:-2] - 2 * X[1:-1] + X[2:]
            return out

        def d2t(Y):  # transposée de d2
            out = np.zeros_like(Y)
            out[:-2] += Y[1:-1]
            out[1:-1] -= 2 * Y[1:-1]
            out[2:] += Y[1:-1]
            return out

        ds = p.race_opt_spacing
        best = (self._lap_estimate(P), P)
        for mu in p.race_opt_mus:
            w = mu * ds * ds
            step = 1.0 / (16.0 + 4.0 * w)
            a = np.zeros(N)
            y, t = a.copy(), 1.0
            for _ in range(p.race_opt_iters):
                X = P + y[:, None] * nrm
                g = 2.0 * d2t(d2(X)) - 2.0 * w * d2(X)
                an = np.clip(y - step * (g * nrm).sum(axis=1), lo, hi)
                tn = 0.5 * (1.0 + math.sqrt(1.0 + 4.0 * t * t))
                y = an + ((t - 1.0) / tn) * (an - a)
                a, t = an, tn
            X = self._resample(P + a[:, None] * nrm, 0.03)
            yx, kx = self._geom(X)
            okx, _ = self._ok(rm, X, yx, kx, eps)
            if not okx[2:-2].all():
                continue
            te = self._lap_estimate(X)
            if te < best[0]:
                best = (te, X)
        return best[1]

    def _lap_estimate(self, xy):
        """Temps de parcours approché (courbure seule), pour choisir le compromis mu."""
        _, k = self._geom(xy)
        v = np.minimum(self.p.race_v_max, np.sqrt(self.p.race_a_lat / np.maximum(np.abs(k), 1e-3)))
        d = np.hypot(*np.diff(xy, axis=0).T)
        return float(np.sum(d / np.maximum(0.5 * (v[1:] + v[:-1]), 0.05)))

    def _finish_segment(self, rm, gear, xy, yaw_raw):
        if xy.shape[0] != yaw_raw.shape[0] or gear < 0:
            xy = self._resample(xy, 0.02)
        else:
            xy = self._resample(xy, 0.02)
        yaw, k = self._geom(xy, gear)
        s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
        return Segment(gear, xy, yaw, s, k, np.zeros(xy.shape[0]))

    def _speed_profile(self, segs, rm):
        p = self.p
        for i, sg in enumerate(segs):
            if sg.gear < 0:
                sg.v[:] = p.race_v_rev
                continue
            _, cl = self._ok(rm, sg.xy, sg.yaw, sg.kappa, 0.0)
            v = np.minimum(p.race_v_max, np.sqrt(p.race_a_lat / np.maximum(np.abs(sg.kappa), 1e-3)))
            tight = np.clip((cl - RaceMap.EPS) / p.race_clear_ramp, 0.0, 1.0)  # près du bord de l'espace sûr : plus lent
            v_cl = p.race_v_min + (p.race_v_max - p.race_v_min) * tight
            if p.race_clear_window > 0:  # minimum glissant : pas de dents de scie le long des murs
                n = max(1, int(round(p.race_clear_window / 0.02)))
                pad = np.r_[np.full(n, v_cl[0]), v_cl, np.full(n, v_cl[-1])]
                v_cl = np.array([pad[j:j + 2 * n + 1].min() for j in range(v_cl.size)])
            v = np.minimum(v, v_cl)
            if p.race_kdot_max > 0 and sg.kappa.size > 4:
                # le servo tourne à vitesse finie : |dκ/ds|·v ≤ race_kdot_max
                dk = np.abs(np.gradient(sg.kappa, np.maximum(sg.s, 0.0) + 1e-9 * np.arange(sg.s.size)))
                dk = np.convolve(dk, np.ones(5) / 5.0, mode='same')
                v = np.minimum(v, p.race_kdot_max / np.maximum(dk, 1e-6))
            v = np.maximum(v, p.race_v_min)
            v[0] = p.race_v_min
            if i < len(segs) - 1:
                v[-1] = 0.0  # arrêt avant de changer de sens
            ds = np.diff(sg.s)
            for j in range(1, v.size):
                v[j] = min(v[j], math.sqrt(v[j - 1] ** 2 + 2 * p.race_a_acc * ds[j - 1]))
            for j in range(v.size - 2, -1, -1):
                v[j] = min(v[j], math.sqrt(v[j + 1] ** 2 + 2 * p.race_a_dec * ds[j]))
            sg.v[:] = v

    def predicted_time(self, segs):
        t = 0.0
        for sg in segs:
            v = np.maximum(sg.v, 0.05)
            t += float(np.sum(np.diff(sg.s) / (0.5 * (v[1:] + v[:-1]))))
        return t + self.p.race_gear_time * (len(segs) - 1)


class _CtrlHandle:
    def __init__(self, nav):
        self.nav = nav

    def reset(self):
        self.nav.v_cmd = 0.0
        self.nav.local.ctrl.reset()


class LapNavigator:
    """Tour 1 en découverte (PlanNavigator), puis tour(s) rapide(s) sur trajectoire optimisée.

    Même interface que LocalNavigator : step(points, dt, pose, gridmap, speed_factor) -> NavOutput.
    async_plan=True (nœud ROS) : la trajectoire est calculée dans un fil à part, voiture arrêtée."""

    def __init__(self, vehicle, params, deadends=None, async_plan=False):
        self.veh, self.p = vehicle, params
        self.local = PlanNavigator(vehicle, params, deadends)
        self.planner = RacePlanner(vehicle, params)
        self.ctrl = _CtrlHandle(self)
        self.async_plan = async_plan
        self.phase = DISCOVER
        self.t = 0.0
        self.start = None  # pose de départ (ligne de départ)
        self.armed = False
        self.prev_s = None
        self.laps = 0  # lignes franchies
        self.lap_t = []  # instants de franchissement
        self.segs = None
        self.k = 0
        self.i = 0
        self.v_cmd = 0.0
        self.presteer_until = -1.0
        self.still_since = None
        self.blocked_since = None
        self.last_pose = None
        self.plan_thread = None
        self.plan_result = None
        self.events = []
        self.last_moved = 0.0
        self.stuck_t = 0.0
        self.trail = []
        self.since_line = 0.0
        self.race_travel = 0.0
        self.delta_out = 0.0
        self.srv_hist = deque([(-1e9, 0.0)])  # (instant, braquage envoyé)
        self.srv_T, self.srv_d = None, 0.0  # braquage réel estimé à l'instant srv_T
        self.seg_s0 = None
        self.plan_wall = 0.0
        self.plan_started = False
        self.plan_ready_t = None
        self.no_rejoin = (0, -1.0, -1.0)  # (tronçon, abscisse, instant) avant lesquels on ne rejoint pas
        self.map_frozen = None  # None : pas d'information (slam_toolbox) ; False/True : lidar_mapper
        self.trail_corrected = False  # trace du tour 1 remplacée par les poses corrigées (carte figée)
        self.lap_plan = None  # (tronçons, abscisses de début, plan_since) du dernier tour rapide calculé
        self.plan_since = 0.0  # since_line au lancement du calcul
        self.plan_version = 0  # +1 à chaque nouvelle trajectoire (publication /nav/race_plan)
        self.target = None  # point visé par la poursuite (affichage)

    # compatibilité avec le nœud ROS
    @property
    def cycles(self):
        return self.local.cycles

    @property
    def turn_side(self):
        return self.local.turn_side

    def _log(self, msg):
        self.events.append((round(self.t, 1), msg))

    # ------------------------------------------------------------------ carte figée (lidar_mapper)
    def set_map_state(self, frozen, trail=None, trail_expected=True):
        """Carte figée par lidar_mapper (fin du tour 1). Au moment où elle se fige, le repère map se
        décale (correction de boucle) : la trace du tour 1, enregistrée dans l'ancien repère, ne vaut
        plus. Elle est remplacée par les poses corrigées des keyframes (`trail`)."""
        # Le Bool et la trace arrivent par deux topics, dans un ordre quelconque : la carte n'est
        # « prête » qu'une fois la trace corrigée reçue (sinon calcul sur l'ancienne trace, décalée).
        if frozen and trail and not self.trail_corrected:
            self.trail = [tuple(p) for p in trail]
            self.trail_corrected = True
            self._log('carte figée : trace du tour 1 remplacée (%d poses corrigées)' % len(self.trail))
        self.map_frozen = bool(frozen) and (self.trail_corrected or not trail_expected)

    def _map_ready(self):
        return not self.p.race_wait_frozen or self.map_frozen is not False

    # ------------------------------------------------------------------ affichage
    def plan_msg(self):
        """Trajectoire du tour rapide, pour /nav/race_plan (JSON)."""
        if not self.segs:
            return None
        segs = []
        for sg in self.segs:
            idx = np.unique(np.r_[np.arange(0, sg.s.size, 2), sg.s.size - 1])  # points tous les ~4 cm
            segs.append({'gear': int(sg.gear), 'x': [round(float(v), 3) for v in sg.xy[idx, 0]],
                         'y': [round(float(v), 3) for v in sg.xy[idx, 1]],
                         'v': [round(float(v), 2) for v in sg.v[idx]]})
        x0, y0, yaw0 = self.start
        nx, ny = -math.sin(yaw0), math.cos(yaw0)
        line = [[round(x0 + 0.5 * nx, 3), round(y0 + 0.5 * ny, 3)], [round(x0 - 0.5 * nx, 3), round(y0 - 0.5 * ny, 3)]]
        stats = {k: v for k, v in self.planner.last_stats.items() if isinstance(v, (int, float, str))}
        return {'version': self.plan_version, 'frame': 'map', 'segments': segs,
                'start': {'x': round(x0, 3), 'y': round(y0, 3), 'yaw': round(yaw0, 4)}, 'line': line, 'stats': stats}

    def status_msg(self):
        """État de l'épreuve, pour /nav/race_status (JSON)."""
        times = [round(b - a, 1) for a, b in zip([0.0] + self.lap_t[:-1], self.lap_t)]
        return {'phase': self.phase, 'laps': self.laps, 'lap_times': times, 'map_frozen': self.map_frozen,
                'target': None if self.phase != RACE or self.target is None else [round(v, 3) for v in self.target]}

    # ------------------------------------------------------------------ ligne de départ
    def _crossed(self, pose):
        x0, y0, yaw0 = self.start
        hx, hy = math.cos(yaw0), math.sin(yaw0)
        fx = pose[0] + 0.2 * math.cos(pose[2]) - x0
        fy = pose[1] + 0.2 * math.sin(pose[2]) - y0
        s, lat = fx * hx + fy * hy, abs(-fx * hy + fy * hx)
        if math.hypot(fx, fy) > 1.0:
            self.armed = True
        hit = (self.armed and self.prev_s is not None and self.prev_s < 0.0 <= s and lat < 0.5
               and math.cos(pose[2] - yaw0) > 0.3)
        self.prev_s = s
        if hit:
            self.armed = False
        return hit

    # ------------------------------------------------------------------ boucle
    def step(self, points, dt, pose=None, gridmap=None, speed_factor=1.0):
        out = self._step(points, dt, pose, gridmap, speed_factor)
        if abs(out.v) > 1e-3:  # braquage envoyé (pico_bridge garde le précédent à l'arrêt)
            d = math.atan(out.omega * self.veh.wheelbase / out.v)
            if d != self.srv_hist[-1][1]:
                self.srv_hist.append((self.t, d))
        return out

    def _servo_advance(self, d, T, T1, h=0.01):
        """Braquage réel de T à T1 : consigne vue avec race_servo_delay de retard, puis 1er ordre limité
        en vitesse. Renvoie la liste des braquages à chaque sous-pas h."""
        p, out = self.p, []
        hist = self.srv_hist
        while T < T1 - 1e-9:
            hh = min(h, T1 - T)
            Tc = T + hh - p.race_servo_delay
            tgt = hist[0][1]
            for tk, dk in hist:
                if tk <= Tc:
                    tgt = dk
                else:
                    break
            e = tgt - d
            if p.race_servo_tau > 0:
                e *= min(1.0, hh / p.race_servo_tau)
            d += clamp(e, -p.race_servo_rate * hh, p.race_servo_rate * hh)
            T += hh
            out.append((hh, d))
        return d, out

    def _predict_servo(self, pose, v):
        """Pose et braquage réel à l'instant où la consigne calculée maintenant agira (pose datée de
        race_latency, + retard du servo), d'après les consignes déjà envoyées."""
        p = self.p
        T0 = self.t - p.race_latency
        if self.srv_T is None or self.srv_T > T0:
            self.srv_T, self.srv_d = T0, self.srv_hist[-1][1]
        self.srv_d, _ = self._servo_advance(self.srv_d, self.srv_T, T0)
        self.srv_T = T0
        while len(self.srv_hist) > 1 and self.srv_hist[1][0] <= T0 - p.race_servo_delay - 0.05:
            self.srv_hist.popleft()
        d_end, steps = self._servo_advance(self.srv_d, T0, T0 + p.race_latency + p.race_servo_delay)
        x, y, yaw, ds = pose[0], pose[1], pose[2], 0.0
        for hh, d in steps:
            st = v * hh
            k = math.tan(d) / self.veh.wheelbase
            x += st * math.cos(yaw + 0.5 * k * st)
            y += st * math.sin(yaw + 0.5 * k * st)
            yaw += k * st
            ds += st
        return x, y, yaw, ds, d_end

    def _step(self, points, dt, pose=None, gridmap=None, speed_factor=1.0):
        self.t += dt
        in_map = pose is not None and gridmap is not None
        if not self.p.race_enable or not in_map:
            if self.phase in (RACE, PLANNING):
                self._go_fallback('pas de pose carte')
            return self.local.step(points, dt, pose, gridmap, speed_factor)
        if self.start is None:
            self.start = tuple(pose)
        moved = 0.0 if self.last_pose is None else math.hypot(pose[0] - self.last_pose[0], pose[1] - self.last_pose[1])
        self.last_moved = moved
        self.last_pose = pose
        if self.phase != RACE:  # surface balayée : poses tous les 1,5 cm / 3°
            tl = self.trail[-1] if self.trail else None
            if tl is None or math.hypot(pose[0] - tl[0], pose[1] - tl[1]) > 0.015 or abs(_wrap(pose[2] - tl[2])) > 0.05:
                self.trail.append(tuple(pose))
        if self.phase != FINISHED and self._crossed(pose):
            self.laps += 1
            self.lap_t.append(round(self.t, 1))
            self._log('ligne franchie (tour %d)' % self.laps)
            if self.laps > self.p.race_laps:
                self.phase = FINISHED
            elif self.lap_plan is not None and self.p.race_reuse_plan:
                # même piste, même carte : la trajectoire du tour rapide précédent resservira (le calcul
                # prend 13 à 18 s sur le Pi, roulées à 0,2 m/s). Son origine est race_plan_after m
                # après la ligne : on la rejoint dès qu'on passe dessus.
                segs, s0, plan_since = self.lap_plan
                self.segs, self.seg_s0, self.k, self.i = list(segs), s0, 0, 0
                self.race_travel = -plan_since
                self.no_rejoin = (0, -1.0, -1.0)
                self.phase = FALLBACK
                self._log('tour %d : trajectoire précédente réutilisée' % (self.laps + 1))
            else:
                self.phase, self.still_since, self.plan_result = PLANNING, None, None
                self.since_line = 0.0
        if self.phase == FINISHED:
            return self._stop('FINISHED', {'laps': self.laps})
        if self.phase == PLANNING:
            # on continue au navigateur local pendant le calcul (lancé après race_plan_after m :
            # la zone devant la voiture a déjà été balayée au tour 1), puis on rejoint la trajectoire
            self.since_line += moved
            if self.since_line >= self.p.race_plan_after and (self.plan_started or self._map_ready()):
                self._planning_bg(points, pose, gridmap)
            if self.phase == PLANNING:
                out = self.local.step(points, dt, pose, gridmap, speed_factor)
                out.info['phase'] = self.phase
                return out
        if self.phase == RACE:
            self.local._mark_visited(pose)
            out = self._race(points, dt, pose)
            if out is not None:
                return out
        if self.phase in (FALLBACK, RACE) and self.segs:
            self.race_travel += moved
        if self.phase == FALLBACK:
            self._try_rejoin(pose)
            if self.phase == RACE:
                out = self._race(points, dt, pose)
                if out is not None:
                    return out
        out = self.local.step(points, dt, pose, gridmap, speed_factor)
        out.info['phase'] = self.phase
        return out

    def _stop(self, state, info):
        self.v_cmd = 0.0
        info['phase'] = self.phase
        return NavOutput(0.0, 0.0, 0.0, state, [], None, False, info)

    def _planning_bg(self, points, pose, gridmap):
        if self.plan_result is None and self.plan_thread is None and not self.plan_started:
            self.plan_started = True
            self.plan_since = self.since_line
            args = (gridmap, tuple(pose), list(self.trail), np.array(points, dtype=float))
            if self.async_plan:
                self.plan_thread = threading.Thread(target=self._plan_job, args=args, daemon=True)
                self.plan_thread.start()
            else:
                self._plan_job(*args)
                # durée simulée déterministe (indépendante de la charge du PC)
                n = self.planner.last_stats.get('noeuds', 0)
                self.plan_ready_t = self.t + self.p.race_sim_base_s + n * self.p.race_sim_node_s
        if self.plan_result is None or (self.plan_ready_t is not None and self.t < self.plan_ready_t):
            return
        segs, self.plan_result, self.plan_thread, self.plan_ready_t = self.plan_result, None, None, None
        self.plan_started = False
        if segs is False:
            self._go_fallback('trajectoire introuvable : %s' % self.planner.last_stats)
            return
        self.segs, self.k, self.i = segs, 0, 0
        self.seg_s0 = np.concatenate([[0.0], np.cumsum([sg.s[-1] for sg in segs])])[:-1]
        self.race_travel = self.since_line - self.plan_since  # trajet depuis la pose de calcul
        self.lap_plan = (list(segs), self.seg_s0, self.plan_since)  # pour les tours rapides suivants
        self.plan_version += 1
        self.no_rejoin = (0, -1.0, -1.0)
        self.phase = FALLBACK  # le navigateur local roule ; _try_rejoin bascule sur la trajectoire
        self._log('trajectoire : %s' % self.planner.last_stats)

    def _plan_job(self, gridmap, pose, trail=None, scan=None):
        t0 = time.perf_counter()
        try:
            segs = self.planner.plan(gridmap, pose, trail=trail, scan=scan)
        except Exception as e:  # pragma: no cover - sécurité : on retombe sur le navigateur local
            self.planner.last_stats = {'erreur': repr(e)}
            segs = None
        self.plan_wall = time.perf_counter() - t0
        self.plan_result = segs if segs else False

    def frame_changed(self):
        """Repère de pose changé : la carte et la trajectoire du tour rapide ne valent plus."""
        self.local.frame_changed()
        if self.phase in (RACE, PLANNING, FALLBACK):
            self._log('repère de pose changé : navigateur local seul')
            self.segs, self.phase = None, DISCOVER
        self.trail = []
        self.last_pose = None

    def _go_fallback(self, why):
        self._log('navigateur local : ' + why)
        if self.segs and self.phase == RACE:  # on ne rejoindra la trajectoire qu'au-delà de ce point
            sg = self.segs[self.k]
            self.no_rejoin = (self.k, float(sg.s[min(self.i, sg.s.size - 1)]) + 0.30, self.t + 1.5)
        self.phase = FALLBACK if self.segs else DISCOVER
        old = self.local
        self.local = PlanNavigator(self.veh, self.p, old.deadends)
        self.local.visited = old.visited  # cases parcourues : reculs permis dans l'angle mort arrière
        self.v_cmd = 0.0

    def _try_rejoin(self, pose):
        """Reprendre la trajectoire au point d'un tronçon avant le plus proche de la voiture, à
        6 cm / 20° près, sans sauter plus d'1 m au-delà de l'avancement réel (la boucle est fermée :
        la fin du tour repasse près du début)."""
        if not self.segs:
            return
        nk, ns, nt = self.no_rejoin
        if self.t < nt:
            return
        reach = self.race_travel + 1.0
        best = None
        for k in range(self.k, len(self.segs)):
            sg = self.segs[k]
            if self.seg_s0[k] > reach:
                break
            if sg.gear < 0 or sg.s[-1] < 0.15:
                continue
            ok = (self.seg_s0[k] + sg.s <= reach) & (sg.s[-1] - sg.s > 0.12)
            if k == nk:
                ok &= sg.s >= ns
            if not ok.any():
                continue
            d = np.hypot(sg.xy[:, 0] - pose[0], sg.xy[:, 1] - pose[1])
            yerr = np.abs(np.angle(np.exp(1j * (sg.yaw - pose[2]))))
            score = np.where(ok & (d < self.p.race_rejoin_lat) & (yerr < math.radians(self.p.race_rejoin_head)), d + 0.1 * yerr, np.inf)
            i = int(np.argmin(score))
            if math.isfinite(score[i]) and (best is None or score[i] < best[0]):
                best = (float(score[i]), k, i)
        if best is not None:
            _, k, i = best
            self.k, self.i, self.phase = k, i, RACE
            self.v_cmd = abs(self.local.v)
            self._log('trajectoire rejointe (tronçon %d)' % k)

    def _race(self, points, dt, pose):
        p, veh = self.p, self.veh
        sg = self.segs[self.k]
        lo, hi = max(0, self.i - 5), min(sg.xy.shape[0], self.i + 40)
        d = np.hypot(sg.xy[lo:hi, 0] - pose[0], sg.xy[lo:hi, 1] - pose[1])
        self.i = lo + int(np.argmin(d))
        lat = float(d.min())
        herr = abs(_wrap(sg.yaw[self.i] - pose[2]))
        hmax = math.radians(max(50, p.race_max_head_err) if sg.s[-1] < 0.20 else p.race_max_head_err)  # manœuvre courte en boucle ouverte : cap plus libre
        if lat > p.race_max_lat_err or herr > hmax:
            self._go_fallback('écart %.2f m / %.0f°' % (lat, math.degrees(herr)))
            return None
        remaining = sg.s[-1] - sg.s[self.i]
        v_now = abs(self.v_cmd)
        stop = 0.015 + v_now * 0.12
        if remaining <= stop:
            if self.k == len(self.segs) - 1:
                self.phase = FALLBACK  # fin de trajectoire : le navigateur local finit jusqu'à la ligne
                self.segs = None
                return None
            self.k, self.i = self.k + 1, 0
            sg = self.segs[self.k]
            self.presteer_until = self.t + p.plan_presteer
            self.v_cmd = 0.0
        if sg.s[-1] < 0.20:  # tronçon court (manœuvre) : braquage prévu, en boucle ouverte
            delta = clamp(math.atan(veh.wheelbase * float(np.median(sg.kappa))), -veh.steer_limit(-1), veh.steer_limit(1))
            alpha = 0.0
            return self._drive(points, dt, pose, sg, delta, alpha, lat, remaining)
        # poursuite de point (référence : essieu arrière), depuis la pose PRÉDITE à +race_latency s
        # (retard scan -> pose -> commande -> servo)
        v_meas = self.last_moved / max(dt, 1e-3)
        if p.race_servo_model:
            px_, py_, yaw_p, ds_, _ = self._predict_servo(pose, sg.gear * min(v_meas, 0.8))
        else:
            tau = p.race_latency
            k_now = math.tan(self.delta_out) / veh.wheelbase
            ds_ = sg.gear * min(v_meas, 0.8) * tau
            yaw_p = pose[2] + k_now * ds_
            px_ = pose[0] + ds_ * math.cos(0.5 * (pose[2] + yaw_p))
            py_ = pose[1] + ds_ * math.sin(0.5 * (pose[2] + yaw_p))
        ld = clamp(p.race_ld_base + p.race_ld_gain * v_now, p.race_ld_base, p.race_ld_max)
        j = int(np.searchsorted(sg.s, sg.s[self.i] + abs(ds_) + ld))
        j = min(j, sg.xy.shape[0] - 1)
        self.target = (float(sg.xy[j, 0]), float(sg.xy[j, 1]))
        c, s = math.cos(yaw_p), math.sin(yaw_p)
        tx, ty = sg.xy[j, 0] - px_, sg.xy[j, 1] - py_
        rx, ry = c * tx + s * ty, -s * tx + c * ty
        dist = max(math.hypot(rx, ry), 0.05)
        if sg.gear > 0:
            alpha = math.atan2(ry, rx)
            delta = math.atan(2 * veh.wheelbase * math.sin(alpha) / dist)
        else:
            alpha = math.atan2(-ry, -rx)
            delta = math.atan(-2 * veh.wheelbase * math.sin(alpha) / dist)
        delta = clamp(delta, -veh.steer_limit(-1), veh.steer_limit(1))
        if p.race_steer_tau > 0:  # filtre du 1er ordre : le bruit de pose ne fait plus battre le servo
            delta = self.delta_out + dt / (p.race_steer_tau + dt) * (delta - self.delta_out)
        return self._drive(points, dt, pose, sg, delta, alpha, lat, remaining)

    def _path_free(self, points, pose, sg, horizon):
        """Distance (m) qu'on peut parcourir sur la trajectoire prévue sans que la carrosserie touche
        un point du scan (marge 1 cm)."""
        if points.shape[0] == 0:
            return horizon
        veh = self.veh
        c, s = math.cos(pose[2]), math.sin(pose[2])
        wx = pose[0] + c * points[:, 0] - s * points[:, 1]
        wy = pose[1] + s * points[:, 0] + c * points[:, 1]
        s0 = sg.s[self.i]
        idx = np.searchsorted(sg.s, s0 + np.arange(0.03, horizon + 1e-9, 0.03))
        idx = idx[idx < sg.s.size]
        m = 0.006
        for j in idx:
            cj, sj = math.cos(sg.yaw[j]), math.sin(sg.yaw[j])
            dx, dy = wx - sg.xy[j, 0], wy - sg.xy[j, 1]
            u, v = cj * dx + sj * dy, -sj * dx + cj * dy
            hit = (u > -veh.rear_overhang - m) & (u < veh.front_overhang + m) & (np.abs(v) < veh.width / 2 + m)
            if hit.any():
                return float(sg.s[j] - s0 - 0.03)
        return horizon

    def _drive(self, points, dt, pose, sg, delta, alpha, lat, remaining):
        self.delta_out = delta
        p, veh = self.p, self.veh
        v_now = abs(self.v_cmd)
        info = {'phase': RACE, 'seg': float(self.k), 'lat_err': lat, 'remaining': float(remaining)}
        if self.t < self.presteer_until:
            self.v_cmd = 0.0
            v = STEER_ONLY_V * sg.gear
            return NavOutput(v, v * math.tan(delta) / veh.wheelbase, 0.0, 'PRESTEER', [], None, False, info)
        # vitesse : profil, anticipé de 0,2 s (retards), avec rampe
        ja = int(np.searchsorted(sg.s, sg.s[self.i] + 0.2 * v_now))
        v_t = float(sg.v[min(ja, sg.v.size - 1)])
        if sg.gear > 0:
            v_t = max(v_t, p.race_v_min) if remaining > 0.05 else p.race_v_min
        else:
            v_t = p.race_v_rev
        # sécurité sur le scan : la carrosserie, posée sur la trajectoire PRÉVUE jusqu'à la distance de
        # freinage, ne doit toucher aucun point du scan
        need = v_t ** 2 / (2 * p.race_a_dec) + 0.15 * v_t + 0.03
        free_p = self._path_free(points, pose, sg, need + 0.05)
        # et la carrosserie RÉELLE sur l'arc réellement commandé (si la voiture a dérivé de la trajectoire)
        k_cmd = math.tan(delta) / veh.wheelbase
        free_a = arc_free(points, veh, k_cmd, need + 0.02, 0.006, reverse=sg.gear < 0, ds=0.02)
        on_path = lat < p.race_arc_check_lat and abs(_wrap(sg.yaw[self.i] - pose[2])) < math.radians(15)
        # sur la trajectoire, l'arc du braquage commandé (à fond juste après une manœuvre, le temps que la
        # voiture s'aligne) frôle à tort les murs du virage : seule la trajectoire prévue compte
        free = free_p if on_path else min(free_p, free_a)
        if free < need:
            v_t = min(v_t, math.sqrt(max(0.0, 2 * p.race_a_dec * (free - 0.03))))
            if v_t < 0.06 and remaining < 0.15 and self.k < len(self.segs) - 1:
                # mur juste avant le rebroussement prévu : on considère le tronçon comme terminé
                self.k, self.i, self.v_cmd = self.k + 1, 0, 0.0
                self.presteer_until = self.t + p.plan_presteer
                return NavOutput(0.0, 0.0, 0.0, 'PRESTEER', [], None, False, info)
            if v_t < 0.06:
                self.blocked_since = self.blocked_since or self.t
                if self.t - self.blocked_since > 0.6:
                    self.blocked_since = None
                    self._go_fallback('obstacle imprévu sur le scan (trajectoire %.2f, arc %.2f, besoin %.2f, écart %.3f, reste %.2f, tronçon %d %+d)'
                                      % (free_p, free_a, need, lat, remaining, self.k, sg.gear))
                    return None
                v_t = 0.0
        else:
            self.blocked_since = None
        if abs(self.v_cmd) > 0.08 and self.last_moved < 0.002:
            self.stuck_t += dt
            if self.stuck_t > 1.0:
                self.stuck_t = 0.0
                self._go_fallback('voiture bloquée')
                return None
        else:
            self.stuck_t = 0.0
        v_prev = abs(self.v_cmd)
        v_new = v_prev + clamp(v_t - v_prev, -p.race_a_dec * dt * 2, p.race_a_acc * dt * 2)
        self.v_cmd = sg.gear * v_new
        info['v_target'] = v_t
        return NavOutput(self.v_cmd, self.v_cmd * math.tan(delta) / veh.wheelbase, alpha,
                         'RACE' if sg.gear > 0 else 'RACE_REV', [], None, False, info)
