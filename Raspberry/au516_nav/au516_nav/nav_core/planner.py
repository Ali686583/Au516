"""Planificateur de manœuvres à court horizon pour piste étroite (sans dépendance ROS).

La piste (36 à 45 cm) est plus serrée que le rayon de braquage (0,51 m à gauche, 0,66 m à droite) :
certains virages ne se prennent qu'en plusieurs fois. Au lieu d'un enchaînement figé de phases
(avancer braqué / reculer contre-braqué), on cherche à chaque scan la meilleure SUITE de mouvements
élémentaires (arcs en marche avant ou arrière) qui rapproche la voiture du but sans toucher les murs :
  - prendre large avant un virage, braquer tôt, ou manœuvrer en plusieurs fois sortent de la même
    recherche, décidés AVANT d'avoir le nez au mur ;
  - on n'exécute que le premier mouvement, puis on replanifie au scan suivant.

Collisions : le premier mouvement (celui qu'on exécute) est contrôlé exactement sur les points du
scan (geometry.arc_free) ; la suite l'est sur une grille locale de distance aux obstacles.
Arrière : le LiDAR ne voit pas derrière la voiture. Ce secteur est un obstacle, sauf les cases que
la carte SLAM connaît libres ou que la carrosserie a déjà couvertes.
"""

import math
from dataclasses import dataclass, field

import numpy as np

from .control import clamp
from .geometry import analyse_strips, arc_free, front_clearance, rear_clearance
from .navigator import VISITED_CELL, NavOutput

try:  # champ de distance exact et rapide si scipy est installé ; sinon repli numpy
    from scipy.ndimage import distance_transform_edt as _edt
except Exception:  # pragma: no cover
    _edt = None

DRIVE, REVERSE, PRESTEER, RECOVER = 'DRIVE', 'REVERSE', 'PRESTEER', 'RECOVER'
# Consigne de vitesse trop faible pour faire tourner les moteurs (pico_bridge l'arrondit à 0) mais
# non nulle : twist_to_ackermann en déduit quand même le braquage -> on braque à l'arrêt.
STEER_ONLY_V = 0.002


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class LocalField:
    """Distance au plus proche obstacle sur une grille locale (repère voiture, plafonnée à `cap`)."""

    def __init__(self, cell=0.02, xlim=(-0.9, 1.3), ylim=(-1.1, 1.1), cap=0.10):
        self.cell, self.cap = float(cell), float(cap)
        self.x0, self.y0 = xlim[0], ylim[0]
        self.nx = int(round((xlim[1] - xlim[0]) / cell))
        self.ny = int(round((ylim[1] - ylim[0]) / cell))
        r = int(math.ceil(cap / cell))
        offs = [
            (di, dj, math.hypot(di, dj) * cell)
            for di in range(-r, r + 1)
            for dj in range(-r, r + 1)
            if 0 < math.hypot(di, dj) * cell < cap
        ]
        self.offsets = sorted(offs, key=lambda o: -o[2])  # du plus loin au plus près
        self.gx = self.x0 + (np.arange(self.nx) + 0.5) * cell
        self.gy = self.y0 + (np.arange(self.ny) + 0.5) * cell
        self.occ = np.zeros((self.ny, self.nx), dtype=bool)
        self.pad = np.full((self.ny + 2, self.nx + 2), self.cap)  # bord = « loin de tout »

    def build(self, pts, blocked=None, use_edt=True):
        occ = np.zeros((self.ny, self.nx), dtype=bool)
        if pts.shape[0]:
            i = np.floor((pts[:, 0] - self.x0) / self.cell).astype(int)
            j = np.floor((pts[:, 1] - self.y0) / self.cell).astype(int)
            ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
            occ[j[ok], i[ok]] = True
        if blocked is not None:
            occ |= blocked
        self.occ = occ
        if not occ.any():
            self.pad[:] = self.cap
        elif _edt is not None and use_edt:
            self.pad[1:-1, 1:-1] = np.minimum(_edt(~occ) * self.cell, self.cap)
        else:  # repli : on « tamponne » chaque distance autour des cases occupées
            d = np.full(occ.shape, self.cap)
            ny, nx = occ.shape
            for di, dj, dd in self.offsets:
                src = occ[max(0, -dj):ny - max(0, dj), max(0, -di):nx - max(0, di)]
                dst = d[max(0, dj):ny - max(0, -dj), max(0, di):nx - max(0, -di)]
                dst[src] = dd
            d[occ] = 0.0
            self.pad[1:-1, 1:-1] = d

    def at(self, x, y):
        """Distance (m) à l'obstacle le plus proche aux points (x, y) ; `cap` hors de la grille."""
        i = np.clip(np.floor((x - self.x0) / self.cell).astype(int) + 1, 0, self.nx + 1)
        j = np.clip(np.floor((y - self.y0) / self.cell).astype(int) + 1, 0, self.ny + 1)
        return self.pad[j, i]


_SQ2 = math.sqrt(2.0)
_NEIGH = ((-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
          (-1, -1, _SQ2), (-1, 1, _SQ2), (1, -1, _SQ2), (1, 1, _SQ2))
FAR = 4.0  # m : « distance restante » d'un point d'où l'on ne sait pas rejoindre le but


class GuideField:
    """Champ de guidage : chemin restant jusqu'au but, à travers l'espace libre VU par le LiDAR.

    Le but est le point libre le plus éloigné (en longueur de chemin, pas à vol d'oiseau) que le
    scan montre : dans un couloir il est devant ; à l'approche d'un virage il passe dans le couloir
    suivant dès que celui-ci devient visible. La distance restante contourne les murs : elle dit au
    planificateur de quel côté tourner et récompense une manœuvre qui réaligne la voiture."""

    def __init__(self, fld, veh, factor=2, nbins=360):
        self.f, self.nb = factor, nbins
        self.cell = fld.cell * factor
        self.ny, self.nx = fld.ny // factor, fld.nx // factor
        self.x0, self.y0 = fld.x0, fld.y0
        self.lx, self.ly = veh.laser_x, veh.laser_y
        gx, gy = np.meshgrid(fld.gx, fld.gy)
        self.cell_r = np.hypot(gx - self.lx, gy - self.ly)
        ang = np.arctan2(gy - self.ly, gx - self.lx)
        self.cell_bin = np.floor((ang + math.pi) / (2 * math.pi) * nbins).astype(int) % nbins
        cx = self.x0 + (np.arange(self.nx) + 0.5) * self.cell
        cy = self.y0 + (np.arange(self.ny) + 0.5) * self.cell
        self.cx, self.cy = np.meshgrid(cx, cy)
        # cases recouvertes par la carrosserie : toujours libres, point de départ du chemin
        self.body = (
            (self.cx > -veh.rear_overhang) & (self.cx < veh.front_overhang)
            & (np.abs(self.cy) < veh.width / 2)
        )
        self.togo = np.full((self.ny, self.nx), FAR)
        self.goal = (veh.front_overhang + 0.3, 0.0)

    def _polar(self, pts):
        """Portée libre par secteur autour du LiDAR ; secteur sans retour = le plus court voisin."""
        rng = np.full(self.nb, np.inf)
        if pts.shape[0]:
            a = np.arctan2(pts[:, 1] - self.ly, pts[:, 0] - self.lx)
            b = np.floor((a + math.pi) / (2 * math.pi) * self.nb).astype(int) % self.nb
            np.minimum.at(rng, b, np.hypot(pts[:, 0] - self.lx, pts[:, 1] - self.ly))
        empty = ~np.isfinite(rng)
        if empty.all():
            return np.zeros(self.nb)
        if empty.any():
            valid = np.nonzero(~empty)[0]
            pos = np.searchsorted(valid, np.arange(self.nb))
            left, right = valid[(pos - 1) % valid.size], valid[pos % valid.size]
            rng = np.where(empty, np.minimum(rng[left], rng[right]), rng)
        return rng

    def _wave(self, free, d, n_iter, cost=1.0):
        """Propage la distance `d` (inf = inconnue) de proche en proche dans les cases `free`."""
        ny, nx = free.shape
        pad = np.pad(d, 1, constant_values=np.inf)
        blocked = ~free
        step = self.cell * cost
        for _ in range(n_iter):
            cur = pad[1:-1, 1:-1]
            best = cur.copy()
            for dj, di, c in _NEIGH:
                np.minimum(best, pad[1 + dj:ny + 1 + dj, 1 + di:nx + 1 + di] + c * step, out=best)
            best[blocked] = cur[blocked]
            if np.array_equal(best, cur):
                break
            pad[1:-1, 1:-1] = best
        return pad[1:-1, 1:-1].copy()

    def build(self, fld, pts, prev_goal, reach, r_clear):
        """Recalcule le but et la distance restante. prev_goal : but précédent (repère voiture)."""
        rng = self._polar(pts)
        seen = self.cell_r < rng[self.cell_bin] - 0.5 * fld.cell
        free = seen & (fld.pad[1:-1, 1:-1] >= r_clear)
        f = self.f
        free = free[: self.ny * f, : self.nx * f].reshape(self.ny, f, self.nx, f).any(axis=(1, 3))
        free |= self.body
        d = np.full(free.shape, np.inf)
        d[self.body] = 0.0
        d = self._wave(free, d, int(1.5 * reach / self.cell) + 6)
        score = np.where(np.isfinite(d), np.minimum(d, reach) + 0.1 * self.cx, -np.inf)
        if prev_goal is not None:
            score = score - 0.4 * np.hypot(self.cx - prev_goal[0], self.cy - prev_goal[1])
        gj, gi = np.unravel_index(int(np.argmax(score)), score.shape)
        self.goal = (float(self.cx[gj, gi]), float(self.cy[gj, gi]))
        self.goal_dist = float(d[gj, gi])
        t = np.full(free.shape, np.inf)
        t[gj, gi] = 0.0
        t = self._wave(free, t, int(2.5 * reach / self.cell) + 10)
        # hors de l'espace libre (près des murs) : valeur prolongée, 3 fois plus chère par mètre
        t = self._wave(np.ones_like(free), t, 8, cost=3.0)
        self.togo = np.where(np.isfinite(t), np.minimum(t, FAR), FAR)
        # direction à suivre en chaque case = descente du chemin restant (vecteur unitaire)
        gy, gx = np.gradient(self.togo)
        n = np.hypot(gx, gy)
        ok = n > 1e-6
        self.ux = np.where(ok, -gx / np.where(ok, n, 1.0), 0.0)
        self.uy = np.where(ok, -gy / np.where(ok, n, 1.0), 0.0)
        return self.goal

    def trace(self, x, y, length, step=0.03):
        """Points (n, 2) obtenus en descendant le chemin de guidage sur `length` m depuis (x, y)."""
        out = [(x, y)]
        for _ in range(int(length / step)):
            i = min(max(int((x - self.x0) / self.cell), 0), self.nx - 1)
            j = min(max(int((y - self.y0) / self.cell), 0), self.ny - 1)
            ux, uy = self.ux[j, i], self.uy[j, i]
            if not (ux or uy) or self.togo[j, i] <= self.cell:
                break
            x, y = x + step * ux, y + step * uy
            out.append((x, y))
        return np.array(out)

    def heading_error(self, x, y, yaw):
        """Angle (rad) entre le cap et la direction du chemin à la position (x, y) ; 0 si inconnue."""
        i = np.clip(np.floor((x - self.x0) / self.cell).astype(int), 0, self.nx - 1)
        j = np.clip(np.floor((y - self.y0) / self.cell).astype(int), 0, self.ny - 1)
        ux, uy = self.ux[j, i], self.uy[j, i]
        dot = np.cos(yaw) * ux + np.sin(yaw) * uy
        known = (ux != 0.0) | (uy != 0.0)
        return np.where(known, np.arccos(np.clip(dot, -1.0, 1.0)), 0.0)

    def at(self, x, y):
        """Chemin restant (m) jusqu'au but depuis (x, y), interpolé."""
        u = (x - self.x0) / self.cell - 0.5
        v = (y - self.y0) / self.cell - 0.5
        i0 = np.clip(np.floor(u).astype(int), 0, self.nx - 2)
        j0 = np.clip(np.floor(v).astype(int), 0, self.ny - 2)
        a, b = np.clip(u - i0, 0.0, 1.0), np.clip(v - j0, 0.0, 1.0)
        t = self.togo
        return (t[j0, i0] * (1 - a) * (1 - b) + t[j0, i0 + 1] * a * (1 - b)
                + t[j0 + 1, i0] * (1 - a) * b + t[j0 + 1, i0 + 1] * a * b)


def footprint_samples(veh, step=0.04, inner=None):
    """Points de contrôle de la carrosserie (contour serré + quelques points intérieurs)."""
    x0, x1, hw = -veh.rear_overhang, veh.front_overhang, veh.width / 2
    xs = np.linspace(x0, x1, int(round((x1 - x0) / step)) + 1)
    ys = np.linspace(-hw, hw, int(round(2 * hw / step)) + 1)[1:-1]
    parts = [
        np.column_stack((xs, np.full_like(xs, hw))),
        np.column_stack((xs, np.full_like(xs, -hw))),
        np.column_stack((np.full_like(ys, x0), ys)),
        np.column_stack((np.full_like(ys, x1), ys)),
    ]
    if inner:  # points intérieurs (inutiles avec un contrôle continu le long du mouvement)
        gx, gy = np.meshgrid(np.arange(x0 + inner, x1 - inner / 2, inner), np.arange(-hw + inner, hw - inner / 2, inner))
        parts.append(np.column_stack((gx.ravel(), gy.ravel())))
    return np.concatenate(parts)


@dataclass
class Plan:
    gear: int  # +1 marche avant, -1 marche arrière
    delta: float  # braquage du premier mouvement (rad)
    run_len: float  # m libres dans ce sens de marche avant l'arrêt prévu (ou l'horizon)
    hard_end: bool  # True : cette phase se termine par un arrêt (changement de sens ou cul-de-sac)
    clearance: float  # dégagement mini le long du premier mouvement (m)
    cost: float
    path: list = field(default_factory=list)  # [(x, y, yaw, gear)] repère voiture, pour l'affichage


class ManeuverPlanner:
    """Recherche en faisceau sur des arcs avant/arrière ; voir le docstring du module."""

    def __init__(self, veh, params):
        self.veh, self.p = veh, params
        p = params
        self.field = LocalField(
            p.plan_cell, cap=max(p.plan_clear_soft, p.plan_margin, p.plan_guide_clear) + 0.02
        )
        self.guide = GuideField(self.field, veh)
        self.lf = veh.front_overhang - 0.05  # point avant de référence (nez de la voiture)
        s = footprint_samples(veh)
        self.sample_slack = 0.006  # m : erreur maxi due à l'espacement des points du contour (à 3 cm)
        self.sx, self.sy = s[:, 0], s[:, 1]
        dl, dr = veh.steer_limit(1), veh.steer_limit(-1)
        self.d_fwd = np.array([-dr, -dr / 2, 0.0, dl / 2, dl])
        self.d_rev = np.array([-dr, 0.0, dl])
        self.d_max = max(dl, dr)
        # secteur arrière invisible au LiDAR (cases du champ, repère voiture)
        gx, gy = np.meshgrid(self.field.gx, self.field.gy)
        back = np.abs(np.arctan2(gy - veh.laser_y, -(gx - veh.laser_x)))
        self.blind = (
            (back < p.plan_blind_half)
            & (gx < -veh.rear_overhang)
            & (np.hypot(gx, gy) < p.plan_blind_radius)
        )
        self.blind_xy = np.column_stack((gx[self.blind], gy[self.blind]))

    # ------------------------------------------------------------------ obstacles
    def blind_blocked(self, pose, gridmap, visited, free_max=25):
        """Cases du secteur arrière qu'on NE PEUT PAS considérer comme libres.

        Renvoie (masque de la grille, points (n, 2) repère voiture). Sans carte ni pose : tout le
        secteur est bloqué (aucun recul au-delà du pare-chocs)."""
        mask = self.blind.copy()
        if pose is None or self.blind_xy.shape[0] == 0 or (gridmap is None and not visited):
            return mask, self.blind_xy
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        wx = x + c * self.blind_xy[:, 0] - s * self.blind_xy[:, 1]
        wy = y + s * self.blind_xy[:, 0] + c * self.blind_xy[:, 1]
        free = np.zeros(wx.shape, dtype=bool)
        if gridmap is not None:
            co, so = math.cos(-gridmap.oyaw), math.sin(-gridmap.oyaw)
            dx, dy = wx - gridmap.ox, wy - gridmap.oy
            gi = np.floor((co * dx - so * dy) / gridmap.res).astype(int)
            gj = np.floor((so * dx + co * dy) / gridmap.res).astype(int)
            inside = (gi >= 0) & (gi < gridmap.width) & (gj >= 0) & (gj < gridmap.height)
            val = np.full(gi.shape, -1, dtype=np.int16)
            val[inside] = gridmap.grid[gj[inside], gi[inside]]
            free = (val >= 0) & (val <= free_max)
        if visited:
            vi = np.floor(wx / VISITED_CELL).astype(int)
            vj = np.floor(wy / VISITED_CELL).astype(int)
            free |= np.fromiter(
                ((a, b) in visited for a, b in zip(vi.tolist(), vj.tolist())), bool, vi.size
            )
        mask[self.blind] = ~free
        return mask, self.blind_xy[~free]

    # ------------------------------------------------------------------ cinématique
    def _arcs(self, deltas, gear, step):
        """Déplacements (dx, dy, dyaw) le long des arcs : tableaux (P, K) (mis en cache)."""
        key = (deltas.tobytes(), gear, step)
        cache = self.__dict__.setdefault('_arc_cache', {})
        if key not in cache:
            cache[key] = self._arcs_calc(deltas, gear, step)
        return cache[key]

    def _arcs_calc(self, deltas, gear, step):
        ds = self.p.plan_substep
        n = max(1, int(round(step / ds)))
        s = gear * ds * np.arange(1, n + 1)
        kap = np.tan(deltas) / self.veh.wheelbase
        th = kap[:, None] * s[None, :]
        straight = np.abs(kap)[:, None] < 1e-6
        ks = np.where(np.abs(kap) < 1e-6, 1.0, kap)[:, None]
        dx = np.where(straight, s[None, :], np.sin(th) / ks)
        dy = np.where(straight, 0.0, (1.0 - np.cos(th)) / ks)
        return dx, dy, th, n

    def _expand(self, x, y, yaw, deltas, gear, step, margin):
        """Enfants de B nœuds pour P braquages : tableaux (B, P).

        length = trajet valable (0 si le premier pas touche déjà), pen = intégrale de la proximité
        des murs, cmin = dégagement mini, cut = mouvement tronqué par un obstacle."""
        p = self.p
        dx, dy, th, n = self._arcs(deltas, gear, step)
        c, s = np.cos(yaw)[:, None, None], np.sin(yaw)[:, None, None]
        px = x[:, None, None] + c * dx[None] - s * dy[None]  # (B, P, K)
        py = y[:, None, None] + s * dx[None] + c * dy[None]
        pyaw = yaw[:, None, None] + th[None]
        cs, sn = np.cos(pyaw)[..., None], np.sin(pyaw)[..., None]
        clear = self.field.at(
            px[..., None] + cs * self.sx - sn * self.sy, py[..., None] + sn * self.sx + cs * self.sy
        ).min(axis=-1)
        ok = np.logical_and.accumulate(clear >= margin + self.sample_slack, axis=-1)
        nvalid = ok.sum(axis=-1)
        idx = np.maximum(nvalid - 1, 0)[..., None]
        xe = np.take_along_axis(px, idx, axis=-1)[..., 0]
        ye = np.take_along_axis(py, idx, axis=-1)[..., 0]
        yawe = np.take_along_axis(pyaw, idx, axis=-1)[..., 0]
        soft = np.clip((p.plan_clear_soft - clear) / p.plan_clear_soft, 0.0, 1.0) * ok
        pen = soft.sum(axis=-1) * p.plan_substep
        cmin = np.where(ok, clear, np.inf).min(axis=-1)
        return xe, ye, yawe, nvalid * p.plan_substep, pen, cmin, nvalid < n

    def _terminal(self, x, y, yaw):
        """Coût restant estimé : chemin du nez jusqu'au but + écart de cap avec la direction du
        chemin au milieu de la voiture (c'est ce terme qui récompense une manœuvre qui réoriente)."""
        p, lf = self.p, self.lf
        c, s = np.cos(yaw), np.sin(yaw)
        tf = self.guide.at(x + lf * c, y + lf * s)
        mid = 0.5 * self.veh.wheelbase
        herr = self.guide.heading_error(x + mid * c, y + mid * s, yaw)
        return p.plan_w_dist * tf + p.plan_w_heading * herr

    # ------------------------------------------------------------------ recherche
    def plan(self, points, gear_now=0, delta_now=0.0, can_switch=True, margin=None, min_first=None):
        """Meilleure suite de mouvements depuis la pose actuelle (origine du repère voiture).

        points   : obstacles (N, 2) pour le contrôle exact du premier mouvement (scan, barrière,
                   arrière non libre) ; la grille self.field doit avoir été construite avec les mêmes.
        Le but est celui du champ de guidage self.guide (à construire avant, cf. PlanNavigator).
        gear_now : sens de marche actuel (0 à l'arrêt) ; can_switch False = pas d'inversion tant
                   qu'un mouvement reste possible dans le sens actuel.
        Renvoie un Plan, ou None si aucun mouvement de plan_min_first m n'est possible."""
        p, veh = self.p, self.veh
        margin = p.plan_margin if margin is None else margin
        min_first = p.plan_min_first if min_first is None else min_first
        zero = np.zeros(1)
        # --- niveau 1 : contrôle exact sur les points (arc_free réduit la marge à l'écart actuel)
        first = []
        for gear, deltas, step in ((1, self.d_fwd, p.plan_step_fwd), (-1, self.d_rev, p.plan_step_rev)):
            dx, dy, th, n = self._arcs(deltas, gear, step)
            _, _, _, _, pen, cmin, _ = self._expand(zero, zero, zero, deltas, gear, step, -1.0)
            for k, d in enumerate(deltas):
                kap = math.tan(d) / veh.wheelbase
                free = arc_free(points, veh, kap, n * p.plan_substep, margin, reverse=gear < 0, ds=p.plan_substep)
                nv = int(round(free / p.plan_substep))
                if nv * p.plan_substep + 1e-9 < min_first:
                    continue
                first.append((gear, float(d), nv, dx[k, nv - 1], dy[k, nv - 1], th[k, nv - 1],
                              float(pen[0, k]) * nv / n, float(cmin[0, k]), nv < n))
        if gear_now != 0 and not can_switch and any(f[0] == gear_now for f in first):
            first = [f for f in first if f[0] == gear_now]
        if not first:
            return None
        m = len(first)
        gear = np.array([f[0] for f in first])
        delta = np.array([f[1] for f in first])
        length = np.array([f[2] for f in first]) * p.plan_substep
        x, y, yaw = (np.array([f[i] for f in first], dtype=float) for i in (3, 4, 5))
        g = p.plan_w_clear * np.array([f[6] for f in first])
        g += np.where(gear < 0, p.plan_w_rev * length, 0.0)
        if gear_now != 0:
            g += np.where(gear != gear_now, p.plan_w_gear + p.plan_w_switch, 0.0)
        g += p.plan_w_steer * np.abs(delta - delta_now) / self.d_max
        root = np.arange(m)  # premier mouvement de chaque branche
        run = length.copy()  # longueur de la première phase (même sens de marche)
        run_open = np.ones(m, dtype=bool)  # la première phase continue encore
        ngear = np.zeros(m, dtype=int)
        cut = np.array([f[8] for f in first])
        paths = [[(x[i], y[i], yaw[i], int(gear[i]))] for i in range(m)]
        dead_best = (np.inf, None)  # meilleure feuille sans suite possible

        # suite du plan : contrôle sur la grille, un peu plus prudent que le contrôle exact (la grille
        # arrondit à la case), mais jamais plus exigeant que l'écart actuel si un mur est déjà tout près
        gap = margin
        if points.shape[0]:
            gap = float(np.maximum.reduce([
                points[:, 0] - veh.front_overhang, -veh.rear_overhang - points[:, 0],
                np.abs(points[:, 1]) - veh.width / 2]).min())
        mgrid = max(min(margin, gap - 0.005) + 0.25 * p.plan_cell, 0.5 * p.plan_cell)
        for _ in range(1, p.plan_depth):
            parts = []
            for cg, deltas, step in ((1, self.d_fwd, p.plan_step_fwd), (-1, self.d_rev, p.plan_step_rev)):
                xe, ye, yawe, ln, pen, _, ct = self._expand(x, y, yaw, deltas, cg, step, mgrid)
                b, k = np.nonzero(ln > 0)
                if b.size == 0:
                    continue
                switch = gear[b] != cg
                gg = (
                    g[b]
                    + p.plan_w_clear * pen[b, k]
                    + (p.plan_w_rev * ln[b, k] if cg < 0 else 0.0)
                    + p.plan_w_gear * switch
                    + p.plan_w_steer * np.abs(deltas[k] - delta[b]) / self.d_max
                )
                still = run_open[b] & ~switch
                parts.append((b, np.full(b.size, cg), deltas[k], xe[b, k], ye[b, k], yawe[b, k], gg,
                              run[b] + np.where(still, ln[b, k], 0.0), still, ngear[b] + switch, ct[b, k]))
            has_child = np.zeros(x.size, dtype=bool)
            for part in parts:
                has_child[part[0]] = True
            if (~has_child).any():  # feuilles bloquées : candidates, avec le coût d'un cul-de-sac
                f_dead = g + self._terminal(x, y, yaw) + 2 * p.plan_w_trap
                f_dead = np.where(has_child, np.inf, f_dead)
                i = int(np.argmin(f_dead))
                if f_dead[i] < dead_best[0]:
                    dead_best = (float(f_dead[i]), (int(root[i]), float(run[i]), True, list(paths[i])))
            if not parts:
                break
            par = np.concatenate([q[0] for q in parts])
            cgear = np.concatenate([q[1] for q in parts])
            cdelta, cx, cy, cyaw, cg_, crun, copen, cng, ccut = (
                np.concatenate([q[i] for q in parts]) for i in range(2, 11)
            )
            f = cg_ + self._terminal(cx, cy, cyaw)
            # doublons : même case (4 cm, 8°, sens) -> on garde le moins coûteux
            key = np.stack(
                (np.round(cx / 0.04), np.round(cy / 0.04), np.round(cyaw / 0.14), cgear, np.minimum(cng, 2))
            ).astype(np.int64)
            order = np.lexsort((f, *key))
            keep = np.ones(order.size, dtype=bool)
            keep[1:] = np.any(key[:, order[1:]] != key[:, order[:-1]], axis=0)
            sel = order[keep]
            # faisceau réparti : forward seul / 1 inversion / 2 inversions et plus
            chosen = []
            quota = max(1, p.plan_beam // 3)
            for cls in range(3):
                c = sel[np.minimum(cng[sel], 2) == cls]
                chosen.append(c[np.argsort(f[c])[:quota]])
            sel = np.concatenate(chosen)
            if sel.size < p.plan_beam:  # places libres : on complète avec les meilleurs restants
                rest = np.setdiff1d(order[keep], sel, assume_unique=True)
                sel = np.concatenate((sel, rest[np.argsort(f[rest])[: p.plan_beam - sel.size]]))
            paths = [paths[par[i]] + [(cx[i], cy[i], cyaw[i], int(cgear[i]))] for i in sel]
            root, x, y, yaw, g = root[par[sel]], cx[sel], cy[sel], cyaw[sel], cg_[sel]
            gear, delta, run, run_open, ngear, cut = cgear[sel], cdelta[sel], crun[sel], copen[sel], cng[sel], ccut[sel]

        # --- choix : feuilles finales (pénalisées si elles ne peuvent plus avancer) + feuilles bloquées
        probe = self._expand(x, y, yaw, self.d_fwd, 1, 0.09, mgrid)[3].max(axis=1)
        trapped = probe < 0.09 - 1e-9
        f = g + self._terminal(x, y, yaw) + p.plan_w_trap * trapped
        i = int(np.argmin(f))
        if dead_best[1] is not None and dead_best[0] < f[i]:
            r, run_len, hard, path = dead_best[1]
            cost = dead_best[0]
        else:
            r, run_len, path, cost = int(root[i]), float(run[i]), list(paths[i]), float(f[i])
            hard = bool((not run_open[i]) or trapped[i])
        fr = first[r]
        return Plan(fr[0], fr[1], run_len, hard, fr[7], cost, path)


    # ------------------------------------------------------------------ virages serrés
    def plan_maneuver(self, gear_now, target, margin=None, depth=5, beam=40):
        """Manœuvre complète pour un virage serré : suite de mouvements ENTIERS (sens, braquage à
        fond ou droit, longueur jusqu'au mur ou moitié), au moins coûteuse en changements de sens.
        Utilise le champ self.field et le guidage self.guide déjà construits pour ce scan.
        Renvoie (sens, braquage, longueur, nombre de mouvements du plan) du premier mouvement, ou None."""
        p, veh, ds = self.p, self.veh, 0.02
        margin = (p.plan_margin if margin is None else margin) + self.sample_slack
        dl, dr = veh.steer_limit(1), veh.steer_limit(-1)
        moves = [(g, d) for g in (1, -1) for d in (-dr, 0.0, dl)]
        w_gc, w_rev = 0.25, 0.3
        x = np.zeros(1); y = np.zeros(1); yaw = np.zeros(1)
        gear = np.array([gear_now]); g = np.zeros(1); first = np.array([-1]); nmv = np.zeros(1, dtype=int)
        firsts = []
        best_f, best_first, best_n = np.inf, None, 0
        for lvl in range(depth):
            cx, cy, cyaw, cgear, cg, cfirst, cn = [], [], [], [], [], [], []
            for gm, d in moves:
                lmax = 0.50 if gm > 0 else 0.30
                n = int(round(lmax / ds))
                kap = math.tan(d) / veh.wheelbase
                sarr = gm * ds * np.arange(1, n + 1)
                th = kap * sarr
                if abs(kap) < 1e-6:
                    dx, dy = sarr, np.zeros(n)
                else:
                    dx, dy = np.sin(th) / kap, (1 - np.cos(th)) / kap
                c, s_ = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
                px = x[:, None] + c * dx - s_ * dy
                py = y[:, None] + s_ * dx + c * dy
                pyaw = yaw[:, None] + th
                cs, sn = np.cos(pyaw)[..., None], np.sin(pyaw)[..., None]
                clear = self.field.at(px[..., None] + cs * self.sx - sn * self.sy,
                                      py[..., None] + sn * self.sx + cs * self.sy).min(axis=-1)
                nvalid = np.logical_and.accumulate(clear >= margin, axis=-1).sum(axis=-1)
                for frac in (1.0, 0.5):
                    k = np.floor(nvalid * frac).astype(int)
                    ok = k * ds >= 0.04
                    b = np.nonzero(ok)[0]
                    if b.size == 0:
                        continue
                    kk = k[b] - 1
                    length = k[b] * ds
                    switch = (gear[b] != 0) & (gear[b] != gm)
                    cost = g[b] + w_gc * switch + (w_rev * length if gm < 0 else 0.0) + 0.02
                    if lvl == 0:
                        fi = []
                        for L in length:
                            firsts.append((gm, float(d), float(L)))
                            fi.append(len(firsts) - 1)
                        fi = np.array(fi)
                    else:
                        fi = first[b]
                    cx.append(px[b, kk]); cy.append(py[b, kk]); cyaw.append(pyaw[b, kk])
                    cgear.append(np.full(b.size, gm)); cg.append(cost); cfirst.append(fi); cn.append(nmv[b] + 1)
            if not cx:
                break
            x, y, yaw = np.concatenate(cx), np.concatenate(cy), np.concatenate(cyaw)
            gear, g, first, nmv = np.concatenate(cgear), np.concatenate(cg), np.concatenate(cfirst), np.concatenate(cn)
            # coût restant : écart au cap visé (fixe pendant toute la manœuvre) + un peu de chemin ;
            # prime quand la manœuvre est finie (cap atteint et voie libre devant)
            herr = np.abs(_wrap(yaw - target))
            lf = self.lf
            tf = self.guide.at(x + lf * np.cos(yaw), y + lf * np.sin(yaw))
            f = g + 3.0 * herr + 0.3 * tf
            probe = self._expand(x, y, yaw, np.array([0.0]), 1, 0.25, margin - self.sample_slack)[3][:, 0]
            f = f - 2.0 * ((probe >= 0.25 - 1e-9) & (herr < math.radians(15)))
            i = int(np.argmin(f))
            if f[i] < best_f:
                best_f, best_first, best_n = float(f[i]), int(first[i]), int(nmv[i])
            key = np.stack((np.round(x / 0.03), np.round(y / 0.03), np.round(yaw / 0.1), gear)).astype(np.int64)
            order = np.lexsort((f, *key))
            keep = np.ones(order.size, dtype=bool)
            keep[1:] = np.any(key[:, order[1:]] != key[:, order[:-1]], axis=0)
            sel = order[keep]
            sel = sel[np.argsort(f[sel])[:beam]]
            x, y, yaw, gear, g, first, nmv = x[sel], y[sel], yaw[sel], gear[sel], g[sel], first[sel], nmv[sel]
        if best_first is None:
            return None
        gm, d, L = firsts[best_first]
        return gm, d, L, best_n


class _SpeedHandle:
    """Compatibilité avec le nœud ROS, qui appelle nav.ctrl.reset() à l'arrêt de sécurité."""

    def __init__(self, nav):
        self.nav = nav

    def reset(self):
        self.nav.v = 0.0

    @property
    def v(self):
        return abs(self.nav.v)


class PlanNavigator:
    """Navigateur fondé sur le planificateur de manœuvres : même interface que LocalNavigator.

    Jamais d'abandon définitif : sans mouvement possible, la voiture attend et replanifie à chaque
    scan (état RECOVER), en relâchant progressivement ses contraintes."""

    def __init__(self, vehicle, params, deadends=None):
        self.veh, self.p = vehicle, params
        self.planner = ManeuverPlanner(vehicle, params)
        self.ctrl = _SpeedHandle(self)
        self.deadends = deadends  # non utilisé (pas de marquage d'impasse)
        self.state = DRIVE
        self.v = 0.0  # vitesse commandée, signée
        self.gear = 0  # sens de marche engagé (0 au départ)
        self.delta = 0.0  # dernier braquage commandé
        self.t = 0.0
        self.presteer_until = -1.0
        self.pending_gear = 0
        self.run_travel = 0.0  # trajet depuis le dernier changement de sens
        self.goal_mem = None  # dernier but : repère carte (ou voiture sans pose)
        self.last_pose = None
        self.visited = set()
        self.visited_last = None
        self.trail = []  # miettes (x, y, yaw, gauche, droite), repère carte, en marche avant
        self.virtual = []  # obstacles invisibles détectés par blocage : (t_fin, [(x, y)...]) carte
        self.stuck_ref = None  # (t, pose) du début de la commande sans déplacement
        self.boxed = 0.0  # s passées sans aucun mouvement possible
        self.cycles = 0  # marches arrière depuis le départ (affichage)
        self.turn_side = 0.0
        self.theta = 0.0
        self.plan = None
        self.kt_side, self.kt_gear, self.kt_cycles = 0, 1, 0  # manœuvre en plusieurs points
        self.mv = None  # mouvement de manœuvre en cours : [sens, braquage, longueur, n, trajet au départ]
        self.travel = 0.0  # trajet total mesuré (m)
        self.creep_left, self.creep_t0, self.creep_next, self.creep_ref, self.creep_dir = 0.0, 0.0, 0.0, None, -1
        self.prog_dist, self.prog_t = 0.0, 0.0  # progrès réel (cf. step)
        self.relax_end = 0.0  # trajet jusqu'auquel la marge réduite reste permise
        self.disk_anchor, self.disk_t = None, 0.0  # piétinement (cf. step)
        self.seq, self.seq_i, self.seq_done, self.seq_steer_until, self.seq_t0 = None, 0, 0.0, None, 0.0
        self.seq_next, self.corner, self.corner_log = 0.0, None, []
        self.start_marked = False  # zone libre déclarée derrière le départ (plan_start_rear_free)
        self._last_points = np.zeros((0, 2))

    # ------------------------------------------------------------------ mémoire
    def _mark_visited(self, pose):
        x, y, yaw = pose
        if self.visited_last is not None:
            lx, ly, lyaw = self.visited_last
            if math.hypot(x - lx, y - ly) < 0.02 and abs(_wrap(yaw - lyaw)) < 0.05:
                return
        self.visited_last = pose
        veh, h = self.veh, VISITED_CELL / 2
        e = self.p.plan_visited_grow  # bande sûre autour de la carrosserie (marge gardée en avançant)
        c, s = math.cos(yaw), math.sin(yaw)
        u = np.arange(-veh.rear_overhang - e + h, veh.front_overhang + e, h)
        v = np.arange(-veh.width / 2 - e + h, veh.width / 2 + e, h)
        uu, vv = np.meshgrid(u, v)
        ci = np.floor((x + uu * c - vv * s) / VISITED_CELL).astype(int).ravel()
        cj = np.floor((y + uu * s + vv * c) / VISITED_CELL).astype(int).ravel()
        self.visited.update(zip(ci.tolist(), cj.tolist()))

    def _to_robot(self, pose, pts):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        d = np.asarray(pts, dtype=float).reshape(-1, 2) - (x, y)
        return np.column_stack((c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]))

    def _extra_obstacles(self, pose):
        """Mur virtuel sur la trace (pas de demi-tour) + obstacles invisibles, repère voiture."""
        if pose is None:
            return np.zeros((0, 2))
        out = []
        self.virtual = [v for v in self.virtual if v[0] > self.t]
        for _, pts in self.virtual:
            out.append(self._to_robot(pose, pts))
        back = self.p.plan_barrier_back
        for bx, by, byaw, left, right in reversed(self.trail):
            if math.hypot(bx - pose[0], by - pose[1]) >= back:
                n = np.array([-math.sin(byaw), math.cos(byaw)])
                w = np.arange(-(min(right, 0.35) + 0.03), min(left, 0.35) + 0.03 + 1e-9, 0.02)
                wall = self._to_robot(pose, np.array([bx, by]) + w[:, None] * n[None, :])
                if wall[:, 0].mean() < -0.25:  # bien derrière la voiture, sinon on l'ignore
                    out.append(wall)
                break
        return np.vstack(out) if out else np.zeros((0, 2))

    # ------------------------------------------------------------------ boucle
    def step(self, points, dt, pose=None, gridmap=None, speed_factor=1.0):
        p, veh = self.p, self.veh
        self.t += dt
        # mémoire (cases parcourues, trace, but, blocages) : dès qu'une pose existe, carte ou non
        # (repère odom si le SLAM manque : cohérent tant que le repère ne change pas, cf. frame_changed)
        in_map = pose is not None
        # déplacement réellement mesuré (pose) ; à défaut, celui commandé
        moved = abs(self.v) * dt
        if pose is not None and self.last_pose is not None:
            moved = math.hypot(pose[0] - self.last_pose[0], pose[1] - self.last_pose[1])
            if moved > 0.3:  # saut de pose (recalage) : la mémoire n'est plus fiable
                self.frame_changed()
                moved = abs(self.v) * dt
        self.last_pose = pose
        self.run_travel += moved
        self.travel += moved
        # progrès réel : 3 cm depuis le point d'ancrage (un braquage à l'arrêt ne compte pas)
        self.prog_dist += moved
        if self.prog_dist > 0.03:
            self.prog_dist, self.prog_t = 0.0, self.t
        noprog = self.t - self.prog_t
        # piétinement : temps passé dans un disque de 25 cm (manœuvres sans avancer)
        if pose is not None:
            if self.disk_anchor is None or math.hypot(pose[0] - self.disk_anchor[0], pose[1] - self.disk_anchor[1]) > 0.25:
                self.disk_anchor, self.disk_t = (pose[0], pose[1]), self.t
        stall = self.t - self.disk_t
        if in_map and not self.start_marked:
            # piste en boucle : derrière la ligne de départ, c'est encore la piste (déclaré par
            # plan_start_rear_free m, à vérifier sur place) ; sans cela, aucun recul possible au départ
            self.start_marked = True
            for back in np.arange(0.02, self.p.plan_start_rear_free + 1e-9, 0.02):
                self.visited_last = None
                self._mark_visited((pose[0] - back * math.cos(pose[2]), pose[1] - back * math.sin(pose[2]), pose[2]))
            self.visited_last = None
        if in_map:
            self._mark_visited(pose)

        self._last_points = points
        extra = self._extra_obstacles(pose if in_map else None)
        pts = np.vstack((points, extra)) if extra.shape[0] else points
        mask, rear_pts = self.planner.blind_blocked(pose if in_map else None, gridmap, self.visited)
        self.planner.field.build(pts, mask)
        pts_all = np.vstack((pts, rear_pts)) if rear_pts.shape[0] else pts

        strips = analyse_strips(pts, veh, p)
        prev = None
        if self.goal_mem is not None:  # but précédent, ramené dans le repère voiture actuel
            prev = tuple(self._to_robot(pose, self.goal_mem)[0]) if in_map else self.goal_mem
        goal = self.planner.guide.build(self.planner.field, pts, prev, p.plan_goal_dist, p.plan_guide_clear)
        if in_map:
            c, s_ = math.cos(pose[2]), math.sin(pose[2])
            self.goal_mem = (pose[0] + c * goal[0] - s_ * goal[1], pose[1] + s_ * goal[0] + c * goal[1])
        else:
            self.goal_mem = goal
        goal_dir = math.atan2(goal[1], goal[0])
        mid = int(np.argmin(np.abs(strips.headings)))
        info = {
            'front_clear': front_clearance(points, veh, p),
            'rear_clear': rear_clearance(points, veh),
            'left_space': float(strips.left[mid]),
            'right_space': float(strips.right[mid]),
            'turn_dir': goal_dir,
            'goal': goal,
            'mode': 'plan',
        }
        self.theta = goal_dir
        if in_map and self.gear > 0 and self.v > 0.05:
            self.remember(pose, info['left_space'], info['right_space'])

        # obstacle invisible : on commande un mouvement et la pose ne bouge pas
        if in_map and abs(self.v) > 0.05:
            if self.stuck_ref is None:
                self.stuck_ref = (self.t, pose)
            else:
                t0, p0 = self.stuck_ref
                if math.hypot(pose[0] - p0[0], pose[1] - p0[1]) > 0.02 or abs(_wrap(pose[2] - p0[2])) > 0.035:
                    self.stuck_ref = (self.t, pose)
                elif self.t - t0 >= p.plan_stuck_time:
                    xb = veh.front_overhang + 0.01 if self.v > 0 else -veh.rear_overhang - 0.01
                    c, s = math.cos(pose[2]), math.sin(pose[2])
                    line = [(pose[0] + c * xb - s * w, pose[1] + s * xb + c * w)
                            for w in np.arange(-veh.width / 2, veh.width / 2 + 1e-9, 0.02)]
                    self.virtual.append((self.t + 4.0, line))
                    self.stuck_ref = None
                    info['stuck'] = True
        else:
            self.stuck_ref = None

        can_switch = self.gear == 0 or self.run_travel >= p.plan_gear_commit
        gear_ref = self.pending_gear or self.gear
        plan = self.planner.plan(pts_all, gear_ref, self.delta, can_switch or bool(self.pending_gear))
        if plan is None:  # marge relâchée avant de déclarer la voiture enfermée
            plan = self.planner.plan(pts_all, self.gear, self.delta, True, margin=0.01)
        relax = self.boxed > 1.5 or noprog > 3.0 or self.travel < self.relax_end
        if plan is None and relax:  # puis presque plus de marge, petits mouvements
            plan = self.planner.plan(pts_all, self.gear, self.delta, True, margin=0.004, min_first=0.03)
            if plan is not None:  # on garde ce relâchement jusqu'à 15 cm réellement parcourus
                self.relax_end = max(self.relax_end, self.travel + 0.15)
                info['relax'] = True
        self.plan = plan
        info['noprog'] = noprog
        if self.creep_left > 0.0:  # dernier recours en cours : petit recul droit
            return self._creep(dt, moved, points, info)
        if noprog > 8.0 and self.t >= self.creep_next and self._start_creep(info):
            return self._creep(dt, 0.0, points, info)
        if self.seq is not None:
            out = self._run_seq(dt, moved, pts_all, info)
            if out is not None:
                return out
        if (p.plan_stall_enable and pose is not None and stall > p.plan_stall_time
                and self.t >= self.seq_next):
            self.seq_next = self.t + 8.0
            if self.corner is None:
                from .corner import CornerSearch
                self.corner = CornerSearch(veh, p)
            mv = self.corner.search(self.planner.field, self.planner.guide, margin=p.plan_stall_margin,
                                    gain=p.plan_stall_gain, gear_now=self.gear)
            info['corner'] = dict(self.corner.last_stats)
            self.corner_log.append((round(self.t, 1), dict(self.corner.last_stats), mv is not None))
            if mv:
                self.seq, self.seq_i, self.seq_done, self.seq_steer_until = [list(m) for m in mv], 0, 0.0, None
                out = self._run_seq(dt, 0.0, pts_all, info)
                if out is not None:
                    return out
        if plan is not None:
            info.update(plan_cost=plan.cost, plan_gear=float(plan.gear), plan_run=plan.run_len,
                        plan_clear=plan.clearance, path=plan.path)
        cmd = self._kturn(pts_all, plan, info)
        if cmd is None:
            if plan is None:
                return self._recover(dt, info)
            near = (plan.hard_end and plan.run_len < 0.30) or plan.clearance < 0.04
            cmd = (plan.gear, plan.delta, near)
        gear, delta, crawl = cmd
        self.boxed = 0.0

        # changement de sens (ou départ) : arrêt, braquage à l'arrêt, puis seulement on roule
        if gear != self.gear:
            if self.pending_gear != gear:
                self.pending_gear = gear
                moving = abs(self.v) > 1e-3 or self.gear != 0 or abs(delta - self.delta) > 0.1
                self.presteer_until = self.t + (p.plan_presteer if moving else 0.0)
            self.v = 0.0
            self.delta = delta
            if self.t + 1e-9 < self.presteer_until:
                self.state = PRESTEER
                return self._out(STEER_ONLY_V * gear, info)
            if gear < 0:
                self.cycles += 1
            self.gear, self.pending_gear, self.run_travel = gear, 0, 0.0
        else:
            self.pending_gear = 0
        self.delta = delta
        self.turn_side = math.copysign(1.0, delta) if abs(delta) > 1e-3 else 0.0

        if gear > 0:
            v_t = p.plan_v_crawl if crawl else p.plan_v_cruise
            v_t = max(p.plan_v_crawl, v_t * speed_factor) if speed_factor < 1.0 else v_t
            self.v = max(0.0, self.v) + clamp(v_t - max(0.0, self.v), -p.d_max * dt, p.a_max * dt)
            self.state = DRIVE
        else:
            self.v = -p.reverse_speed
            self.state = REVERSE
        return self._out(self.v, info)

    # ------------------------------------------------------------------ manœuvre en plusieurs points
    def _path_angle(self):
        """Angle (rad, repère voiture) de la direction du chemin au milieu de la voiture."""
        g = self.planner.guide
        x = 0.5 * self.veh.wheelbase
        i = min(max(int((x - g.x0) / g.cell), 0), g.nx - 1)
        j = min(max(int((0.0 - g.y0) / g.cell), 0), g.ny - 1)
        ux, uy = g.ux[j, i], g.uy[j, i]
        return math.atan2(uy, ux) if (ux or uy) else 0.0

    def _kturn(self, pts, plan, info):
        if self.p.plan_corner_search:
            return self._kturn_search(pts, plan, info)
        return self._kturn_greedy(pts, plan, info)

    def _kturn_greedy(self, pts, plan, info):
        """Virage trop serré pour un seul arc : avant braqué à fond du côté du virage jusqu'au mur,
        arrière braqué à fond de l'autre côté (zone connue libre seulement), et ainsi de suite.
        Chaque aller-retour fait tourner la voiture du même côté (jamais de recul qui défait la
        rotation). Renvoie (sens, braquage, lent) ou None pour laisser la main au planificateur."""
        p, veh = self.p, self.veh
        ang = self._path_angle()
        herr = abs(ang)
        open_fwd = plan is not None and plan.gear > 0 and plan.run_len >= 0.30
        if self.kt_side:
            if (open_fwd and herr < math.radians(35)) or herr < math.radians(8) or self.kt_cycles > 14:
                self.kt_side = 0
                return None
        else:
            blocked = plan is None or plan.gear < 0 or plan.run_len < 0.10
            if not (blocked and herr > math.radians(15)):
                return None
            self.kt_side, self.kt_gear, self.kt_cycles = (1 if ang > 0 else -1), 1, 0
        dl, dr = veh.steer_limit(1), veh.steer_limit(-1)
        d_f = dl if self.kt_side > 0 else -dr  # avant : braqué vers le virage
        d_r = -dr if self.kt_side > 0 else dl  # arrière : braqué à l'opposé -> même sens de rotation
        margin = 0.025

        def room(g):
            d = d_f if g > 0 else d_r
            return arc_free(pts, veh, math.tan(d) / veh.wheelbase, 0.40, margin, reverse=g < 0, ds=0.02)

        def stop_dist(g):  # distance parcourue avant l'arrêt effectif (retards + inertie)
            v = p.plan_v_crawl * 1.25 if g > 0 else p.reverse_speed
            return 0.01 + v * 0.15

        g = self.kt_gear
        if self.gear == g and not self.pending_gear:  # phase en cours : jusqu'au mur ou à la limite
            lim = 0.25 if g < 0 else 0.40
            if room(g) < stop_dist(g) or self.run_travel >= lim:
                g = -g
        if room(g) < stop_dist(g) + 0.01:
            g = -g
            if room(g) < stop_dist(g) + 0.01:  # ni avant ni arrière : on rend la main
                self.kt_side = 0
                return None
        if g != self.kt_gear and g > 0:
            self.kt_cycles += 1
        self.kt_gear = g
        info['mode'] = 'kturn'
        info['kturn_side'] = float(self.kt_side)
        return (g, d_f if g > 0 else d_r, True)

    def _kturn_search(self, pts, plan, info):
        """Virage trop serré pour un seul arc : manœuvre planifiée en mouvements ENTIERS
        (ManeuverPlanner.plan_maneuver), chacun mené jusqu'au bout avant de replanifier.
        Renvoie (sens, braquage, lent) ou None pour laisser la main au planificateur."""
        p, veh = self.p, self.veh
        herr = abs(self._path_angle())
        open_fwd = plan is not None and plan.gear > 0 and plan.run_len >= 0.30
        if not self.kt_side:
            blocked = plan is None or plan.gear < 0 or plan.run_len < 0.10
            if not (blocked and herr > math.radians(15)):
                return None
            self.kt_side, self.kt_cycles, self.mv = 1, 0, None
            tr = self.planner.guide.trace(0.5 * veh.wheelbase, 0.0, 0.7)
            if tr.shape[0] >= 6:  # direction du couloir suivant = fin du chemin de guidage
                d = tr[-1] - tr[max(0, tr.shape[0] - 11)]
                psi = math.atan2(d[1], d[0])
            else:
                psi = self._path_angle()
            self.kt_target = (self.last_pose[2] if self.last_pose is not None else 0.0) + psi
            self.kt_frame = self.last_pose is not None
        target = _wrap(self.kt_target - (self.last_pose[2] if self.kt_frame else 0.0))
        herr = abs(target)
        info['kturn_target'] = float(target)
        mv = self.mv
        if mv is not None and self.gear == mv[0] and not self.pending_gear:
            if mv[4] is None:  # le mouvement vient de démarrer : origine du trajet
                mv[4] = self.travel
            stop = 0.01 + (p.plan_v_crawl * 1.25 if mv[0] > 0 else p.reverse_speed) * 0.15
            room = arc_free(pts, veh, math.tan(mv[1]) / veh.wheelbase, 0.5, 0.02,
                            reverse=mv[0] < 0, ds=0.02)
            if self.travel - mv[4] >= mv[2] - stop or room < stop:
                mv = self.mv = None  # mouvement terminé
        if mv is None:
            if (open_fwd and herr < math.radians(20)) or self.kt_cycles >= 20:
                self.kt_side = 0
                return None
            res = self.planner.plan_maneuver(self.gear, target)
            if res is None:
                res = self.planner.plan_maneuver(self.gear, target, margin=0.015)
            if res is None:
                self.kt_side = 0
                return None
            mv = self.mv = [res[0], res[1], res[2], res[3], None]
            self.kt_cycles += 1
        info['mode'] = 'kturn'
        info['kturn_side'] = float(mv[3])  # nombre de mouvements prévus
        return (mv[0], mv[1], True)

    def _recover(self, dt, info):
        """Aucun mouvement sûr : on attend, on replanifie, on relâche ce qui peut l'être."""
        self.state, self.v = RECOVER, 0.0
        self.boxed += dt
        self.pending_gear = 0
        info['boxed'] = self.boxed
        if self.boxed > 3.0:
            self.virtual.clear()  # les obstacles « invisibles » étaient peut-être de fausses alertes
        if self.boxed > 6.0:
            self.trail.clear()  # autoriser le demi-tour plutôt que rester bloqué
            self.goal_mem = None
        return self._out(0.0, info)

    def _start_creep(self, info):
        """Dernier recours après 8 s sans progrès : recul droit de 3 cm à vitesse lente, si le scan
        visible ne montre rien juste derrière (l'angle mort arrière est la zone d'où la voiture
        arrive). Sinon, petite avancée droite de 2 cm si le scan la permet."""
        self.creep_next = self.t + 4.0
        if rear_clearance(self._last_points, self.veh) > 0.06:
            self.creep_dir, self.creep_left = -1, 0.03
        elif front_clearance(self._last_points, self.veh, self.p) > 0.05:
            self.creep_dir, self.creep_left = 1, 0.02
        else:
            return False
        self.creep_t0, self.delta = self.t, 0.0
        self.virtual.clear()
        info['creep'] = True
        return True

    def _creep(self, dt, moved, points, info):
        self.creep_left -= moved
        if self.creep_left <= 0.0 or self.t - self.creep_t0 > 1.5:
            self.creep_left, self.v, self.gear, self.run_travel = 0.0, 0.0, 0, 0.0
            self.boxed = 6.0  # on replanifie tout de suite, sans repasser par l'attente
            self.relax_end = self.travel + 0.15
            self.state = RECOVER
            return self._out(0.0, info)
        self.state, self.gear, self.delta = RECOVER, self.creep_dir, 0.0
        self.v = -self.p.reverse_speed if self.creep_dir < 0 else self.p.plan_v_crawl
        info['creep'] = True
        return self._out(self.v, info)

    def _run_seq(self, dt, moved, pts, info):
        """Exécute la manœuvre trouvée par CornerSearch ; None = terminée ou abandonnée."""
        p, veh = self.p, self.veh
        g, d, L = self.seq[self.seq_i]
        info['seq'] = '%d/%d' % (self.seq_i + 1, len(self.seq))
        if self.seq_steer_until is None:  # début d'un mouvement : arrêt et braquage si besoin
            change = g != self.gear or abs(d - self.delta) > 0.05 or abs(self.v) > 1e-3
            self.seq_steer_until = self.t + (p.plan_presteer if change else 0.0)
            self.seq_done, self.seq_t0 = 0.0, self.t
            moved = 0.0
        if self.t + 1e-9 < self.seq_steer_until:
            self.v, self.delta, self.state = 0.0, d, PRESTEER
            return self._out(STEER_ONLY_V * g, info)
        if self.gear != g:
            if g < 0:
                self.cycles += 1
            self.gear, self.run_travel = g, 0.0
        self.delta = d
        self.seq_done += moved
        remaining = L - self.seq_done
        if remaining <= 0.005 or self.t - self.seq_t0 > L / 0.08 + 2.0:
            self.seq_i += 1
            self.seq_steer_until = None
            if self.seq_i >= len(self.seq) or self.t - self.seq_t0 > L / 0.08 + 2.0:
                self.seq = None
                self.v = 0.0
                return None
            return self._run_seq(dt, 0.0, pts, info)
        # sécurité : l'arc restant doit être libre sur le scan (et l'angle mort bloqué)
        k = math.tan(d) / veh.wheelbase
        free = arc_free(pts, veh, k, remaining + 0.02, 0.008, reverse=g < 0, ds=0.02)
        if free < min(remaining, 0.02):
            self.seq = None
            self.v = 0.0
            info['seq'] = 'abandon'
            return None
        self.v = p.plan_v_crawl if g > 0 else -p.reverse_speed
        self.state = DRIVE if g > 0 else REVERSE
        self.turn_side = math.copysign(1.0, d) if abs(d) > 1e-3 else 0.0
        return self._out(self.v, info)

    def frame_changed(self):
        """Repère de pose changé (carte <-> odométrie) ou saut de pose : mémoire effacée."""
        self.trail.clear()
        self.visited = set()
        self.visited_last = None
        self.virtual = []
        self.goal_mem = None
        self.stuck_ref = None
        self.last_pose = None
        self.disk_anchor, self.seq = None, None

    def _out(self, v, info):
        omega = v * math.tan(self.delta) / self.veh.wheelbase
        return NavOutput(v, omega, self.theta, self.state, [], None, False, info)

    def remember(self, pose, strips_left, strips_right):
        """Dépose une miette de trace (appelée par step en marche avant)."""
        if not self.trail or math.hypot(pose[0] - self.trail[-1][0], pose[1] - self.trail[-1][1]) >= 0.05:
            self.trail.append((pose[0], pose[1], pose[2], strips_left, strips_right))
            if len(self.trail) > 400:
                del self.trail[:200]


def make_navigator(vehicle, params, deadends=None, async_plan=False):
    """Navigateur choisi par params.use_planner / race_enable :
    deux tours (découverte puis tour rapide), planificateur local seul, ou navigateur d'origine."""
    if getattr(params, 'use_planner', False):
        if getattr(params, 'race_enable', False):
            from .race import LapNavigator
            return LapNavigator(vehicle, params, deadends, async_plan=async_plan)
        return PlanNavigator(vehicle, params, deadends)
    from .navigator import LocalNavigator
    from .mapping import DeadEndMemory
    if deadends is None:
        deadends = DeadEndMemory(params.deadend_memory_radius)
    return LocalNavigator(vehicle, params, deadends)
