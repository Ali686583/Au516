"""Exploitation de la carte SLAM (OccupancyGrid) et mémoire des impasses."""

import math
import numpy as np


class GridMap:
    """Copie légère d'un nav_msgs/OccupancyGrid (valeurs -1 inconnu, 0..100 occupé)."""

    def __init__(self, data, width, height, resolution, origin_x, origin_y, origin_yaw=0.0):
        self.grid = np.asarray(data, dtype=np.int16).reshape(height, width)
        self.res = float(resolution)
        self.ox, self.oy, self.oyaw = float(origin_x), float(origin_y), float(origin_yaw)
        self.width, self.height = width, height

    def world_to_cell(self, x, y):
        dx, dy = x - self.ox, y - self.oy
        c, s = math.cos(-self.oyaw), math.sin(-self.oyaw)
        gx, gy = c * dx - s * dy, s * dx + c * dy
        return int(math.floor(gx / self.res)), int(math.floor(gy / self.res))

    def value(self, x, y):
        i, j = self.world_to_cell(x, y)
        if 0 <= i < self.width and 0 <= j < self.height:
            return int(self.grid[j, i])
        return -1

    def known_free(self, xy, free_max=25, traversed=None):
        """Vérifie les cellules libres et les cellules inconnues récemment traversées."""
        shifted = np.asarray(xy, dtype=float) - (self.ox, self.oy)
        c, s = math.cos(self.oyaw), math.sin(self.oyaw)
        gx, gy = shifted.T
        i = np.floor((c * gx + s * gy) / self.res).astype(int)
        j = np.floor((-s * gx + c * gy) / self.res).astype(int)
        inside = (i >= 0) & (i < self.width) & (j >= 0) & (j < self.height)
        known = np.zeros(len(i), dtype=bool)
        value = self.grid[j[inside], i[inside]]
        known[inside] = (value >= 0) & (value <= free_max)
        if traversed is not None:
            unknown = np.flatnonzero(inside)[value == -1]
            if len(unknown):
                known[unknown] = traversed(np.asarray(xy)[unknown])
        return known

    def reverse_free_distance(self, pose, kappa, horizon, pts_body, ds=0.02,
                              free_max=25, traversed=None):
        """Distance (m) que la voiture peut reculer le long d'un arc de courbure `kappa` en gardant
        tous les points `pts_body` (repère base_link) sur des cases CONNUES et libres.

        La trace récente peut compléter une cellule inconnue dans la carte.
        Une cellule occupée ou hors carte bloque le recul.
        """
        x, y, yaw = pose
        s = 0.0
        while s <= horizon + 1e-9:
            d = -s  # recul
            if abs(kappa) < 1e-6:
                dx, dy, dth = d, 0.0, 0.0
            else:
                dth = kappa * d
                dx, dy = math.sin(dth) / kappa, (1.0 - math.cos(dth)) / kappa
            cx = x + dx * math.cos(yaw) - dy * math.sin(yaw)
            cy = y + dx * math.sin(yaw) + dy * math.cos(yaw)
            th = yaw + dth
            c, sn = math.cos(th), math.sin(th)
            xy = np.asarray(pts_body) @ np.array([[c, sn], [-sn, c]]) + [cx, cy]
            if not self.known_free(xy, free_max, traversed).all():
                return max(0.0, s - ds)
            s += ds
        return horizon

    def ray_stats(self, x, y, angle, depth, occ_threshold=65):
        """Parcourt la carte le long d'un rayon.

        Retourne (distance au premier obstacle connu, fraction de cases inconnues).
        Les cases inconnues ne sont PAS considérées comme libres : elles pénalisent le score.
        """
        n = max(2, int(depth / self.res))
        unknown = 0
        for k in range(1, n + 1):
            d = k * self.res
            v = self.value(x + d * math.cos(angle), y + d * math.sin(angle))
            if v < 0:
                unknown += 1
            elif v >= occ_threshold:
                return d, unknown / k
        return float('inf'), unknown / n

    def rays_stats(self, x, y, angles, depths, occ_threshold=65):
        """Version vectorisée de ray_stats pour toutes les directions à la fois."""
        angles = np.asarray(angles, dtype=float)
        depths = np.asarray(depths, dtype=float)
        n = max(2, int(depths.max() / self.res))
        d = self.res * np.arange(1, n + 1)  # (n,)
        px = x + np.cos(angles)[:, None] * d[None, :] - self.ox  # (H, n)
        py = y + np.sin(angles)[:, None] * d[None, :] - self.oy
        c, s = math.cos(-self.oyaw), math.sin(-self.oyaw)
        gi = np.floor((c * px - s * py) / self.res).astype(int)
        gj = np.floor((s * px + c * py) / self.res).astype(int)
        inside = (gi >= 0) & (gi < self.width) & (gj >= 0) & (gj < self.height)
        val = np.full(gi.shape, -1, dtype=np.int16)
        val[inside] = self.grid[gj[inside], gi[inside]]
        valid = d[None, :] <= depths[:, None]
        occ = valid & (val >= occ_threshold)
        first = np.where(occ.any(axis=1), d[np.argmax(occ, axis=1)], np.inf)
        before = valid & (d[None, :] < first[:, None])
        unk = ((val < 0) & before).sum(axis=1) / np.maximum(before.sum(axis=1), 1)
        return first, unk


class DeadEndMemory:
    """Positions (repère map) des impasses déjà identifiées."""

    def __init__(self, radius=0.8):
        self.radius = radius
        self.points = []

    def add(self, x, y):
        for px, py in self.points:
            if math.hypot(px - x, py - y) < self.radius:
                return
        self.points.append((x, y))

    def penalty(self, x, y):
        """1 si (x, y) est dans une impasse connue, décroît jusqu'à 0 à 2 x rayon."""
        best = 0.0
        for px, py in self.points:
            d = math.hypot(px - x, py - y)
            best = max(best, min(1.0, max(0.0, 2.0 - d / self.radius)))
        return best
