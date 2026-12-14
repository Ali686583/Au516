"""Pistes étroites paramétrables pour le banc de simulation (cf. twin.py).

La piste réelle est un couloir en boucle autour d'un îlot : 36 à 45 cm de mur à mur, angles vifs
côté îlot, mur extérieur arrondi, largeur variable. Ces générateurs en reproduisent les variantes.
Un monde = segments de murs (x1, y1, x2, y2), comme dans worlds.py ; distances en mètres.
"""

import math
from dataclasses import dataclass

import numpy as np

from .sim2d import World


class SegWorld(World):
    """World + dégagement réel carrosserie <-> murs (mesure du banc, invisible pour le navigateur)."""

    def clearance(self, poly):
        """Distance mini (m) entre le rectangle `poly` (4, 2) et les murs ; 0 s'ils se touchent."""
        if self.collides(poly):
            return 0.0
        # 1) points du contour de la voiture -> segments de mur
        s = np.linspace(0.0, 1.0, 8, endpoint=False)[:, None]
        pts = np.concatenate([poly[k] + s * (poly[(k + 1) % 4] - poly[k]) for k in range(4)])
        ab = self.b - self.a
        l2 = np.maximum((ab**2).sum(axis=1), 1e-12)
        t = np.clip(((pts[:, None, :] - self.a[None]) * ab[None]).sum(axis=2) / l2[None], 0.0, 1.0)
        d1 = np.linalg.norm(pts[:, None, :] - (self.a[None] + t[..., None] * ab[None]), axis=2).min()
        # 2) extrémités des murs -> rectangle (coin d'îlot entre deux points du contour)
        o = poly[2]
        eu, ev = poly[3] - o, poly[1] - o
        lu, lv = np.linalg.norm(eu), np.linalg.norm(ev)
        ends = np.concatenate((self.a, self.b)) - o
        pu, pv = ends @ (eu / lu), ends @ (ev / lv)
        du = np.maximum.reduce([-pu, np.zeros_like(pu), pu - lu])
        dv = np.maximum.reduce([-pv, np.zeros_like(pv), pv - lv])
        return float(min(d1, np.hypot(du, dv).min()))


@dataclass
class Track:
    name: str
    segments: list
    start: tuple  # (x, y, yaw) : milieu du couloir, côté bas de la boucle
    center: tuple  # point de l'îlot autour duquel on compte les tours
    cw: bool  # sens horaire (virages à droite)
    width: float  # largeur nominale du couloir (m)
    bounds: tuple  # (x0, y0, x1, y1), murs compris
    goal: tuple = None  # (x, y, rayon) : piste ouverte, réussie quand la voiture atteint ce point
    grid: object = None  # monde déjà construit (ex. GridWorld d'une piste réelle enregistrée)

    def world(self):
        return self.grid if self.grid is not None else SegWorld(self.segments)


def _poly(points):
    return [
        (points[i][0], points[i][1], points[i + 1][0], points[i + 1][1])
        for i in range(len(points) - 1)
    ]


def _arc(cx, cy, r, a0, a1, n):
    return [(cx + r * math.cos(a), cy + r * math.sin(a)) for a in np.linspace(a0, a1, n + 1)]


def _track(name, segs, start, center, cw, width):
    s = np.asarray(segs, dtype=float)
    xs, ys = s[:, [0, 2]], s[:, [1, 3]]
    return Track(name, segs, start, center, cw, width, (xs.min(), ys.min(), xs.max(), ys.max()))


def loop_track(width=0.45, corner_gap=1.0, cw=True, island=(1.4, 1.0), widths=None, nseg=10):
    """Boucle autour d'un îlot rectangulaire à angles vifs.

    width      : largeur du couloir ; widths = (bas, droite, haut, gauche) pour une largeur variable.
    corner_gap : passage au coin (îlot <-> mur extérieur) rapporté à la largeur du couloir :
                 1.0 = mur extérieur arrondi, largeur constante dans le virage ;
                 1.414 = coin extérieur carré (le virage s'élargit) ;
                 < 1 = grand arrondi extérieur qui PINCE le virage (cas de la piste réelle).
    """
    a_len, b_len = island
    wb, wr, wt, wl = widths if widths is not None else (width,) * 4
    segs = _poly([(0, 0), (a_len, 0), (a_len, b_len), (0, b_len), (0, 0)])
    corners = (
        (a_len + wr, -wb, 1, -1, min(wb, wr)),
        (a_len + wr, b_len + wt, 1, 1, min(wr, wt)),
        (-wl, b_len + wt, -1, 1, min(wt, wl)),
        (-wl, -wb, -1, -1, min(wl, wb)),
    )
    outer = []
    for k, (ox, oy, sx, sy, wmin) in enumerate(corners):
        r = wmin * (math.sqrt(2) - corner_gap) / (math.sqrt(2) - 1)  # rayon de l'arrondi extérieur
        if r <= 1e-6:
            outer.append((ox, oy))
            continue
        a0 = -math.pi / 2 + k * math.pi / 2
        outer += _arc(ox - sx * r, oy - sy * r, r, a0, a0 + math.pi / 2, nseg)
    outer.append(outer[0])
    segs += _poly(outer)
    shape = 'arc' if abs(corner_gap - 1.0) < 1e-3 else ('carre' if corner_gap > 1.4 else 'pince')
    if widths is not None:
        shape += '_varie'
    name = 'boucle_%s_%02d_%s' % (shape, round(100 * min(wb, wr, wt, wl)), 'H' if cw else 'AH')
    start = (a_len / 2, -wb / 2, math.pi if cw else 0.0)
    return _track(name, segs, start, (a_len / 2, b_len / 2), cw, min(wb, wr, wt, wl))


def d_track(width=0.45, cw=True, island=(1.2, 0.9), nseg=10):
    """Piste en D : îlot rectangulaire terminé par un demi-cercle (virage long à rayon constant)
    à droite, deux angles vifs à gauche."""
    a_len, b_len = island
    r = b_len / 2
    inner = [(0, 0), (a_len, 0)] + _arc(a_len, r, r, -math.pi / 2, math.pi / 2, 2 * nseg)
    inner += [(0, b_len), (0, 0)]
    w = width
    outer = [(0, -w), (a_len, -w)] + _arc(a_len, r, r + w, -math.pi / 2, math.pi / 2, 2 * nseg)
    outer += [(0, b_len + w)] + _arc(0, b_len, w, math.pi / 2, math.pi, nseg)
    outer += _arc(0, 0, w, math.pi, 1.5 * math.pi, nseg)
    name = 'D_%02d_%s' % (round(100 * w), 'H' if cw else 'AH')
    start = (a_len / 2, -w / 2, math.pi if cw else 0.0)
    return _track(name, _poly(inner) + _poly(outer), start, (a_len / 2, r), cw, w)


KINDS = ('arc', 'carre', 'pince', 'varie', 'D')


def make_track(kind='arc', width=0.45, cw=True):
    """Fabrique une piste du banc. kind : arc | carre | pince | varie | D."""
    if kind == 'arc':
        return loop_track(width, 1.0, cw)
    if kind == 'carre':
        return loop_track(width, math.sqrt(2), cw)
    if kind == 'pince':  # le virage se resserre à 85 % de la largeur du couloir
        return loop_track(width, 0.85, cw)
    if kind == 'varie':  # largeur différente sur chaque côté de la boucle
        return loop_track(width, 1.0, cw, widths=(width, width + 0.10, width + 0.03, width + 0.06))
    if kind == 'D':
        return d_track(width, cw)
    raise ValueError('piste inconnue : %s (choix : %s)' % (kind, ', '.join(KINDS)))
