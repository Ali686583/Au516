"""Braquage vu par l'odométrie : braquage effectif par impulsion, et retard du servo.

Mesuré au LiDAR sur l'essai réel du 2026-10-10 (7,7 tours en sens horaire) :
- le braquage réel suit la consigne avec environ 0,17 s de retard (compté depuis la réception de
  /cmd_vel). En PRESTEER, le navigateur inverse le braquage pendant que la voiture roule encore
  sur 3 à 7 cm : une odométrie qui applique la consigne tout de suite compte ces rotations dans le
  mauvais sens. C'était +37°/tour d'erreur de cap sur +48°/tour au total, et la carte de
  slam_toolbox tournait d'environ 30°/tour ;
- la direction braque plus que la table de commande : -15,8° au lieu de -14,6° à 2000 µs.

Ce module ne change AUCUNE impulsion envoyée : il corrige seulement le lacet de l'odométrie.
Pur Python, sans ROS : utilisé par pico_bridge et testable sur PC.
"""

from collections import deque


def interp(x, xs, ys):
    """Interpolation linéaire par morceaux (xs croissants), bornée aux extrémités."""
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            f = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + f * (ys[i] - ys[i - 1])
    return ys[-1]


class SteerOdom:
    """Braquage effectif à utiliser dans le modèle bicyclette de l'odométrie.

    pulse_of : fonction braquage demandé (rad) -> impulsion servo réellement envoyée (µs).
    odom_us, odom_rad : braquage effectif mesuré (rad, gauche > 0) pour chaque impulsion.
        Table absente ou invalide : le braquage demandé est pris tel quel (comportement d'origine).
    delay : retard (s) entre la consigne et le braquage réel. 0 : pas de retard.
    """

    def __init__(self, pulse_of, odom_us=None, odom_rad=None, delay=0.0):
        self.pulse_of = pulse_of
        self.table = None
        if odom_us is not None and odom_rad is not None and len(odom_us) >= 2 \
                and len(odom_us) == len(odom_rad):
            pairs = sorted(zip((float(u) for u in odom_us), (float(r) for r in odom_rad)))
            self.table = ([p[0] for p in pairs], [p[1] for p in pairs])
        self.delay = max(0.0, float(delay))
        self.hist = deque()  # (instant de la consigne, braquage effectif), le plus ancien en tête

    @property
    def active(self):
        return self.table is not None or self.delay > 0.0

    def effective(self, delta_cmd):
        """Braquage réel atteint (en régime établi) pour la consigne delta_cmd."""
        if self.table is None:
            return delta_cmd
        return interp(float(self.pulse_of(delta_cmd)), self.table[0], self.table[1])

    def command(self, t, delta_cmd):
        """À appeler à chaque nouvelle consigne de braquage (instant t, en s)."""
        d = self.effective(delta_cmd)
        h = self.hist
        if not h or h[-1][1] != d:
            h.append((t, d))
        self._prune(t)

    def _prune(self, t):
        h, tc = self.hist, t - self.delay
        while len(h) >= 2 and h[1][0] <= tc:
            h.popleft()

    def delta(self, t, delta_cmd):
        """Braquage effectif à l'instant t : la dernière consigne d'au moins `delay` secondes."""
        if self.delay <= 0.0 or not self.hist:
            return self.effective(delta_cmd)
        self._prune(t)
        return self.hist[0][1]
