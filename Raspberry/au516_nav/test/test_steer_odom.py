"""Tests du braquage vu par l'odométrie (nav_core/steer_odom.py). Sans ROS : python test/test_steer_odom.py"""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from au516_nav.nav_core.steer_odom import SteerOdom, interp  # noqa: E402

CAL_RAD = [-0.2548, -0.0297, 0.0, 0.3246]  # table de commande de pico_bridge.yaml
CAL_US = [2000.0, 1500.0, 1451.0, 1000.0]
ODOM_US = [1000.0, 1226.0, 1451.0, 1717.0, 2000.0]
ODOM_RAD = [0.3371, 0.2127, 0.0084, -0.1373, -0.2754]
L = 0.172


def pulse_of(delta):
    return int(round(min(max(interp(delta, CAL_RAD, CAL_US), 1000), 2000)))


def test_sans_reglage_comportement_origine():
    so = SteerOdom(pulse_of, [0.0], [0.0], 0.0)
    assert not so.active
    for d in (-0.25, 0.0, 0.1, 0.3246):
        so.command(1.0, d)
        assert so.delta(1.0, d) == d


def test_table_effective():
    so = SteerOdom(pulse_of, ODOM_US, ODOM_RAD, 0.0)
    assert abs(so.effective(-0.2548) - (-0.2754)) < 1e-9   # 2000 µs : -15,8° réels
    assert abs(so.effective(0.3246) - 0.3371) < 1e-9       # 1000 µs
    assert abs(so.effective(0.0) - 0.0084) < 1e-9          # 1451 µs : tire un peu à gauche


def test_retard():
    so = SteerOdom(lambda d: 1500, None, None, 0.17)
    so.command(0.0, 0.3)
    so.command(1.0, -0.2)
    assert so.delta(1.10, -0.2) == 0.3    # la nouvelle consigne n'est pas encore appliquée
    assert so.delta(1.18, -0.2) == -0.2
    assert so.delta(5.0, -0.2) == -0.2


def test_historique_borne():
    so = SteerOdom(lambda d: 1500, None, None, 0.17)
    for k in range(10000):  # consignes à 10 Hz pendant 1000 s, sans aucune lecture des encodeurs
        so.command(0.1 * k, 0.3 if k % 2 else -0.2)
    assert len(so.hist) <= 3


def test_presteer_signe():
    """Inversion de braquage (droite -> gauche) pendant que la voiture roule encore 5 cm :
    la rotation réelle reste à droite, l'odométrie d'origine la comptait à gauche."""
    def lacet(so):
        yaw, t, dt = 0.0, 0.0, 0.01
        so.command(0.0, -0.2548)
        while t < 1.0:                       # roule à droite
            yaw += 0.2 * math.tan(so.delta(t, -0.2548)) / L * dt
            t += dt
        so.command(t, 0.3246)                # PRESTEER : braquage à gauche, la voiture roule encore
        y0 = yaw
        for _ in range(25):                  # 0,25 s à 0,2 m/s = 5 cm
            yaw += 0.2 * math.tan(so.delta(t, 0.3246)) / L * dt
            t += dt
        return math.degrees(yaw - y0)
    origine = lacet(SteerOdom(pulse_of, None, None, 0.0))
    corrige = lacet(SteerOdom(pulse_of, ODOM_US, ODOM_RAD, 0.17))
    assert origine > 0 > corrige, (origine, corrige)


if __name__ == '__main__':
    for name, f in list(globals().items()):
        if name.startswith('test_'):
            f()
    print('ok')
