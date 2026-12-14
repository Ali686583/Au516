"""Tour rapide : attente de la carte figée (lidar_mapper) et messages d'affichage (/nav/race_plan)."""

import json
import math

import numpy as np

from au516_nav.nav_core.params import NavParams, VehicleParams
from au516_nav.nav_core.race import LapNavigator, Segment, RACE


def make_nav(**kw):
    p = NavParams()
    p.use_planner, p.race_enable = True, True
    for k, v in kw.items():
        setattr(p, k, v)
    return LapNavigator(VehicleParams(), p)


def fake_segment(gear=1, n=50):
    s = np.linspace(0.0, 1.0, n)
    xy = np.column_stack((s, 0.1 * s ** 2))
    return Segment(gear, xy, np.zeros(n), s, np.zeros(n), np.linspace(0.16, 0.78, n))


def test_wait_frozen():
    nav = make_nav()
    assert nav._map_ready()  # pas d'information (slam_toolbox) : on n'attend pas
    nav.set_map_state(False)
    assert not nav._map_ready()
    nav.set_map_state(True, [(0.0, 0.0, 0.0), (0.1, 0.0, 0.05)])
    assert nav._map_ready()
    assert nav.trail == [(0.0, 0.0, 0.0), (0.1, 0.0, 0.05)]  # trace du tour 1 remplacée par les poses corrigées


def test_frozen_before_trail():
    """Le Bool « figée » peut arriver avant la trace corrigée : on attend la trace."""
    nav = make_nav()
    nav.trail = [(5.0, 5.0, 0.0)]  # trace du tour 1 dans l'ancien repère
    nav.set_map_state(True, None)
    assert not nav._map_ready()
    assert nav.trail == [(5.0, 5.0, 0.0)]
    nav.set_map_state(True, [(0.0, 0.0, 0.0)])
    assert nav._map_ready()
    assert nav.trail == [(0.0, 0.0, 0.0)]


def test_no_wait_when_disabled():
    nav = make_nav(race_wait_frozen=False)
    nav.set_map_state(False)
    assert nav._map_ready()


def test_trail_replaced_only_once():
    nav = make_nav()
    nav.set_map_state(True, [(0.0, 0.0, 0.0)])
    nav.trail.append((0.5, 0.0, 0.0))  # poses du tour rapide, dans le repère figé
    nav.set_map_state(True, [(9.0, 9.0, 0.0)])
    assert nav.trail == [(0.0, 0.0, 0.0), (0.5, 0.0, 0.0)]


def test_plan_msg_json():
    nav = make_nav()
    assert nav.plan_msg() is None
    nav.start = (0.0, 0.0, math.pi / 2)
    nav.segs = [fake_segment(1), fake_segment(-1, 10)]
    nav.planner.last_stats = {'longueur_m': 9.1, 'temps_prevu_s': 17.3, 'liste': [1, 2]}
    msg = json.loads(json.dumps(nav.plan_msg()))
    assert [sg['gear'] for sg in msg['segments']] == [1, -1]
    sg = msg['segments'][0]
    assert len(sg['x']) == len(sg['y']) == len(sg['v'])
    assert sg['x'][-1] == 1.0 and sg['v'][-1] == 0.78  # le dernier point est toujours gardé
    (x1, y1), (x2, y2) = msg['line']  # ligne de départ perpendiculaire au cap de départ
    assert abs(y1) < 1e-9 and abs(y2) < 1e-9 and abs(x1 - x2) == 1.0
    assert msg['stats'] == {'longueur_m': 9.1, 'temps_prevu_s': 17.3}


def test_status_msg():
    nav = make_nav()
    nav.lap_t = [52.0, 80.5]
    nav.laps, nav.phase, nav.target = 2, RACE, (1.23456, 2.0)
    st = json.loads(json.dumps(nav.status_msg()))
    assert st['lap_times'] == [52.0, 28.5]
    assert st['target'] == [1.235, 2.0]


def test_distance_field_sans_scipy():
    """Repli numpy (le Pi n'a pas scipy) : même résultat qu'une distance euclidienne exacte."""
    from au516_nav.nav_core.race import _edt_numpy
    occ = np.zeros((40, 50), dtype=bool)
    occ[10, 12] = occ[30, 40] = True
    occ[:, 0] = True
    jj, ii = np.mgrid[0:40, 0:50]
    pts = np.argwhere(occ)
    ref = np.min(np.hypot(jj[..., None] - pts[:, 0], ii[..., None] - pts[:, 1]), axis=-1) * 0.01
    assert np.allclose(_edt_numpy(occ, 0.01, 0.15), np.minimum(ref, 0.15))
