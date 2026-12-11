"""Régressions P0 : aucun besoin de ROS ou de robot."""
import math
import sys
from pathlib import Path
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from au516_nav.nav_core import VehicleParams, NavParams, LocalNavigator
from au516_nav.nav_core.geometry import scan_to_points, analyse_strips, arc_free, front_clearance, rear_clearance
from au516_nav.nav_core.scan_quality import ForwardScanHistory, ScanGate, coherent_scan

V, P = VehicleParams(), NavParams()


def cloud(r):
    return scan_to_points(r, -math.pi, 2 * math.pi / len(r), .05, 12., V, observed=True)


@pytest.mark.parametrize('bad', [float('nan'), 0., -float('inf'), -1., 13.])
def test_invalid_scan_is_unknown(bad):
    pts = cloud([bad] * 720)
    assert pts.observation.front_coverage() == 0
    assert arc_free(pts, V, 0., 1., .02) == 0
    assert front_clearance(pts, V, P) == 0
    assert analyse_strips(pts, V, P).depth.max() <= V.front_overhang


def test_empty_point_cloud_never_certifies_free():
    pts = np.empty((0, 2))
    assert arc_free(pts, V, 0., 1., .02) == 0
    assert front_clearance(pts, V, P) == rear_clearance(pts, V) == 0
    assert analyse_strips(pts, V, P).depth.max() == 0
    out = LocalNavigator(V, P).step(pts, .1)
    assert out.v == out.omega == 0


def test_no_return_is_explicitly_observed_free():
    pts = cloud([float('inf')] * 720)
    assert not len(pts)
    assert pts.observation.front_coverage() == 1
    assert arc_free(pts, V, 0., 1., .02) == 1
    assert LocalNavigator(V, P).step(pts, .1).v > 0


def test_robot_echo_is_not_an_obstacle_or_a_free_ray_behind_the_chassis():
    ranges = np.full(720, np.inf)
    # Avec le LiDAR à x=22 cm, cet écho à 7 cm derrière le capteur
    # se trouve dans l'empreinte actuelle, à x=15 cm de l'essieu arrière.
    ranges[345:375] = .07
    pts = cloud(ranges)
    assert len(pts) == 0
    assert not pts.observation.observed(np.array([[-.10, 0.]]))[0]
    assert arc_free(pts, V, 0., .18, .02, reverse=True) == 0.


def test_inf_contract_can_be_disabled_for_other_drivers():
    pts = scan_to_points([math.inf]*720, -math.pi, math.pi/360, .05, 12., V,
                         observed=True, inf_is_free=False)
    assert pts.observation.front_coverage() == 0
    assert arc_free(pts, V, 0., 1., .02) == 0


def test_sparse_invalid_beams_do_not_stop_open_corridor():
    r = np.full(720, np.inf)
    r[::30] = np.nan
    pts = cloud(r)
    assert pts.observation.front_coverage() > .9
    assert arc_free(pts, V, 0., 1., .02) == 1


def test_front_blind_sector_forbids_forward_arc():
    r = np.full(720, np.inf)
    r[:70] = r[-70:] = np.nan  # laser_yaw=pi : avant dans base_link
    pts = cloud(r)
    assert pts.observation.front_coverage() < .9
    assert arc_free(pts, V, 0., 1., .02) == 0


def test_side_unknown_blocks_turn_but_not_straight():
    r = np.full(720, np.inf)
    r[140:260] = np.nan
    pts = cloud(r)
    assert arc_free(pts, V, 0., 1., .02) > 0
    assert arc_free(pts, V, V.curvature_limit(1), 1., .02) < 1


def test_gate_rejects_stale_repeated_and_future_stamps_and_recovers():
    g = ScanGate(.5, 3)
    assert g.check(10., 9., True) == 'SCAN_STALE'
    assert g.check(10., 11., True) == 'SCAN_STALE'
    assert g.check(10., 10., True) == 'SCAN_RECOVERING'
    assert g.check(10.1, 10., True) == 'SCAN_STALE'
    for t in (10.1, 10.2):
        assert g.check(t, t, True) == 'SCAN_RECOVERING'
    assert g.check(10.3, 10.3, True) is None
    assert g.check(10.4, 10.4, False) == 'SCAN_INVALID'
    assert g.check(10.5, 10.5, True) == 'SCAN_RECOVERING'
    assert g.check(11.5, 11.5, True) == 'SCAN_RECOVERING'


def test_scan_geometry_consistency():
    assert coherent_scan([1.] * 720, -math.pi, math.pi - math.pi / 360, math.pi / 360, .05, 12.)
    assert not coherent_scan([], 0., 1., .01, .05, 12.)
    assert not coherent_scan([1.] * 720, -math.pi, math.pi, 0., .05, 12.)
    assert not coherent_scan([1.] * 720, -math.pi, 0., .01, .05, 12.)


def test_forward_history_only_covers_blind_area_from_two_recent_distinct_poses():
    clear = [math.inf] * 720
    history = ForwardScanHistory()
    target = np.array([[-.15, .0]])
    hidden = np.array(clear)
    hidden[345:375] = np.nan
    history.add(cloud(clear), 1.0, (0.0, 0.0, 0.0))
    current = cloud(hidden)
    history.add(current, 1.1, (.07, 0.0, 0.0))
    assert current.forward_observation is None
    history.add(cloud(clear), 1.2, (.10, 0.0, 0.0))
    current = cloud(hidden)
    history.add(current, 1.3, (.17, 0.0, 0.0))
    assert not current.observation.observed(target)[0]
    assert current.forward_observation.observed(target)[0]

    arc_obstructed = np.array(clear)
    arc_obstructed[345:375] = .31
    obstacle = cloud(arc_obstructed)
    history.add(obstacle, 1.4, (.18, 0.0, 0.0))
    assert not obstacle.forward_observation.observed(target)[0]

    expired = cloud(hidden)
    history.add(expired, 5., (.20, 0.0, 0.0))
    assert expired.forward_observation is None


def test_forward_history_does_not_certify_reversing_with_blind_rear():
    history = ForwardScanHistory()
    for t, x in [(1., 0.), (1.1, .07)]:
        history.add(cloud([math.inf]*720), t, (x, 0., 0.))
    r = np.full(720, np.inf)
    r[220:500] = np.nan
    pts = cloud(r)
    history.add(pts, 1.2, (.14, 0., 0.))
    assert pts.forward_observation is not None
    assert arc_free(pts, V, 0., .30, .02, reverse=True) == 0


def test_keeps_turn_while_arc_is_observed_but_releases_after_heading_change():
    nav = LocalNavigator(V, P)
    points = cloud([math.inf]*720)
    lock = -V.curvature_limit(-1)
    entering = {'turn_dir': -.5, 'front_clear': .6}
    nav._continue_turn(points, .9*lock, .65, entering, (0., 0., 0.))
    continuation = {'turn_dir': -.1, 'front_clear': .48}
    curve, room = nav._continue_turn(points, -.3, .50, continuation, (.4, -.1, -.65))
    assert curve == lock and room >= .32

    # Un secteur aveugle ne devient pas franchissable par mémorisation du virage.
    unknown = cloud([math.nan]*720)
    assert nav._continue_turn(unknown, -.25, .10, continuation, (.45, -.1, -.68)) == (-.25, .10)
    assert nav._continue_turn(points, -.25, .50, continuation, (.55, -.2, -1.2)) == (-.25, .50)


def test_prioritizes_open_arc_but_keeps_heading_when_similarly_clear(monkeypatch):
    nav = LocalNavigator(V, P)
    points = cloud([math.inf]*720)
    import au516_nav.nav_core.navigator as navigator

    def measured_arc(_points, _vehicle, curvature, _horizon, _margin, *, extra_lateral_margin=0.0):
        return .85 if curvature < -.9 else .83

    monkeypatch.setattr(navigator, 'arc_free', measured_arc)
    kappa, free = nav._choose_arc(points, -.5)
    assert abs(kappa) <= .22 * V.curvature_limit(1) and free == .83

    def blocked_forward(_points, _vehicle, curvature, _horizon, _margin, **_kwargs):
        return .90 if curvature < -.9 else .20

    monkeypatch.setattr(navigator, 'arc_free', blocked_forward)
    kappa, free = nav._choose_arc(points, 0.)
    assert kappa < -.9 and free == .90


def test_extra_arc_margin_checks_both_sides_in_forward_and_reverse():
    near_side = V.width / 2 + .04
    for reverse in (False, True):
        for side in (-1, 1):
            points = np.array([[.10, side * near_side]])
            assert arc_free(points, V, 0., .18, .02, reverse=reverse) == .18
            assert arc_free(points, V, 0., .18, .02, reverse=reverse,
                            extra_lateral_margin=.03) == 0.


def test_observed_arc_uses_preferred_side_clearance_before_safety_limit(monkeypatch):
    from dataclasses import replace
    import au516_nav.nav_core.navigator as navigator

    def measured_arc(_points, _vehicle, curvature, horizon, _margin, *, extra_lateral_margin):
        if extra_lateral_margin > .03:
            return min(horizon, .12 if curvature > .25 else .42)
        return .96 if curvature > .25 else .93

    monkeypatch.setattr(navigator, 'arc_free', measured_arc)
    nav = LocalNavigator(V, replace(P, extra_lateral_margin=.03, arc_preferred_lateral_margin=.03))
    points = cloud([math.inf]*720)
    curvature, verified = nav._choose_observed_arc(points, .49, .96)
    assert curvature <= .25
    assert verified == .93  # freinage fondé sur la marge de sécurité


def test_one_cm_lateral_margin_with_two_cm_longitudinal_margin():
    for reverse in (False, True):
        for side in (-1, 1):
            points = np.array([[.10, side * (V.width / 2 + .015)]])
            assert arc_free(points, V, 0., .18, .02, reverse=reverse,
                            extra_lateral_margin=-.01) == .18
            points[0, 1] = side * (V.width / 2 + .008)
            assert arc_free(points, V, 0., .18, .02, reverse=reverse,
                            extra_lateral_margin=-.01) == 0.
        x = -.12 if reverse else .36
        ahead = np.array([[x, 0.]])
        assert arc_free(ahead, V, 0., .18, .02, reverse=reverse,
                        extra_lateral_margin=-.01) == arc_free(ahead, V, 0., .18, .02, reverse=reverse)
