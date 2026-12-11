"""Recul court, arrêt à chaque étape et reprise à partir des mesures."""

import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from au516_nav.nav_core import GridMap, LocalNavigator, NavParams, VehicleParams, scan_to_points
from au516_nav.nav_core.recovery import RearMapObservation, ReverseRecovery


V = VehicleParams()
P = NavParams(reverse_recovery_enabled=True)


def wall_ahead(x=.46, rear_blind=False):
    n = 720
    increment = math.tau / n
    angles = -math.pi + increment * np.arange(n) + V.laser_yaw
    c, s = np.cos(angles), np.sin(angles)
    r = np.full(n, np.inf)
    facing_wall = c > .01
    distance = np.divide(x-V.laser_x, c, out=np.zeros(n), where=facing_wall)
    facing_wall &= abs(distance*s) < .20
    r[facing_wall] = distance[facing_wall]
    if rear_blind:
        r[c < -.45] = np.nan
    return scan_to_points(r, -math.pi, increment, .05, 12., V, observed=True)


def step(maneuver, points, pose=(0., 0., 0.), dt=.10, room=lambda _: .22):
    return maneuver.step(points, V, P, pose, dt, room)


def test_stops_before_reversing_and_recovers_on_a_new_scan():
    maneuver = ReverseRecovery()
    assert maneuver.start(-1., (0., 0., 0.))
    blocked = wall_ahead()
    for _ in range(3):
        assert step(maneuver, blocked).speed == 0.
    reverse = step(maneuver, blocked)
    assert reverse.state == 'BACKUP' and reverse.speed == -.06 and reverse.curvature > 0
    for i in range(1, 9):
        step(maneuver, blocked, (-i*.009, 0., -i*.005))
    pause = step(maneuver, blocked, (-.081, 0., -.045))
    assert pause.state == 'BACKUP_WAIT' and pause.speed == 0
    assert maneuver.distance == pytest.approx(.081)
    for _ in range(3):
        assert step(maneuver, wall_ahead(.90), (-.081, 0., -.045)).speed == 0
    resume = step(maneuver, wall_ahead(.90), (-.081, 0., -.045))
    assert resume.state == 'BACKUP_RESUME' and resume.speed == 0 and resume.curvature < 0
    assert not maneuver.start(-1., (-.081, 0., -.045))


@pytest.mark.parametrize('scan,map_room,expected', [
    (wall_ahead(rear_blind=True), lambda _: .22, 'BACKUP_REAR_UNVERIFIED'),
    (wall_ahead(), lambda _: 0., 'BACKUP_REAR_UNVERIFIED'),
    (wall_ahead(), None, 'BACKUP_NEEDS_POSE_AND_MAP'),
])
def test_no_reverse_when_a_required_source_does_not_confirm_clearance(scan, map_room, expected):
    maneuver = ReverseRecovery()
    assert maneuver.start(-1., (0., 0., 0.))
    for _ in range(5):
        out = step(maneuver, scan, room=map_room)
        assert out.speed == 0.
    assert out.reason == expected


def test_reverse_stops_when_progress_is_only_commanded():
    maneuver = ReverseRecovery()
    maneuver.start(-1., (0., 0., 0.))
    for _ in range(25):
        out = step(maneuver, wall_ahead())
    assert out.state == 'BACKUP_BLOCKED' and out.reason == 'BACKUP_NO_ODOM_PROGRESS'
    assert out.speed == 0 and maneuver.distance == 0


def test_shorter_verified_clearance_allows_only_a_slow_reverse():
    maneuver = ReverseRecovery()
    maneuver.start(-1., (0., 0., 0.))
    blocked = wall_ahead()
    result = step(maneuver, blocked, dt=.4, room=lambda _: .06)
    assert result.state == 'BACKUP' and result.speed == -.03
    result = step(maneuver, blocked, room=lambda _: .059)
    assert result.state == 'BACKUP_BLOCKED' and result.speed == 0


def test_distance_limit_pauses_then_allows_only_verified_forward_resume():
    maneuver = ReverseRecovery()
    maneuver.start(-1., (0., 0., 0.))
    blocked = wall_ahead()
    assert step(maneuver, blocked, dt=.4).speed < 0
    maneuver.distance = .197
    limited = step(maneuver, blocked, (-.01, 0., 0.))
    assert limited.reason == 'BACKUP_RECHECK_LIMIT' and limited.speed == 0
    resumed = step(maneuver, wall_ahead(.90), (-.01, 0., 0.), dt=.4)
    assert resumed.reason == 'BACKUP_FOUND_FORWARD_ARC' and resumed.speed == 0


def test_uses_extra_reverse_distance_only_while_it_has_verified_room(monkeypatch):
    import au516_nav.nav_core.recovery as recovery_module
    observed_forward = .37

    def measured_arc(_pts, _vehicle, _curvature, horizon, _margin, reverse=False, **_kw):
        return horizon if reverse else min(horizon, observed_forward)

    monkeypatch.setattr(recovery_module, 'arc_free', measured_arc)
    points = wall_ahead()
    maneuver = ReverseRecovery()
    maneuver.start(-1., (0., 0., 0.))
    assert step(maneuver, points, dt=.4).speed < 0  # .37 m est utilisable, mais le recul reste possible
    maneuver.interrupt()
    assert step(maneuver, points, (-.01, 0., 0.)).speed == 0
    assert maneuver.distance == pytest.approx(.01)  # limite conservée après la pause
    result = step(maneuver, points, (-.01, 0., 0.), dt=.4, room=lambda _: 0.)
    assert result.state == 'BACKUP_RESUME' and result.forward_free == .37 and result.speed == 0

    observed_forward = .50
    maneuver = ReverseRecovery()
    maneuver.start(-1., (0., 0., 0.))
    result = step(maneuver, points, dt=.4)
    assert result.state == 'BACKUP_RESUME' and result.forward_free == .46


def test_node_transition_needs_fresh_map_and_stops_if_it_disappears():
    nav = LocalNavigator(V, P)
    points = wall_ahead(.45)
    grid = GridMap(np.zeros((80, 80)).ravel(), 80, 80, .025, -1., -1.)
    odom = (0., 0., 0.)
    result = nav.step(points, .1, pose=odom, gridmap=grid, odom_pose=odom)
    assert result.v >= 0 and nav.recovery.phase is None
    nav.recovery.start(-1., odom)
    result = nav.step(points, .4, pose=odom, gridmap=grid, odom_pose=odom, recovery_map_fresh=True)
    assert result.v < 0 and result.info['backup_rear_free'] >= .12
    result = nav.step(points, .1, pose=odom, gridmap=grid, odom_pose=odom)
    assert result.v == 0 and result.info['reason'] == 'BACKUP_NEEDS_POSE_AND_MAP'


def test_recovery_can_aim_for_side_opening_when_best_strip_is_near_straight():
    nav = LocalNavigator(V, P)
    nav.pose = (0., 0., 0.)
    nav.gridmap = GridMap(np.zeros((80, 80)).ravel(), 80, 80, .025, -1., -1.)
    scan = wall_ahead(.43)
    strips = SimpleNamespace(headings=np.array([-.8, -.35, 0.]), depth=np.array([.8, 1.77, .14]))
    result = nav._recovery_command(scan, .07, strips, {'turn_dir': -.35, 'side_dir': -.8}, .1,
                                   (0., 0., 0.), True)
    assert result is not None and result.state == 'BACKUP_WAIT' and result.v == 0.
    assert nav.recovery.side == -1.


def test_clear_side_arc_does_not_end_recovery_while_forward_is_still_blocked():
    maneuver = ReverseRecovery()
    maneuver.start(-1., (0., 0., 0.))
    outcome = maneuver.step(wall_ahead(.90), V, P, (0., 0., 0.), .4, lambda _: .22,
                            forward_allowed=False)
    assert outcome.state == 'BACKUP' and outcome.speed < 0.


def test_unverified_curved_reverse_can_switch_to_verified_straight_after_stop():
    maneuver = ReverseRecovery()
    maneuver.start(-1., (0., 0., 0.))
    blocked = wall_ahead()
    initial = step(maneuver, blocked, dt=.4)
    assert initial.curvature > 0 and initial.speed < 0
    straight_room = lambda curvature: .22 if curvature == 0. else .03
    paused = step(maneuver, blocked, (-.01, 0., 0.), room=straight_room)
    assert paused.state == 'BACKUP_WAIT' and paused.reason == 'BACKUP_RECHECK_STRAIGHT' and paused.speed == 0
    resumed = step(maneuver, blocked, (-.01, 0., 0.), dt=.4, room=straight_room)
    assert resumed.speed < 0 and resumed.curvature == 0
    assert maneuver.distance == pytest.approx(.01)
    lost = step(maneuver, blocked, (-.02, 0., 0.), room=lambda _: .03)
    assert lost.speed == 0 and lost.reason == 'BACKUP_REAR_UNVERIFIED'


def test_reuses_known_free_map_for_blind_rear_only():
    pose = (0., 0., 0.)
    points = wall_ahead(rear_blind=True)

    def try_map(fill):
        nav = LocalNavigator(V, P)
        data = np.zeros((80, 80))
        data[:, :36] = fill  # obstacle ou inconnu à moins de 8 cm derrière le pare-chocs
        grid = GridMap(data.ravel(), 80, 80, .025, -1., -1.)
        nav.recovery.start(-1., pose)
        return nav.step(points, .4, pose=pose, gridmap=grid, odom_pose=pose, recovery_map_fresh=True)

    assert try_map(0).v < 0
    assert try_map(-1).v == 0
    assert try_map(100).v == 0


def test_clear_map_does_not_override_a_live_obstacle():
    grid = GridMap(np.zeros((80, 80)).ravel(), 80, 80, .025, -1., -1.)
    increment = math.tau / 720
    ranges = np.full(720, np.inf)
    ranges[345:375] = .34  # à x≈-0,12 m, juste derrière le pare-chocs arrière
    points = scan_to_points(ranges, -math.pi, increment, .05, 12., V, observed=True)
    observation = RearMapObservation(points.observation, grid, (0., 0., 0.))
    assert not observation.observed(np.array([[-.17, 0.]]))[0]
    recovery = ReverseRecovery()
    recovery.start(-1., (0., 0., 0.))
    blocked = wall_ahead()
    blocked.observation = points.observation
    out = recovery.step(blocked, V, P, (0., 0., 0.), .4, lambda _: .22, observation)
    assert out.reason == 'BACKUP_REAR_UNVERIFIED' and out.speed == 0


def test_reverse_can_retrace_arrival_curve_when_diagonal_clearance_closes():
    maneuver = ReverseRecovery()
    curvature = 1.1
    for distance in np.linspace(0., .20, 21):
        yaw = curvature * distance
        pose = (math.sin(yaw) / curvature, (1. - math.cos(yaw)) / curvature, yaw)
        maneuver.observe_arrival(pose, .1)
    assert maneuver.arrival_curvature == pytest.approx(curvature, abs=.005)
    maneuver.start(1., pose)
    points = wall_ahead()
    initial = maneuver.step(points, V, P, pose, .4, lambda k: .12 if k == 0. else .03)
    assert initial.speed < 0 and initial.curvature == 0.

    def open_curve(k):
        return .12 if k > 0 else .04

    paused = maneuver.step(points, V, P, pose, .1, open_curve)
    assert paused.reason == 'BACKUP_RECHECK_CURVED' and paused.speed == 0.
    assert maneuver.step(points, V, P, pose, .2, open_curve).speed == 0.
    resumed = maneuver.step(points, V, P, pose, .21, open_curve)
    assert resumed.speed < 0 and resumed.curvature == pytest.approx(curvature, abs=.005)
    blocked = maneuver.step(points, V, P, pose, .1, lambda k: .04)
    assert blocked.speed == 0 and blocked.reason == 'BACKUP_REAR_UNVERIFIED'


def test_forward_after_reverse_uses_selected_arc_until_it_loses_clearance(monkeypatch):
    import au516_nav.nav_core.navigator as navigator

    nav = LocalNavigator(V, P)
    nav.recovery.departure = (0., 0.)
    nav.recovery.departure_curvature = 1.0
    points = wall_ahead()
    info = {'front_clear': .30}
    monkeypatch.setattr(navigator, 'arc_free', lambda *_args, **_kw: .28)
    assert nav._continue_turn(points, .1, .30, info, (.02, 0., 0.)) == (1., .28)
    monkeypatch.setattr(navigator, 'arc_free', lambda *_args, **_kw: .05)
    assert nav._continue_turn(points, .1, .30, info, (.04, 0., 0.)) == (.1, .30)
    assert nav.recovery.departure_curvature is None


@pytest.mark.parametrize('wall_x,forward_arc,requested_speed,measured_speed,trigger', [
    (.81, 0., 0., 0., 'FORWARD_ARC_BLOCKED'),
    (.369, .87, .095, .0, 'FRONT_GUARD'),
    (.387, .87, .07, .12, 'FRONT_GUARD'),
])
def test_forward_stop_checks_for_recovery_before_sending_motion(
        monkeypatch, wall_x, forward_arc, requested_speed, measured_speed, trigger):
    nav = LocalNavigator(V, P)
    xy = (0., 0., 0.)
    grid = GridMap(np.zeros((80, 80)).ravel(), 80, 80, .025, -1., -1.)
    monkeypatch.setattr(nav, '_choose_arc', lambda *_: (-1.0, forward_arc))
    monkeypatch.setattr(nav, '_full_lock_arc', lambda *_: (None, None))
    monkeypatch.setattr(nav.ctrl, 'compute', lambda *args, **kwargs: (
        requested_speed, -requested_speed, -1.0,
    ))
    monkeypatch.setattr(nav.recovery, 'forward_options', lambda *_: (-1.0, forward_arc))
    scan = wall_ahead(wall_x)
    for _ in range(3):
        result = nav.step(scan, .1, pose=xy, gridmap=grid, odom_pose=xy,
                          recovery_map_fresh=True, measured_speed=measured_speed)
        assert result.state == 'BACKUP_WAIT' and result.v == 0.
        assert result.info['recovery_trigger'] == trigger
    result = nav.step(scan, .11, pose=xy, gridmap=grid, odom_pose=xy,
                      recovery_map_fresh=True, measured_speed=measured_speed)
    assert result.state == 'BACKUP' and result.v < 0.


def test_frontal_stop_remains_an_actual_stop_without_fresh_map(monkeypatch):
    nav = LocalNavigator(V, P)
    monkeypatch.setattr(nav, '_choose_arc', lambda *_: (-1.0, .87))
    monkeypatch.setattr(nav, '_full_lock_arc', lambda *_: (None, None))
    monkeypatch.setattr(nav.ctrl, 'compute', lambda *args, **kwargs: (.095, -.095, -1.0))
    result = nav.step(wall_ahead(.369), .1, odom_pose=(0., 0., 0.))
    assert result.v == result.omega == 0.
    assert result.info['reason'] == 'FRONT_GUARD'
    assert result.info['recovery_inhibit'] == 'POSE_OR_MAP_UNAVAILABLE'


def test_rearms_after_net_forward_progress_even_below_old_fixed_threshold():
    maneuver = ReverseRecovery()
    maneuver.departure = (0., 0.)
    maneuver.distance = .16
    maneuver.reset_if_progressed((.16, 0., 0.))
    assert not maneuver.start(1., (.16, 0., 0.))
    maneuver.reset_if_progressed((.32, 0., 0.))
    assert maneuver.start(1., (.32, 0., 0.))


def test_slow_reverse_reaches_distance_limit_even_after_five_seconds():
    maneuver = ReverseRecovery()
    maneuver.start(1., (0., 0., 0.))
    cloud = wall_ahead()
    x = 0.
    speeds = []
    for _ in range(100):
        output = maneuver.step(cloud, V, P, (x, 0., 0.), .1, lambda _: .08,
                               forward_allowed=False)
        speeds.append(output.speed)
        x += output.speed * .1
        if output.state == 'BACKUP_BLOCKED':
            break
    assert any(speed < 0. for speed in speeds[50:])
    assert output.reason == 'BACKUP_DISTANCE_LIMIT'
    assert .20 <= -x <= .204
    assert output.speed == 0.


def test_stalled_reverse_stops_after_prior_progress():
    maneuver = ReverseRecovery()
    maneuver.start(1., (0., 0., 0.))
    cloud = wall_ahead()
    assert step(maneuver, cloud, dt=.4).speed < 0.
    for i in range(1, 5):
        assert step(maneuver, cloud, (-i * .005, 0., 0.)).speed < 0.
    for _ in range(16):
        output = step(maneuver, cloud, (-.020, 0., 0.))
    assert output.reason == 'BACKUP_NO_ODOM_PROGRESS'
    assert output.speed == 0.


def test_reverse_counts_coasting_before_the_next_distance_check():
    maneuver = ReverseRecovery()
    maneuver.start(1., (0., 0., 0.))
    cloud = wall_ahead()
    assert step(maneuver, cloud, dt=.4).speed < 0.
    assert step(maneuver, cloud, (-.081, 0., 0.)).reason == 'BACKUP_RECHECK'
    assert step(maneuver, cloud, (-.087, 0., 0.)).speed == 0.
    assert step(maneuver, cloud, (-.090, 0., 0.)).speed == 0.
    assert maneuver.distance == pytest.approx(.090)


def test_reverse_aborts_if_robot_keeps_moving_while_commanded_to_stop():
    maneuver = ReverseRecovery()
    maneuver.start(1., (0., 0., 0.))
    cloud = wall_ahead()
    for i in range(1, 5):
        output = step(maneuver, cloud, (i * .011, 0., 0.))
        assert output.speed == 0.
    assert output.reason == 'BACKUP_FAILED_TO_SETTLE'
