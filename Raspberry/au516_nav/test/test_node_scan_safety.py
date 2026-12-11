"""Exécute les vraies méthodes du nœud avec horloge/TF/publications simulées.

Extraction AST pour tester ces callbacks sans charger une installation ROS.
Cela ne remplace pas un lancement ROS 2 Jazzy avec QoS et TF réels.
"""
import ast
import math
import sys
from pathlib import Path
from types import SimpleNamespace as NS, MethodType
from dataclasses import replace
import json
import pytest

SHARE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SHARE))
from au516_nav.nav_core import VehicleParams, NavParams, LocalNavigator, DeadEndMemory, scan_to_points
from au516_nav.nav_core.scan_quality import ForwardScanHistory, ScanGate, coherent_scan


class ClockTime:
    def __init__(self, value=0):
        self.nanoseconds = round(value * 1e9)

    @classmethod
    def from_msg(cls, msg):
        return cls(msg)

    def __sub__(self, other):
        return ClockTime((self.nanoseconds - other.nanoseconds) * 1e-9)


def node():
    tree = ast.parse((SHARE/'au516_nav/local_navigator.py').read_text(encoding='utf-8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef))
    methods = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in
               ('scan_cb', 'watchdog', 'stop', 'enable_cb', 'lookup_pose', 'odom_motion_cb')]
    space = dict(math=math, json=json, Time=ClockTime, replace=replace,
                 LocalNavigator=LocalNavigator, coherent_scan=coherent_scan,
                 scan_to_points=scan_to_points, quat_to_yaw=lambda q: q.yaw,
                 tf2_ros=NS(LookupException=LookupError, ConnectivityException=ConnectionError,
                            ExtrapolationException=TimeoutError),
                 Twist=lambda: NS(linear=NS(x=0.), angular=NS(z=0.)), String=lambda **kw: NS(**kw))
    exec(compile(ast.Module(body=methods, type_ignores=[]), '<callbacks>', 'exec'), space)
    n = NS(veh=VehicleParams(), p=NavParams(), enabled=True, beam_stride=1,
           inf_is_free=True, min_coverage=.9, scan_gate=ScanGate(), forward_history=ForwardScanHistory(), last_scan_t=None,
           last_pose_frame=None, base_frame='base_link', map_frame='map', odom_frame='odom',
           use_map=True, gridmap=None, last_map_t=None, odom_motion=None, now=10., commands=[], states=[], diagnostics=[], outputs=[])
    n.memory = DeadEndMemory(.8)
    n.nav = LocalNavigator(n.veh, n.p, n.memory)
    n.get_clock = lambda: NS(now=lambda: ClockTime(n.now))
    n.get_logger = lambda: NS(warn=lambda *a, **k: None)
    n.cmd_pub = NS(publish=n.commands.append)
    n.state_pub = NS(publish=n.states.append)
    n.diagnostic_pub = NS(publish=n.diagnostics.append)
    n.tf_buffer = NS(lookup_transform=lambda *a: NS(transform=NS(
        translation=NS(x=.22, y=0.), rotation=NS(yaw=math.pi))))
    n.publish = lambda *a: n.outputs.append(a[0])
    for m in methods:
        setattr(n, m.name, MethodType(space[m.name], n))
    n.lookup_pose_with_tf = n.lookup_pose
    n.lookup_pose = lambda stamp: ('odom', (0., 0., 0.))
    return n


@pytest.mark.parametrize('lag,accepted', [(0.019, True), (0.051, False), (-0.001, False)])
def test_pose_fallback_is_bounded_and_never_uses_future_tf(lag, accepted):
    n = node()
    n.pose_fallback_max_age = .05

    def lookup(frame, _base, stamp):
        if frame == 'map':
            raise LookupError()
        if stamp.nanoseconds:
            raise TimeoutError()
        return NS(header=NS(stamp=10. - lag), transform=NS(
            translation=NS(x=1., y=2.), rotation=NS(yaw=0.)))

    n.tf_buffer.lookup_transform = lookup
    frame, pose = n.lookup_pose_with_tf(ClockTime(10.))
    assert (frame, pose) == (('odom', (1., 2., 0.)) if accepted else (None, None))


def scan(t=10., fill=math.inf):
    return NS(header=NS(stamp=t, frame_id='laser'), ranges=[fill]*720,
              angle_min=-math.pi, angle_max=math.pi-math.pi/360,
              angle_increment=math.pi/360, range_min=.05, range_max=12.)


def ready(n):
    for t in (10., 10.1, 10.2):
        n.now = t
        n.scan_cb(scan(t))
    assert n.outputs[-1].v > 0


@pytest.mark.parametrize('kind', ['nan', 'zero', 'empty', 'stale', 'frozen', 'blind', 'geometry', 'tf', 'pose'])
def test_bad_scan_stops_in_callback_and_resets_maneuver(kind):
    n = node()
    ready(n)
    n.nav.state, n.nav.phase_dist = 'TURN_REVERSE', .15
    n.now = 10.3
    m = scan(n.now)
    if kind == 'nan': m.ranges = [math.nan]*720
    if kind == 'zero': m.ranges = [0.]*720
    if kind == 'empty': m.ranges = []
    if kind == 'stale': m.header.stamp = 9.
    if kind == 'frozen': m.header.stamp = 10.2
    if kind == 'blind': m.ranges[:70] = m.ranges[-70:] = [math.nan]*70
    if kind == 'geometry': m.angle_increment = 0.
    if kind == 'tf':
        def fail(*a): raise LookupError()
        n.tf_buffer.lookup_transform = fail
    if kind == 'pose': n.lookup_pose = lambda t: (None, None)
    count = len(n.outputs)
    n.scan_cb(m)
    assert len(n.outputs) == count
    assert n.commands[-1].linear.x == n.commands[-1].angular.z == 0
    assert n.states[-1].data.startswith('SAFE_STOP:')
    assert n.nav.state == 'DRIVE' and n.nav.phase_dist == 0 and n.nav.ctrl.v == 0
    assert n.scan_gate.good == 0


def test_watchdog_stops_after_last_valid_scan_and_rearms():
    n = node()
    ready(n)
    n.now = 10.71
    n.watchdog()
    assert 'SCAN_STALE' in n.states[-1].data
    assert n.scan_gate.good == 0
    count = len(n.outputs)
    for t in (10.8, 10.9):
        n.now = t
        n.scan_cb(scan(t))
        assert len(n.outputs) == count
    n.now = 11.
    n.scan_cb(scan(11.))
    assert n.outputs[-1].v <= n.p.a_max * .1 + 1e-9


def test_watchdog_before_first_scan_and_disabled_mode():
    n = node()
    n.watchdog()
    assert 'SCAN_STALE' in n.states[-1].data
    n.enabled = False
    count = len(n.commands)
    n.watchdog()
    n.scan_cb(scan())
    assert len(n.commands) == count


def test_forward_guard_receives_fresh_measured_speed_from_odometry(monkeypatch):
    n = node()
    ready(n)
    speeds = []
    step = n.nav.step

    def capture(*args, **kwargs):
        speeds.append(kwargs['measured_speed'])
        return step(*args, **kwargs)

    monkeypatch.setattr(n.nav, 'step', capture)
    n.odom_motion_cb(NS(header=NS(stamp=10.22),
                        twist=NS(twist=NS(linear=NS(x=.12)))))
    n.now = 10.3
    n.scan_cb(scan(n.now))
    n.now = 10.5
    n.scan_cb(scan(n.now))
    assert speeds == [.12, 0.]
