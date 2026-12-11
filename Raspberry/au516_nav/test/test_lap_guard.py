"""Le seuil devant bloque l'avance, sans annuler un recul vérifié."""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from au516_nav.nav_core.lap_guard import directional_speed, forward_stop_distance


def test_forward_stop_at_seven_centimeters_at_low_speed():
    assert directional_speed(.06, .06, .069) == (0., 'front_blocked')
    assert directional_speed(.06, .06, .07) == (.06, 'forward')
    assert directional_speed(.06, .06, None) == (0., 'front_wait')
    assert forward_stop_distance(.14) == pytest.approx(.105)


@pytest.mark.parametrize('front', [0., .02, None])
def test_reverse_uses_rear_permission_independently_of_front_obstacle(front):
    assert directional_speed(-.06, 0., front, True, .03) == (-.03, 'reverse')
    assert directional_speed(-.06, 0., front, True, 0.) == (0., 'rear_wait')
    assert directional_speed(.05, 0., front, True, .03) == (0., 'rear_wait')
    assert directional_speed(-.06, 0., front) == (0., 'reverse_unauthorized')
