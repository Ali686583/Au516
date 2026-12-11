"""Seuil frontal du superviseur d'essai à faible vitesse."""


FRONT_STOP_M = 0.07


def forward_stop_distance(speed):
    """Gardez une réserve de délai si l'avance dépasse 7 cm/s."""
    return FRONT_STOP_M + max(0.0, speed - .07) * .5


def directional_speed(speed, measured_speed, front, reverse_mode=False, rear_speed_limit=0.0):
    """Autorise une direction uniquement à partir de sa mesure pertinente."""
    if reverse_mode:
        if rear_speed_limit <= 0.0 or not -.061 <= speed < 0.0:
            return 0.0, 'rear_wait'
        return max(speed, -rear_speed_limit), 'reverse'
    if speed < 0.0:
        return 0.0, 'reverse_unauthorized'
    if front is None:
        return 0.0, 'front_wait'
    if front < forward_stop_distance(max(speed, measured_speed)):
        return 0.0, 'front_blocked'
    return speed, 'forward'
