"""Étape 8 : rejoue EXACTEMENT la logique proposée pour pico_bridge (deque, math seul) sur les événements enregistrés
(/cmd_vel -> cmd_cb, /odom -> integrate) et la compare à la version vectorisée de lib_synth.replay_odom."""
import math, time, collections
import numpy as np
from lib_synth import *


def interp(x, xs, ys):  # copie de pico_bridge.interp
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            f = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + f * (ys[i] - ys[i - 1])
    return ys[-1]


class Bridge:  # sous-ensemble de PicoBridge avec le correctif proposé
    def __init__(self, steer_delay=0.17):
        pairs = sorted(zip(CAL_RAD_OLD, CAL_US_OLD))
        self.cal = ([p[0] for p in pairs], [float(p[1]) for p in pairs])
        pairs = sorted(zip(ODO_US, ODO_RAD))
        self.odo_cal = ([float(p[0]) for p in pairs], [p[1] for p in pairs])
        self.steer_delay, self._steer_hist = steer_delay, collections.deque()
        self.L, self.max_steer, self.delta_cmd = 0.172, 0.3246, 0.0
        self.servo_min, self.servo_max = 1000, 2000
        self.x = self.y = self.yaw = 0.0

    def _odom_delta_now(self):
        pulse = int(round(max(self.servo_min, min(self.servo_max, interp(self.delta_cmd, self.cal[0], self.cal[1])))))
        return interp(float(pulse), self.odo_cal[0], self.odo_cal[1])

    def cmd_cb(self, t, v, w):
        if abs(v) >= 1e-3:
            d = math.atan(self.L * w / v)
            d = max(-self.max_steer, min(self.max_steer, d))
            self.delta_cmd = max(self.cal[0][0], min(self.cal[0][-1], d))
        d = self._odom_delta_now()
        h = self._steer_hist
        if not h or h[-1][1] != d:
            h.append((t, d))

    def _odom_delta(self, t):
        h = self._steer_hist
        if not h:
            return self._odom_delta_now()
        while len(h) >= 2 and h[1][0] <= t - self.steer_delay:
            h.popleft()
        return h[0][1]

    def integrate(self, t, v, dt):
        omega = v * math.tan(self._odom_delta(t)) / self.L
        self.x += v * math.cos(self.yaw + omega * dt / 2) * dt
        self.y += v * math.sin(self.yaw + omega * dt / 2) * dt
        self.yaw = math.atan2(math.sin(self.yaw + omega * dt), math.cos(self.yaw + omega * dt))
        return omega


r = load()
o, c = r['odom'], r['cmd']
ev = sorted([(t, 0, i) for i, t in enumerate(c[:, 0])] + [(t, 1, i) for i, t in enumerate(o[:, 0])])
B = Bridge()
W = np.zeros(len(o)); prev = None; tt = []
for t, kind, i in ev:
    if kind == 0:
        B.cmd_cb(t, c[i, 1], c[i, 2])
    else:
        dt = 0.02 if prev is None else t - prev
        prev = t
        a = time.perf_counter(); W[i] = B.integrate(t, o[i, 4], dt); tt.append(time.perf_counter() - a)
od = replay_odom(r, odo_us=ODO_US, odo_rad=ODO_RAD, delay=0.17)
dyaw = np.degrees(np.cumsum((W - od['w']) * np.r_[0.02, np.diff(o[:, 0])]))
print('écart de cap cumulé boucle « pico_bridge » / version vectorisée : final %.3f°, max %.3f° ; %.1f µs par integrate (PC), deque max %d' % (
    dyaw[-1], np.abs(dyaw).max(), 1e6 * np.median(tt), 0))
