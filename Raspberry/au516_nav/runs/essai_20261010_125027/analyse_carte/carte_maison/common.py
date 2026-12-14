"""Chargement de l'essai et préparation des scans (outil hors ligne)."""
import math
import os
import sys

import numpy as np

PKG = 'C:/Users/rmati/OneDrive/Cours 2026/Navigation autonome - Projet cursus/Gitoube/Au516/Raspberry/au516_nav'
RUN = PKG + '/runs/essai_20261010_125027'
OUT = 'C:/Users/rmati/AppData/Local/Temp/claude/s/269303975443/scratchpad/carte/carte_maison'
sys.path.insert(0, PKG)
sys.path.insert(0, OUT)

from au516_nav.runlog import load_run  # noqa: E402
import carte_maison as cm  # noqa: E402

_cache = {}


def load():
    if 'r' not in _cache:
        r = load_run(RUN)
        r['t_act'] = [e['t'] for e in r['events'] if e['type'] == 'activation'][0]
        _cache['r'] = r
    return _cache['r']


def odom_at(r, t):
    """Vitesse (v, w) de /odom interpolée aux instants t."""
    od = r['odom']
    v = np.interp(t, od[:, 0], od[:, 4])
    w = np.interp(t, od[:, 0], od[:, 5])
    return v, w


def prepare(r, rmin=0.15, rmax=6.0, deskew_order=0, w_source='odom', w_override=None, period=0.1):
    """Liste des points (base_link) de chaque scan, redressés si deskew_order != 0."""
    S = r['scans']
    n = S.shape[1]
    t = r['scan_t']
    v, w = odom_at(r, t - period / 2)
    if w_override is not None:
        w = w_override
    out = []
    for k in range(S.shape[0]):
        p, idx = cm.scan_to_base(S[k], r['amin'], r['inc'], rmin=rmin, rmax=rmax)
        if deskew_order:
            p = cm.deskew(p, idx, n, v[k], w[k], period=period, order=deskew_order)
        out.append(p)
    return out
