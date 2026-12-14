#!/usr/bin/env python3
"""Piste réelle pour le banc : essai enregistré (tools/record_run.py) -> grille d'occupation .npz.

Chaque scan est replacé sur la pose SLAM (interpolée à l'instant du scan) ; une case est un mur
si elle a été touchée par au moins --hits scans. La grille est relue par
nav_core.gridworld.load_track et sert de monde au jumeau (twin.run_twin).

    python tools/build_track.py data/essais/rec_essai4.npz data/pistes/piste_essai4.npz --png doc/bench/piste_essai4.png
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from au516_nav.nav_core.gridworld import GridWorld  # noqa: E402
from au516_nav.nav_core.params import VehicleParams  # noqa: E402


def build(rec, res=0.02, hits=3, r_max=3.0, r_min=0.12):
    d = np.load(rec)
    slam, scans, st = d['slam'], d['scans'], d['scan_t']
    amin, inc = float(d['amin']), float(d['inc'])
    veh = VehicleParams()
    keep = (st >= slam[0, 0]) & (st <= slam[-1, 0])
    yaw_u = np.unwrap(slam[:, 3])
    px = np.interp(st[keep], slam[:, 0], slam[:, 1])
    py = np.interp(st[keep], slam[:, 0], slam[:, 2])
    pyaw = np.interp(st[keep], slam[:, 0], yaw_u)
    ang = amin + inc * np.arange(scans.shape[1])
    xs, ys = [], []
    for r, x, y, th in zip(scans[keep], px, py, pyaw):
        ok = np.isfinite(r) & (r > r_min) & (r < r_max)
        a = ang[ok] + veh.laser_yaw + th
        lx = x + veh.laser_x * math.cos(th) - veh.laser_y * math.sin(th)
        ly = y + veh.laser_x * math.sin(th) + veh.laser_y * math.cos(th)
        xs.append(lx + r[ok] * np.cos(a))
        ys.append(ly + r[ok] * np.sin(a))
    xs, ys = np.concatenate(xs), np.concatenate(ys)
    x0, y0 = math.floor((xs.min() - 0.2) / res) * res, math.floor((ys.min() - 0.2) / res) * res
    w = int(math.ceil((xs.max() + 0.2 - x0) / res)); h = int(math.ceil((ys.max() + 0.2 - y0) / res))
    cnt = np.zeros((h, w), dtype=np.int32)
    np.add.at(cnt, (((ys - y0) / res).astype(int), ((xs - x0) / res).astype(int)), 1)
    traj = np.column_stack((px, py, pyaw))
    return GridWorld(cnt >= hits, res, x0, y0), traj


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('rec'); ap.add_argument('out')
    ap.add_argument('--res', type=float, default=0.02); ap.add_argument('--hits', type=int, default=3)
    ap.add_argument('--png')
    a = ap.parse_args()
    gw, traj = build(a.rec, a.res, a.hits)
    start = tuple(traj[0]); end = tuple(traj[-1])
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    gw.save(a.out, name=Path(a.out).stem, start=start, goal=(end[0], end[1], 0.15),
            traj=traj, stop_pose=np.asarray(end))
    print('grille %dx%d (%.2f m/case), %d cases occupées -> %s' % (gw.w, gw.h, gw.res, gw.occ.sum(), a.out))
    if a.png:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        x0, y0, x1, y1 = gw.bounds
        fig, ax = plt.subplots(figsize=(8, 8 * (y1 - y0) / (x1 - x0) + 0.5))
        ax.imshow(gw.occ, origin='lower', extent=(x0, x1, y0, y1), cmap='Greys')
        ax.plot(traj[:, 0], traj[:, 1], 'b-', lw=1, label='trajet réel (SLAM)')
        ax.plot(*traj[0, :2], 'go', label='départ'); ax.plot(*traj[-1, :2], 'rx', ms=10, label='arrêt')
        ax.set_aspect('equal'); ax.grid(alpha=.3); ax.legend(loc='best', fontsize=8); ax.set_title(Path(a.rec).name)
        Path(a.png).parent.mkdir(parents=True, exist_ok=True); fig.savefig(a.png, dpi=110, bbox_inches='tight')
        print('figure ->', a.png)


if __name__ == '__main__':
    main()
