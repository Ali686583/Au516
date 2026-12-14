"""Analyse d'un essai enregistré par run_recorder (dossier essai_AAAAMMJJ_HHMMSS).

Usage (sur le PC, sans ROS) :
    python tools/analyse_run.py runs/essai_20261212_101500          # résumé + analyse.png dans le dossier
    python tools/analyse_run.py runs                                  # le plus récent du dossier
    python tools/analyse_run.py runs/essai_... --npz essai.npz        # fichier pour replay_rec.py / build_track.py

Récupérer les essais du Pi (PC sur le WiFi Raspi_5) :
    scp -r pi@192.168.5.1:~/au516_runs ./runs
"""
import argparse, collections, math, os, sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from au516_nav.runlog import load_run  # noqa: E402
from au516_nav.nav_core.params import VehicleParams, NavParams, update_dataclass  # noqa: E402
from au516_nav.nav_core.geometry import scan_to_points  # noqa: E402


def load_params(run_dir):
    veh, p = VehicleParams(), NavParams()
    f = os.path.join(run_dir, 'config', 'nav.yaml')
    if os.path.exists(f):
        try:
            import yaml
            with open(f, encoding='utf-8') as fh:
                y = yaml.safe_load(fh)
            ros = y.get('local_navigator', {}).get('ros__parameters', {})
            update_dataclass(veh, ros.get('vehicle', {}))
            update_dataclass(p, ros.get('nav', {}))
        except Exception as e:
            print('(réglages de l essai non relus : %s ; valeurs par défaut)' % e)
    return veh, p


def body_clearance(points, veh):
    """Distance obstacle -> carrosserie (rectangle), points dans base_link."""
    if points.shape[0] == 0:
        return float('inf')
    x, y = points[:, 0], points[:, 1]
    ex = np.maximum(np.maximum(-veh.rear_overhang - x, x - veh.front_overhang), 0)
    ey = np.maximum(np.abs(y) - veh.width / 2, 0)
    return float(np.hypot(ex, ey).min())


def longest_within(t, x, y, radius):
    """Plus longue durée passée dans un disque de `radius` (immobilité, piétinement)."""
    best, at, i = 0.0, None, 0
    for j in range(len(t)):
        while math.hypot(x[j] - x[i], y[j] - y[i]) > radius and i < j:
            i += 1
            # on recule le début tant que le point j sort du disque centré sur le début
        if t[j] - t[i] > best:
            best, at = t[j] - t[i], (t[i], x[i], y[i])
    return best, at


def segments(mask, t):
    """Intervalles [t0, t1] où mask est vrai."""
    out, start = [], None
    for k, m in enumerate(mask):
        if m and start is None:
            start = t[k]
        if not m and start is not None:
            out.append((start, t[k])); start = None
    if start is not None:
        out.append((start, t[-1]))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('path')
    ap.add_argument('--npz', help='écrit un .npz fusionné au format record_run.py')
    ap.add_argument('--no-plot', action='store_true')
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding='utf-8', errors='replace')
    except AttributeError:
        pass
    d = a.path
    if not any(f.startswith('part_') for f in os.listdir(d)):
        runs = sorted(f for f in os.listdir(d) if f.startswith('essai_'))
        if not runs:
            sys.exit('aucun essai dans %s' % d)
        d = os.path.join(d, runs[-1])
    r = load_run(d)
    veh, p = load_params(d)
    lines = []
    say = lambda s='': (lines.append(s), print(s))

    ev, dbg = r['events'], r['debug']
    T = [x for x in (r['scan_t'][:1], r['odom'][:1, 0], r['cmd'][:1, 0]) if len(x)]
    if not T:
        sys.exit('essai vide : %s' % d)
    t0 = min(float(x[0]) for x in T)
    act = [e['t'] for e in ev if e['type'] in ('activation', 'debut_enregistrement')]
    t_on = next((e['t'] for e in ev if e['type'] == 'activation'), act[0] if act else t0)
    t_off = next((e['t'] for e in ev if e['type'] == 'desactivation' and e['t'] > t_on), float('inf'))
    rel = lambda t: t - t_on
    inside = lambda t: (t >= t_on) & (t <= t_off)  # analyse limitée à la navigation active
    say('ESSAI %s' % os.path.basename(os.path.normpath(d)))
    say('  durée enregistrée %.1f s (dont %.1f s avant activation), %d scans, %d décisions, %d cartes'
        % (r['scan_t'][-1] - t0 if len(r['scan_t']) else 0, max(0.0, t_on - t0), len(r['scan_t']), len(dbg), len(r['maps'])))
    code = os.path.join(d, 'config', 'code_sha1.txt')
    if os.path.exists(code):
        with open(code) as fh:
            planner = [l.split()[0] for l in fh if l.strip().endswith('planner.py')]
        say('  empreinte planner.py : %s' % (planner[0] if planner else '?'))
    for e in ev:
        if e['type'] in ('activation', 'desactivation', 'fin_demandee', 'fin_enregistrement'):
            say('  t%+7.1f s  %s %s' % (rel(e['t']), e['type'], e.get('raison', '')))

    # ---- états du navigateur
    if dbg:
        td = np.array([x['t'] for x in dbg])
        st = [str(x.get('etat', '?')).split(':')[0].split(' ')[0] for x in dbg]
        dur = collections.Counter()
        for k in range(len(dbg) - 1):
            dur[st[k]] += min(td[k + 1] - td[k], 0.5)
        say('\nTEMPS PAR ÉTAT : ' + ', '.join('%s %.0f s' % kv for kv in dur.most_common()))
        calc = np.array([x.get('calc_ms', np.nan) for x in dbg], float)
        calc = calc[np.isfinite(calc)]
        if calc.size:
            say('CALCUL DU NAVIGATEUR : médiane %.0f ms, 95%% %.0f ms, max %.0f ms ; %d scans > 100 ms'
                % (np.median(calc), np.percentile(calc, 95), calc.max(), int((calc > 100).sum())))
        frames = [x.get('repere') for x in dbg]
        sw = [(td[k], frames[k - 1], frames[k]) for k in range(1, len(frames)) if frames[k] != frames[k - 1]]
        n_odom = sum(1 for f in frames if f != 'map')
        say('POSE : %d changements de repère, %.0f s sans pose SLAM' % (len(sw), n_odom * 0.1))
        for t, a_, b_ in sw[:10]:
            say('  t%+7.1f s  %s -> %s' % (rel(t), a_, b_))
        for key in ('relax', 'creep', 'corner', 'stuck'):
            n = sum(1 for x in dbg if x.get(key))
            if n:
                say('  %s actif sur %d scans' % (key, n))
    # ---- marche arrière, immobilité
    c = r['cmd']
    if len(c):
        on = inside(c[:, 0])
        rev = segments((c[:, 1] < -1e-3) & on, c[:, 0])
        say('\nMARCHE ARRIÈRE : %d reculs, %.0f s au total, le plus long %.1f s'
            % (len(rev), sum(b - a_ for a_, b in rev), max((b - a_ for a_, b in rev), default=0)))
    P = r['slam'] if len(r['slam']) > 10 else r['odompose']
    if len(P):
        Q = P[inside(P[:, 0])]
        if len(Q) > 1:
            dist = float(np.hypot(np.diff(Q[:, 1]), np.diff(Q[:, 2])).sum())
            imm, at = longest_within(Q[:, 0], Q[:, 1], Q[:, 2], 0.03)
            pie, at2 = longest_within(Q[:, 0], Q[:, 1], Q[:, 2], 0.25)
            say('PARCOURS : %.1f m ; immobile au plus %.1f s (t%+.0f s, x=%.2f y=%.2f) ; '
                'piétinement (disque 25 cm) au plus %.0f s (t%+.0f s)'
                % (dist, imm, rel(at[0]) if at else 0, at[1] if at else 0, at[2] if at else 0, pie, rel(at2[0]) if at2 else 0))
    # ---- distance aux obstacles
    clr = np.full(len(r['scan_t']), np.inf)
    for k in range(len(r['scan_t'])):
        pts = scan_to_points(r['scans'][k], r['amin'], r['inc'], 0.05, 12.0, veh)
        clr[k] = body_clearance(pts, veh)
    m = inside(r['scan_t'])
    if m.any():
        k = int(np.argmin(np.where(m, clr, np.inf)))
        say('OBSTACLE LE PLUS PROCHE de la carrosserie : %.3f m à t%+.1f s ; %d scans à moins de 1 cm'
            % (clr[k], rel(r['scan_t'][k]), int(((clr < 0.01) & m).sum())))
    gaps = np.diff(r['scan_t'])
    if gaps.size:
        say('SCANS : période médiane %.0f ms, %d trous > 0,3 s (max %.1f s)'
            % (1e3 * np.median(gaps), int((gaps > 0.3).sum()), gaps.max()))
    # ---- journaux
    warn = [e for e in ev if e['type'] == 'journal' and e.get('niveau') in ('WARN', 'ERROR', 'FATAL')]
    if warn:
        cnt = collections.Counter('%s %s: %s' % (e['niveau'], e['noeud'], e['msg'][:90]) for e in warn)
        say('\nAVERTISSEMENTS (%d) :' % len(warn))
        for msg, n in cnt.most_common(15):
            say('  %4d x %s' % (n, msg))
    stops = [e for e in ev if e['type'] == 'etat' and str(e.get('etat', '')).startswith('SAFE_STOP')]
    for e in stops[:10]:
        say('  t%+7.1f s  %s' % (rel(e['t']), e['etat']))

    with open(os.path.join(d, 'resume.txt'), 'w', encoding='utf-8') as fh:
        fh.write('\n'.join(lines) + '\n')
    if a.npz:
        np.savez_compressed(a.npz, odom=r['odom'], wheel=r['wheel'], cmd=r['cmd'], slam=r['slam'],
                            scans=r['scans'], scan_t=r['scan_t'], amin=r['amin'], inc=r['inc'])
        print('-> %s' % a.npz)
    if not a.no_plot:
        plot(d, r, dbg, clr, t_on, P)


def plot(d, r, dbg, clr, t_on, P):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(15, 8))
    ax = fig.add_subplot(1, 2, 1)
    if r['maps']:
        g = np.load(r['maps'][-1])
        grid, res = g['grid'], float(g['res'])
        img = np.where(grid < 0, 0.75, np.where(grid > 50, 0.0, 1.0))
        if abs(float(g['oyaw'])) < 1e-3:
            ax.imshow(img, cmap='gray', origin='lower', vmin=0, vmax=1,
                      extent=(float(g['ox']), float(g['ox']) + grid.shape[1] * res, float(g['oy']), float(g['oy']) + grid.shape[0] * res))
    if len(P):
        sc = ax.scatter(P[:, 1], P[:, 2], c=P[:, 0] - t_on, s=2, cmap='viridis')
        fig.colorbar(sc, ax=ax, label='t (s) depuis activation')
        c = r['cmd']
        if len(c):
            rv = np.interp(P[:, 0], c[:, 0], c[:, 1]) < -1e-3
            ax.plot(P[rv, 1], P[rv, 2], 'r.', ms=2, label='marche arrière')
        ax.plot(P[0, 1], P[0, 2], 'go', label='début')
        ax.legend(loc='upper right', fontsize=8)
        if len(P) > 1:
            pad = 0.4
            ax.set_xlim(P[:, 1].min() - pad, P[:, 1].max() + pad); ax.set_ylim(P[:, 2].min() - pad, P[:, 2].max() + pad)
    ax.set_aspect('equal'); ax.set_title(os.path.basename(os.path.normpath(d)))
    axs = [fig.add_subplot(4, 2, k) for k in (2, 4, 6, 8)]
    c = r['cmd']
    if len(c):
        axs[0].step(c[:, 0] - t_on, c[:, 1], where='post', lw=0.7, label='consigne v')
    if len(r['odom']):
        axs[0].plot(r['odom'][:, 0] - t_on, r['odom'][:, 4], lw=0.7, label='v mesurée (codeurs)')
    axs[0].axhline(0, color='k', lw=0.5); axs[0].legend(fontsize=7); axs[0].set_ylabel('m/s')
    axs[1].plot(r['scan_t'] - t_on, np.minimum(clr, 0.3), lw=0.7); axs[1].set_ylabel('dégagement (m)')
    axs[1].axhline(0.01, color='r', lw=0.5)
    if dbg:
        td = np.array([x['t'] for x in dbg]) - t_on
        axs[2].plot(td, [x.get('calc_ms', np.nan) for x in dbg], lw=0.7); axs[2].set_ylabel('calcul (ms)')
        st = [str(x.get('etat', '?')).split(':')[0].split(' ')[0] for x in dbg]
        names = sorted(set(st)); idx = [names.index(s) for s in st]
        axs[3].scatter(td, idx, s=1); axs[3].set_yticks(range(len(names))); axs[3].set_yticklabels(names, fontsize=6)
    axs[3].set_xlabel('t (s) depuis activation')
    for x in axs:
        x.axvline(0, color='g', lw=0.5)
    fig.tight_layout()
    out = os.path.join(d, 'analyse.png')
    fig.savefig(out, dpi=90)
    print('-> %s' % out)


if __name__ == '__main__':
    main()
