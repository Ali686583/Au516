#!/usr/bin/env python3
"""Banc d'essai en ligne de commande du navigateur AU516 sur le jumeau numérique.

Fait rouler le navigateur (nav_core/twin.run_twin) sur chaque combinaison (piste, largeur du couloir,
sens, graine) des pistes de nav_core/tracks.py, en parallèle, puis :
  - affiche un tableau par cas (piste, largeur, sens), un bilan par sens et le verdict du SEUIL 2 ;
  - écrit runs.csv (une ligne par essai), summary.csv (une ligne par cas) et resume.txt ;
  - trace une figure par (piste, largeur) : trajectoire de la graine 0 dans chaque sens (et, dans un
    fichier *_echec.png, celle du premier essai raté si ce n'est pas la graine 0), plus summary.png
    (taux de réussite par sens).

Exemples :
    python tools/bench_nav.py --quick
    python tools/bench_nav.py --full --label avant_correction
    python tools/bench_nav.py --kinds arc,pince --widths 0.40,0.45 --dirs H --seeds 10 \
        --set v_narrow=0.18 --set turnaround_max_cycles=12 --random-car

Sans dépendance ROS (numpy, PyYAML ; matplotlib seulement pour les figures).
"""

import argparse
import csv
import math
import os
import re
import sys
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import fields
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from au516_nav.nav_core import tracks, twin  # noqa: E402

DIRS = {'H': True, 'AH': False}  # sens -> cw (H = horaire, virages à droite)
DIR_NAMES = {'H': 'horaire', 'AH': 'anti-horaire'}
PRESETS = {
    'quick': dict(kinds=('arc', 'pince'), widths=(0.40, 0.50), seeds=2, laps=1, duration=120.0),
    'full': dict(
        kinds=('arc', 'carre', 'pince', 'varie', 'D'),
        widths=(0.40, 0.45, 0.50, 0.55),
        seeds=30,
        laps=3,
        duration=300.0,
    ),
}

# SEUIL 2 : critère d'acceptation, jugé sur chaque cas (piste, largeur >= 0,40 m, sens)
SEUIL_LARGEUR = 0.40  # m : les couloirs plus étroits sont hors critère
SEUIL_OK = 95.0  # % mini d'essais qui bouclent tous les tours
SEUIL_SANS_CONTACT = 95.0  # % mini d'essais sans toucher un mur
SEUIL_IMMOBILE = 15.0  # s : aucune immobilisation plus longue
PROCHE = 0.01  # m : dégagement en dessous duquel le point est marqué d'une croix sur les figures

RUN_FIELDS = (
    'kind', 'width', 'dir', 'seed', 'track', 'outcome', 't_end', 'laps', 'lap_times', 'reverses',
    'contacts', 'contact_time', 'min_clearance', 'max_idle', 'final_state', 'stop_cause',
    'nav_ms_moy', 'nav_ms_p99', 'nav_ms_max', 'n_events', 'wall_s',
)
SUMMARY_FIELDS = (
    'kind', 'width', 'dir', 'runs', 'pct_ok', 'pct_sans_contact', 'tours_med', 't_tour_med',
    'marches_arriere_par_tour_med', 'marches_arriere_med', 'degagement_min', 'degagement_med',
    'immobilisation_max', 'calc_p99_ms', 'calc_p99_ms_med', 'n_echecs', 'echec_frequent', 'seuil2',
)
HIST_KEYS = ('t', 'x', 'y', 'yaw', 'v', 'clearance')  # ce qui sert aux figures


# ---------------------------------------------------------------------------- réglages (--set)
def _convert(current, text):
    """Convertit `text` dans le type de la valeur actuelle du paramètre."""
    text = text.strip()
    if isinstance(current, bool):
        low = text.lower()
        if low in ('1', 'true', 'vrai', 'oui', 'yes', 'on'):
            return True
        if low in ('0', 'false', 'faux', 'non', 'no', 'off'):
            return False
        raise ValueError('booleen attendu (true/false)')
    if isinstance(current, int):
        return int(text)
    if isinstance(current, float):
        return float(text)
    if isinstance(current, tuple):
        vals = tuple(float(s) for s in text.strip('()[]').split(','))
        if len(vals) != len(current):
            raise ValueError('%d valeurs attendues, separees par des virgules' % len(current))
        return vals
    return type(current)(text)


def apply_overrides(veh, params, overrides):
    """Applique les réglages 'cle=valeur' à NavParams ou VehicleParams (préfixe nav. / vehicle.
    facultatif). Clé inconnue ou valeur inconvertible : ValueError."""
    for item in overrides:
        key, sep, text = str(item).partition('=')
        key = key.strip()
        if not sep or not key:
            raise ValueError("reglage '%s' : ecrire cle=valeur" % item)
        prefix, _, name = key.rpartition('.')
        targets = {'': (params, veh), 'nav': (params,), 'vehicle': (veh,), 'veh': (veh,)}.get(prefix)
        if targets is None:
            raise ValueError("reglage '%s' : prefixe inconnu (nav. ou vehicle.)" % key)
        for obj in targets:
            if name in {f.name for f in fields(obj)}:
                try:
                    setattr(obj, name, _convert(getattr(obj, name), text))
                except ValueError as exc:
                    raise ValueError("reglage '%s' : valeur '%s' refusee (%s)" % (key, text, exc))
                break
        else:
            raise ValueError("reglage '%s' : parametre inconnu de NavParams et VehicleParams" % key)
    return veh, params


def build_config(overrides=()):
    """(VehicleParams, NavParams) de config/nav.yaml, modifiés par les réglages --set."""
    veh, params = twin.load_config()
    return apply_overrides(veh, params, overrides)


# ---------------------------------------------------------------------------- un essai
def result_row(res):
    """Champs scalaires d'un TwinResult (colonnes de runs.csv)."""
    return {
        'track': res.track,
        'outcome': res.outcome,
        't_end': res.t_end,
        'laps': res.laps + 0.0,  # + 0.0 : jamais de -0.0 (voiture immobile en sens horaire)
        'lap_times': ';'.join('%g' % t for t in res.lap_times),  # instants de fin de chaque tour
        'reverses': res.reverses,
        'contacts': res.contacts,
        'contact_time': res.contact_time,
        'min_clearance': res.min_clearance,
        'max_idle': res.max_idle,
        'final_state': res.final_state,
        'stop_cause': res.stop_cause,
        'nav_ms_moy': res.nav_ms[0],
        'nav_ms_p99': res.nav_ms[1],
        'nav_ms_max': res.nav_ms[2],
        'n_events': len(res.events),
    }


def run_case(kind, width, cw, seed, laps=1, duration=120.0, idle_timeout=20.0, overrides=(),
             random_car=False, keep_hist=False):
    """Un essai du jumeau numérique sur make_track(kind, width, cw) avec la graine `seed`.

    Fonction de niveau module appelée dans les processus de calcul : elle ne reçoit que des
    arguments simples et reconstruit la piste et les réglages. Renvoie un dict de scalaires
    (colonnes RUN_FIELDS), plus 'hist' (tableaux numpy t, x, y, yaw, v, clearance) si keep_hist.
    Une exception pendant l'essai donne une ligne outcome='erreur' (le banc continue).
    """
    row = {'kind': kind, 'width': float(width), 'dir': 'H' if cw else 'AH', 'seed': int(seed)}
    t0 = time.perf_counter()
    try:
        veh, params = build_config(overrides)
        track = tracks.make_track(kind, width, cw)
        car = twin.CarModel.sample(np.random.default_rng(seed)) if random_car else None
        res = twin.run_twin(
            track, veh, params, duration=duration, laps=laps, seed=seed, car=car,
            idle_timeout=idle_timeout, keep_hist=keep_hist,
        )
    except Exception as exc:  # noqa: BLE001 - un essai en erreur ne doit pas arrêter le banc
        nan = float('nan')
        row.update(
            track='', outcome='erreur', t_end=nan, laps=nan, lap_times='', reverses=nan,
            contacts=nan, contact_time=nan, min_clearance=nan, max_idle=nan, final_state='',
            stop_cause=('%s: %s' % (type(exc).__name__, exc))[:160], nav_ms_moy=nan,
            nav_ms_p99=nan, nav_ms_max=nan, n_events=0,
        )
    else:
        row.update(result_row(res))
        if keep_hist:
            row['hist'] = {k: np.asarray(res.hist[k], dtype=float) for k in HIST_KEYS}
    row['wall_s'] = round(time.perf_counter() - t0, 2)
    return row


def is_failure(row):
    """Essai qui compte contre le SEUIL 2 : tours non bouclés, contact ou longue immobilisation."""
    return (
        row['outcome'] != 'ok' or not row['contacts'] == 0 or not row['max_idle'] <= SEUIL_IMMOBILE
    )


def failure_label(row):
    """Description courte d'un échec : issue / état final / cause du STOPPED (sans les compteurs)."""
    parts = [row['outcome'], row['final_state'] or '?']
    if row['stop_cause'] and (row['final_state'] == 'STOPPED' or row['outcome'] == 'erreur'):
        parts.append(re.sub(r'\s*\([^)]*\)', '', row['stop_cause']).strip())
    return ' / '.join(parts)


def lap_durations(row):
    """Durée (s) de chaque tour bouclé d'un essai (lap_times contient les instants cumulés)."""
    if not row['lap_times']:
        return []
    ends = [float(s) for s in str(row['lap_times']).split(';')]
    return [float(d) for d in np.diff([0.0] + ends)]


# ---------------------------------------------------------------------------- synthèse
def _stat(values, fn):
    """fn (np.median, np.min...) sur les valeurs finies ; NaN s'il n'y en a aucune."""
    a = np.asarray(list(values), dtype=float)
    a = a[np.isfinite(a)]
    return float(fn(a)) if a.size else float('nan')


def _ok(row):
    return row['outcome'] == 'ok'


def _clean(row):
    return row['contacts'] == 0


def _pct(rows, test):
    return 100.0 * sum(1 for r in rows if test(r)) / len(rows)


def _num(value, fmt, scale=1.0):
    return '-' if value is None or not math.isfinite(value) else fmt % (value * scale)


def gate_cases(rows):
    """Cas jugés par le SEUIL 2 : essais regroupés par (piste, largeur), les deux sens confondus.

    Renvoie une liste de dicts : kind, width, runs, pct_ok, pct_sans_contact, immobilisation_max,
    seuil2 ('PASSE', 'ECHEC', ou 'hors seuil' si le couloir fait moins de 0,40 m) et reasons
    (raisons de l'échec, avec le détail par sens).
    """
    cases = {}
    for r in rows:
        cases.setdefault((r['kind'], r['width']), []).append(r)
    out = []
    for (kind, width), rs in cases.items():
        by_dir = {}
        for r in rs:
            by_dir.setdefault(r['dir'], []).append(r)

        def detail(test):  # taux par sens, quand les deux sens ont été essayés
            if len(by_dir) < 2:
                return ''
            return ' [%s]' % ', '.join('%s %.0f %%' % (d, _pct(g, test)) for d, g in by_dir.items())

        case = {
            'kind': kind,
            'width': width,
            'runs': len(rs),
            'pct_ok': _pct(rs, _ok),
            'pct_sans_contact': _pct(rs, _clean),
            'immobilisation_max': _stat((r['max_idle'] for r in rs), np.max),
            'reasons': [],
        }
        if width < SEUIL_LARGEUR - 1e-9:
            case['seuil2'] = 'hors seuil'
        else:
            if case['pct_ok'] < SEUIL_OK - 1e-9:
                case['reasons'].append(
                    '%.0f %% reussis (< %.0f %%)%s' % (case['pct_ok'], SEUIL_OK, detail(_ok)))
            # une immobilisation inconnue (essai en erreur) compte comme un dépassement
            idle = [r for r in rs if not r['max_idle'] <= SEUIL_IMMOBILE]
            if idle:
                case['reasons'].append('%d essai(s) immobilise(s) plus de %.0f s (max %s)' % (
                    len(idle), SEUIL_IMMOBILE, _num(case['immobilisation_max'], '%.1f s')))
            if case['pct_sans_contact'] < SEUIL_SANS_CONTACT - 1e-9:
                case['reasons'].append('%.0f %% sans contact (< %.0f %%)%s' % (
                    case['pct_sans_contact'], SEUIL_SANS_CONTACT, detail(_clean)))
            case['seuil2'] = 'ECHEC' if case['reasons'] else 'PASSE'
        out.append(case)
    return out


def seuil2(rows):
    """Verdict du SEUIL 2 : chaque cas (piste, largeur >= 0,40 m) doit avoir >= 95 % d'essais
    réussis, >= 95 % d'essais sans contact et aucune immobilisation de plus de 15 s.

    Renvoie (tenu, [(nom du cas, [raisons])], nombre de cas jugés). Aucun cas jugé : non tenu.
    """
    judged = [c for c in gate_cases(rows) if c['seuil2'] != 'hors seuil']
    failing = [('%s %.2f' % (c['kind'], c['width']), c['reasons']) for c in judged if c['reasons']]
    return bool(judged) and not failing, failing, len(judged)


def summarise(rows):
    """Une ligne de synthèse par (piste, largeur, sens), dans l'ordre de première apparition."""
    verdict = {(c['kind'], c['width']): c['seuil2'] for c in gate_cases(rows)}
    cases = {}
    for r in rows:
        cases.setdefault((r['kind'], r['width'], r['dir']), []).append(r)
    out = []
    for (kind, width, sens), rs in cases.items():
        n = len(rs)
        fails = [failure_label(r) for r in rs if not _ok(r)]
        common = Counter(fails).most_common(1)
        # marches arrière par tour : seulement sur les essais qui ont bouclé au moins un tour
        rev_lap = [r['reverses'] / r['laps'] for r in rs if lap_durations(r) and r['laps'] > 0]
        out.append({
            'kind': kind,
            'width': width,
            'dir': sens,
            'runs': n,
            'pct_ok': _pct(rs, _ok),
            'pct_sans_contact': _pct(rs, _clean),
            'tours_med': _stat((r['laps'] for r in rs), np.median),
            't_tour_med': _stat((d for r in rs for d in lap_durations(r)), np.median),
            'marches_arriere_par_tour_med': _stat(rev_lap, np.median),
            'marches_arriere_med': _stat((r['reverses'] for r in rs), np.median),
            'degagement_min': _stat((r['min_clearance'] for r in rs), np.min),
            'degagement_med': _stat((r['min_clearance'] for r in rs), np.median),
            'immobilisation_max': _stat((r['max_idle'] for r in rs), np.max),
            'calc_p99_ms': _stat((r['nav_ms_p99'] for r in rs), np.max),  # pire essai
            'calc_p99_ms_med': _stat((r['nav_ms_p99'] for r in rs), np.median),
            'n_echecs': len(fails),
            'echec_frequent': '%s (%d/%d)' % (common[0][0], common[0][1], n) if common else '',
            'seuil2': verdict[(kind, width)],  # verdict du cas (piste, largeur), sens confondus
        })
    return out


def format_table(summary):
    """Tableau texte (ASCII) : une ligne par (piste, largeur, sens)."""
    head = ('piste', 'larg.', 'sens', 'essais', 'reussis', 's.contact', 'tours', 't/tour', 'm.arr/tour',
            'degag.min', 'degag.med', 'immob.max', 'calc.p99', 'echec le plus frequent')
    body = []
    for s in summary:
        body.append((
            s['kind'],
            '%.2f' % s['width'],
            s['dir'],
            '%d' % s['runs'],
            '%.0f %%' % s['pct_ok'],
            '%.0f %%' % s['pct_sans_contact'],
            _num(s['tours_med'], '%.2f'),
            _num(s['t_tour_med'], '%.1f s'),
            _num(s['marches_arriere_par_tour_med'], '%.1f'),
            _num(s['degagement_min'], '%.1f cm', 100.0),
            _num(s['degagement_med'], '%.1f cm', 100.0),
            _num(s['immobilisation_max'], '%.1f s'),
            _num(s['calc_p99_ms'], '%.1f ms'),
            s['echec_frequent'] or '-',
        ))
    widths = [max(len(row[k]) for row in [head] + body) for k in range(len(head))]
    left = (0, 2, len(head) - 1)  # colonnes de texte alignées à gauche

    def line(row):
        cells = [c.ljust(w) if k in left else c.rjust(w) for k, (c, w) in enumerate(zip(row, widths))]
        return '  '.join(cells).rstrip()

    return '\n'.join([line(head), '  '.join('-' * w for w in widths)] + [line(r) for r in body])


TABLE_LEGEND = (
    'reussis = essais qui bouclent tous les tours demandes ; s.contact = essais sans toucher un mur ;\n'
    'tours = mediane des tours parcourus ; t/tour = temps median des tours boucles ; m.arr/tour =\n'
    'marches arriere par tour, mediane des essais ayant boucle au moins un tour ; degag. = plus faible\n'
    'degagement reel carrosserie-mur de chaque essai (mini et mediane sur les essais) ; immob.max =\n'
    'plus longue immobilisation ; calc.p99 = 99e centile du temps de calcul du navigateur par scan\n'
    '(pire essai ; mesure sur ce PC pendant les calculs en parallele) ; echec = issue / etat final /\n'
    'cause du STOPPED (nombre d\'essais concernes / essais de la ligne).'
)


def format_by_direction(rows):
    lines = ['Bilan par sens :']
    for sens in DIRS:
        rs = [r for r in rows if r['dir'] == sens]
        if rs:
            lines.append(
                '  %-2s (%-12s) : %4d essais, %3.0f %% reussis, %3.0f %% sans contact, '
                'immobilisation max %s' % (
                    sens, DIR_NAMES[sens], len(rs), _pct(rs, _ok), _pct(rs, _clean),
                    _num(_stat((r['max_idle'] for r in rs), np.max), '%.1f s')))
    return '\n'.join(lines)


def format_gate(rows):
    ok, failing, n = seuil2(rows)
    lines = [
        'SEUIL 2 = pour chaque cas (piste, largeur >= %.2f m), les deux sens confondus : >= %.0f %% '
        'd\'essais reussis,\n          >= %.0f %% d\'essais sans contact, aucune immobilisation > %.0f s.'
        % (SEUIL_LARGEUR, SEUIL_OK, SEUIL_SANS_CONTACT, SEUIL_IMMOBILE)
    ]
    if n == 0:
        lines.append('SEUIL 2 : ECHEC (aucun cas de largeur >= %.2f m dans ce banc)' % SEUIL_LARGEUR)
    elif ok:
        lines.append('SEUIL 2 : PASSE (%d cas)' % n)
    else:
        lines.append('SEUIL 2 : ECHEC (%d cas sur %d ne tiennent pas le seuil)' % (len(failing), n))
        lines += ['  - %s : %s' % (name, ' ; '.join(reasons)) for name, reasons in failing]
    return '\n'.join(lines)


# ---------------------------------------------------------------------------- fichiers CSV
def write_csv(path, rows, names):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=names, extrasaction='ignore')
        w.writeheader()
        for r in rows:
            w.writerow({k: ('%.6g' % r[k] if isinstance(r[k], float) else r[k]) for k in names})


# ---------------------------------------------------------------------------- figures
BLEU, ORANGE, VERT, ROUGE = '#257de0', '#f47230', '#0aac23', '#dc3c3d'
ENCRE, ENCRE2 = '#191919', '#666666'


def _pyplot():
    import matplotlib

    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    return plt


def footprints(veh, x, y, yaw):
    """Contours fermés (N, 5, 2) de la carrosserie pour N poses (x, y, yaw) de l'essieu arrière."""
    x, y, yaw = (np.atleast_1d(np.asarray(a, dtype=float)) for a in (x, y, yaw))
    hw = veh.width / 2
    loc = np.array([[veh.front_overhang, hw], [-veh.rear_overhang, hw], [-veh.rear_overhang, -hw],
                    [veh.front_overhang, -hw], [veh.front_overhang, hw]])
    c, s = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
    px = x[:, None] + c * loc[None, :, 0] - s * loc[None, :, 1]
    py = y[:, None] + s * loc[None, :, 0] + c * loc[None, :, 1]
    return np.stack((px, py), axis=2)


def nearest_body_points(veh, segments, x, y, yaw, per_side=24):
    """Pour chaque pose, point du contour de la carrosserie le plus proche d'un mur (N, 2)."""
    seg = np.asarray(segments, dtype=float).reshape(-1, 4)
    a, ab = seg[:, :2], seg[:, 2:] - seg[:, :2]
    l2 = np.maximum((ab ** 2).sum(axis=1), 1e-12)
    s = np.linspace(0.0, 1.0, per_side, endpoint=False)[:, None]
    out = []
    for poly in footprints(veh, x, y, yaw):
        pts = np.concatenate([poly[k] + s * (poly[k + 1] - poly[k]) for k in range(4)])
        t = np.clip(((pts[:, None, :] - a[None]) * ab[None]).sum(axis=2) / l2[None], 0.0, 1.0)
        d = np.linalg.norm(pts[:, None, :] - (a[None] + t[..., None] * ab[None]), axis=2).min(axis=1)
        out.append(pts[int(np.argmin(d))])
    return np.asarray(out).reshape(-1, 2)


def _count(n, word):
    return '%d %s%s' % (n, word, 's' if n > 1 else '')


def draw_run(ax, veh, track, row):
    """Trace un essai (ligne de run_case avec 'hist') sur la piste `track`."""
    from matplotlib.collections import LineCollection
    from matplotlib.lines import Line2D

    seg = np.asarray(track.segments, dtype=float).reshape(-1, 2, 2)
    ax.add_collection(LineCollection(seg, colors='black', linewidths=1.6, capstyle='round', zorder=2))
    h = row['hist']
    t, x, y, yaw, v = h['t'], h['x'], h['y'], h['yaw'], h['v']
    sx, sy, syaw = track.start
    start_style = dict(linestyle='none', marker='o', markersize=8, markerfacecolor='white',
                       markeredgecolor=ENCRE, markeredgewidth=1.4)
    handles = [Line2D([], [], label='départ (flèche = sens de marche)', **start_style)]
    if t.size:
        # empreinte de la carrosserie environ toutes les secondes (trait fin gris)
        dt = float(np.median(np.diff(t))) if t.size > 1 else 0.1
        step = max(1, int(round(1.0 / max(dt, 1e-3))))
        ax.add_collection(LineCollection(footprints(veh, x[::step], y[::step], yaw[::step]),
                                         colors='0.6', linewidths=0.5, alpha=0.7, zorder=3))
        # trajectoire de l'essieu arrière, colorée par sens de marche
        xy = np.column_stack((np.r_[x[0], x], np.r_[y[0], y]))
        colors = [ORANGE if rev else BLEU for rev in v < -1e-3]
        ax.add_collection(LineCollection(np.stack((xy[:-1], xy[1:]), axis=1), colors=colors,
                                         linewidths=1.6, capstyle='round', zorder=4))
        # pose finale en gras : verte si les tours sont bouclés, rouge sinon
        final = VERT if row['outcome'] == 'ok' else ROUGE
        ax.add_collection(LineCollection(footprints(veh, x[-1], y[-1], yaw[-1]), colors=final,
                                         linewidths=2.4, zorder=6))
        cross = dict(linestyle='none', marker='x', color=ROUGE, markersize=7, markeredgewidth=1.6)
        near = h['clearance'] < PROCHE
        if near.any():  # croix sur le point de la carrosserie le plus proche du mur
            pts = nearest_body_points(veh, track.segments, x[near], y[near], yaw[near])
            pts = np.unique(np.round(pts / 0.005) * 0.005, axis=0)  # une seule croix par 5 mm
            ax.plot(pts[:, 0], pts[:, 1], zorder=7, **cross)
        handles += [
            Line2D([], [], color=BLEU, lw=1.6, label='marche avant (essieu arrière)'),
            Line2D([], [], color=ORANGE, lw=1.6, label='marche arrière'),
            Line2D([], [], color='0.6', lw=0.8, label='carrosserie, toutes les 1 s'),
            Line2D([], [], color=final, lw=2.4,
                   label='pose finale (%s)' % ('réussi' if row['outcome'] == 'ok' else 'échec')),
            Line2D([], [], label='dégagement < %.0f cm' % (100 * PROCHE), **cross),
        ]
    ax.plot([sx], [sy], zorder=8, **start_style)
    ax.annotate('', xy=(sx + 0.16 * math.cos(syaw), sy + 0.16 * math.sin(syaw)), xytext=(sx, sy),
                arrowprops=dict(arrowstyle='-|>', color=ENCRE, lw=1.4), zorder=8)
    # la légende tient dans l'îlot, là où il n'y a rien à lire
    ax.legend(handles=handles, loc='center', bbox_to_anchor=track.center, bbox_transform=ax.transData,
              fontsize=7.5, frameon=False, handlelength=1.6, labelcolor=ENCRE)
    x0, y0, x1, y1 = track.bounds
    ax.set_xlim(x0 - 0.08, x1 + 0.08)
    ax.set_ylim(y0 - 0.08, y1 + 0.08)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)', color=ENCRE2)
    ax.set_ylabel('y (m)', color=ENCRE2)
    ax.tick_params(colors=ENCRE2, labelsize=8)
    for side in ax.spines.values():
        side.set_color('0.8')
    sens = row['dir']
    if row['outcome'] == 'erreur':
        detail = 'erreur : %s' % row['stop_cause'][:60]
    else:
        detail = '%s, %.2f tour%s, %s arrière, %s, dégagement mini %.1f cm' % (
            row['outcome'], row['laps'], 's' if row['laps'] >= 2 else '',
            _count(int(row['reverses']), 'marche'), _count(int(row['contacts']), 'contact'),
            100 * row['min_clearance'],
        )
    ax.set_title('%s (%s), graine %d\n%s' % (sens, DIR_NAMES[sens], row['seed'], detail),
                 fontsize=9.5, color=ENCRE)


def plot_case(path, veh, kind, width, runs, title):
    """Figure d'un (piste, largeur) : un panneau par sens. runs : {sens: ligne avec 'hist' ou None}."""
    plt = _pyplot()
    x0, y0, x1, y1 = tracks.make_track(kind, width, True).bounds
    ratio = (y1 - y0 + 0.16) / (x1 - x0 + 0.16)  # axes à la même échelle : hauteur selon la piste
    fig, axes = plt.subplots(1, len(runs), figsize=(6.6 * len(runs), 5.9 * ratio + 1.4), squeeze=False,
                             layout='constrained')
    for ax, (sens, row) in zip(axes[0], runs.items()):
        if row is None:  # essai en erreur : pas de trajectoire
            ax.set_axis_off()
            ax.text(0.5, 0.5, '%s (%s) : pas de trajectoire\n(essai en erreur)' % (sens, DIR_NAMES[sens]),
                    ha='center', va='center', transform=ax.transAxes, color=ENCRE2)
            continue
        draw_run(ax, veh, tracks.make_track(kind, width, DIRS[sens]), row)
    fig.suptitle(title, fontsize=12, color=ENCRE)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_summary(path, summary, kinds, widths, dirs, title):
    """summary.png : pour chaque sens, carte pistes x largeurs du taux de réussite (%)."""
    plt = _pyplot()
    from matplotlib.colors import LinearSegmentedColormap

    # une seule teinte, du clair (0 %) au foncé (100 %) ; la valeur est écrite dans chaque case
    cmap = LinearSegmentedColormap.from_list('reussite', ['#eef5fe', '#9dc8f7', '#338ced', '#0e3d7e'])
    cmap.set_bad('0.92')
    rate = {(s['kind'], round(s['width'], 4), s['dir']): s['pct_ok'] for s in summary}
    fig, axes = plt.subplots(
        1, len(dirs), figsize=((1.9 + 1.0 * len(widths)) * len(dirs) + 1.2, 2.0 + 0.6 * len(kinds)),
        squeeze=False, layout='constrained',
    )
    im = None
    for ax, sens in zip(axes[0], dirs):
        grid = np.array([[rate.get((k, round(w, 4), sens), np.nan) for w in widths] for k in kinds])
        im = ax.imshow(np.ma.masked_invalid(grid), cmap=cmap, vmin=0.0, vmax=100.0, aspect='auto')
        for i in range(len(kinds)):
            for j in range(len(widths)):
                val = grid[i, j]
                ax.text(j, i, '-' if np.isnan(val) else '%.0f %%' % val, ha='center', va='center',
                        fontsize=10, color='white' if (not np.isnan(val) and val >= 55) else ENCRE)
        ax.set_xticks(range(len(widths)), ['%.2f' % w for w in widths])
        ax.set_yticks(range(len(kinds)), list(kinds))
        ax.set_xticks(np.arange(-0.5, len(widths)), minor=True)  # filets blancs entre les cases
        ax.set_yticks(np.arange(-0.5, len(kinds)), minor=True)
        ax.grid(which='minor', color='white', linewidth=2)
        ax.tick_params(which='both', length=0, colors=ENCRE2)
        for side in ax.spines.values():
            side.set_visible(False)
        ax.set_xlabel('largeur du couloir (m)', color=ENCRE2)
        ax.set_ylabel('piste', color=ENCRE2)
        ax.set_title('%s (%s)' % (sens, DIR_NAMES[sens]), fontsize=10, color=ENCRE)
    fig.suptitle(title, fontsize=11, color=ENCRE)
    bar = fig.colorbar(im, ax=list(axes[0]), shrink=0.85, pad=0.03)
    bar.set_label('essais réussis (%)', color=ENCRE2)
    bar.ax.tick_params(colors=ENCRE2)
    bar.outline.set_visible(False)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def width_tag(width):
    """0.4 -> '40cm', 0.425 -> '42.5cm' (noms de fichiers)."""
    return ('%.1f' % (100.0 * width)).rstrip('0').rstrip('.') + 'cm'


# ---------------------------------------------------------------------------- ligne de commande
def _csv_list(text):
    return [s.strip() for s in str(text).split(',') if s.strip()]


def build_parser():
    ap = argparse.ArgumentParser(
        description="Banc d'essai du navigateur AU516 sur le jumeau numerique (pistes etroites).",
        epilog='Sans --quick ni --full, les valeurs de --quick servent de base ; les options '
               'explicites remplacent toujours celles du prereglage.',
    )
    g = ap.add_mutually_exclusive_group()
    g.add_argument('--quick', action='store_true',
                   help='pistes arc,pince ; largeurs 0.40,0.50 ; 2 graines ; 1 tour ; 120 s')
    g.add_argument('--full', action='store_true',
                   help='pistes arc,carre,pince,varie,D ; largeurs 0.40,0.45,0.50,0.55 ; 30 graines ; '
                        '3 tours ; 300 s')
    ap.add_argument('--kinds', help='pistes, separees par des virgules (%s)' % ','.join(tracks.KINDS))
    ap.add_argument('--widths', help='largeurs du couloir en m, separees par des virgules')
    ap.add_argument('--dirs', default='H,AH', help='sens : H (horaire), AH (anti-horaire) ; defaut H,AH')
    ap.add_argument('--seeds', type=int, metavar='N', help='nombre de graines par cas (0 a N-1)')
    ap.add_argument('--laps', type=int, metavar='N', help='tours a boucler pour reussir')
    ap.add_argument('--duration', type=float, metavar='S', help='duree maximale simulee (s)')
    ap.add_argument('--idle-timeout', type=float, default=20.0, metavar='S',
                    help='s sans avancer avant de declarer la voiture immobilisee (defaut 20)')
    ap.add_argument('--set', dest='overrides', action='append', default=[], metavar='CLE=VALEUR',
                    help='remplace un champ de NavParams ou VehicleParams (repetable)')
    ap.add_argument('--random-car', action='store_true',
                    help='voiture tiree au hasard pour chaque graine (CarModel.sample)')
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 1) - 2), metavar='N',
                    help='processus de calcul en parallele (defaut : coeurs - 2)')
    ap.add_argument('--label', metavar='NOM', help='nom du banc (dossier de sortie, titres)')
    ap.add_argument('--out', metavar='DOSSIER', help='dossier de sortie (defaut doc/bench/<label ou date>)')
    ap.add_argument('--no-plots', action='store_true', help='ne pas tracer les figures')
    return ap


def resolve_options(args, ap):
    """Complète les options par le préréglage et les valide (ap.error si invalide)."""
    preset = PRESETS['full' if args.full else 'quick']
    opt = {
        'kinds': tuple(_csv_list(args.kinds)) if args.kinds else preset['kinds'],
        'seeds': args.seeds if args.seeds is not None else preset['seeds'],
        'laps': args.laps if args.laps is not None else preset['laps'],
        'duration': args.duration if args.duration is not None else preset['duration'],
    }
    names = {k.lower(): k for k in tracks.KINDS}
    try:
        opt['kinds'] = tuple(dict.fromkeys(names[k.lower()] for k in opt['kinds']))
    except KeyError as exc:
        ap.error('piste inconnue : %s (choix : %s)' % (exc.args[0], ', '.join(tracks.KINDS)))
    try:
        widths = [float(w) for w in _csv_list(args.widths)] if args.widths else list(preset['widths'])
    except ValueError:
        ap.error('--widths : largeurs en metres separees par des virgules, ex. 0.40,0.45')
    opt['widths'] = tuple(dict.fromkeys(widths))
    dirs = [d.upper() for d in _csv_list(args.dirs)]
    if not dirs or any(d not in DIRS for d in dirs):
        ap.error('--dirs : H et/ou AH, separes par une virgule')
    opt['dirs'] = tuple(d for d in DIRS if d in dirs)
    if not opt['kinds'] or not opt['widths']:
        ap.error('aucune piste ou aucune largeur a essayer')
    if any(not 0.25 <= w <= 3.0 for w in opt['widths']):
        ap.error('--widths : largeurs en metres (la voiture fait 0.20 m de large)')
    if opt['seeds'] < 1 or opt['laps'] < 1 or opt['duration'] <= 0 or args.idle_timeout <= 0:
        ap.error('--seeds, --laps, --duration et --idle-timeout doivent etre positifs')
    try:
        build_config(args.overrides)
    except ValueError as exc:
        ap.error('--set : %s' % exc)
    # Windows : un ProcessPoolExecutor ne dépasse pas 61 processus
    opt['jobs'] = max(1, min(args.jobs, 61) if sys.platform == 'win32' else args.jobs)
    return opt


def _progress(done, total, row, tag=''):
    text = '%-8s tours %5s  fin a %6s s' % (
        row['outcome'], _num(row['laps'], '%.2f'), _num(row['t_end'], '%.1f'))
    extra = failure_label(row).partition(' / ')[2] if row['outcome'] != 'ok' else ''
    print('[%s%*d/%d] %-6s %.2f %-2s graine %2d : %s%s' % (
        tag, len(str(total)), done, total, row['kind'], row['width'], row['dir'], row['seed'], text,
        '  (%s)' % extra if extra else ''), flush=True)


def _iter_results(executor, tasks):
    """Lance run_case sur chaque jeu d'arguments ; rend les lignes dès qu'elles sont prêtes."""
    if executor is None:
        for kw in tasks:
            yield run_case(**kw)
    else:
        for fut in as_completed([executor.submit(run_case, **kw) for kw in tasks]):
            yield fut.result()


def main(argv=None):
    ap = build_parser()
    args = ap.parse_args(argv)
    opt = resolve_options(args, ap)
    if hasattr(sys.stdout, 'reconfigure') and (sys.stdout.encoding or '').lower() not in ('utf-8', 'utf8'):
        sys.stdout.reconfigure(errors='replace')  # console Windows : jamais d'erreur d'encodage
    stamp = time.strftime('%Y%m%d_%H%M%S')
    label = re.sub(r'[^\w.-]+', '_', args.label) if args.label else ''
    name = label or stamp
    out_dir = Path(args.out) if args.out else ROOT / 'doc' / 'bench' / name
    out_dir.mkdir(parents=True, exist_ok=True)
    plots = not args.no_plots
    common = dict(laps=opt['laps'], duration=opt['duration'], idle_timeout=args.idle_timeout,
                  overrides=tuple(args.overrides), random_car=args.random_car)
    order, tasks = {}, []
    for kind in opt['kinds']:
        for width in opt['widths']:
            for sens in opt['dirs']:
                for seed in range(opt['seeds']):
                    order[(kind, width, sens, seed)] = len(tasks)
                    tasks.append(dict(kind=kind, width=width, cw=DIRS[sens], seed=seed,
                                      keep_hist=plots and seed == 0, **common))
    jobs = min(opt['jobs'], len(tasks))
    report = []

    def say(text=''):
        print(text, flush=True)
        report.append(text)

    say('Banc %s : %d essais = %d piste(s) x %d largeur(s) x %d sens x %d graine(s) ; %d tour(s), '
        '%.0f s max, %d processus' % (
            name, len(tasks), len(opt['kinds']), len(opt['widths']), len(opt['dirs']),
            opt['seeds'], opt['laps'], opt['duration'], jobs))
    say('  pistes %s ; largeurs %s m ; sens %s ; immobilisation declaree apres %.0f s%s%s' % (
        ','.join(opt['kinds']), ','.join('%.2f' % w for w in opt['widths']), ','.join(opt['dirs']),
        args.idle_timeout, ' ; voiture aleatoire' if args.random_car else '',
        ' ; reglages : ' + ' '.join(args.overrides) if args.overrides else ''))
    t_start = time.perf_counter()
    rows, hists, first_fail = [], {}, {}
    executor = ProcessPoolExecutor(max_workers=jobs) if jobs > 1 else None
    try:
        for row in _iter_results(executor, tasks):
            if 'hist' in row:
                hists[(row['kind'], row['width'], row['dir'], row['seed'])] = row
            rows.append(row)
            _progress(len(rows), len(tasks), row)
        rows.sort(key=lambda r: order[(r['kind'], r['width'], r['dir'], r['seed'])])
        # premier essai raté de chaque cas : rejoué avec son historique s'il n'a pas été gardé
        for r in rows:
            if is_failure(r) and r['outcome'] != 'erreur':
                first_fail.setdefault((r['kind'], r['width'], r['dir']), r)
        replay = [r for r in first_fail.values()
                  if plots and (r['kind'], r['width'], r['dir'], r['seed']) not in hists]
        if replay:
            print('Rejeu de %d essai(s) rate(s), pour les figures :' % len(replay), flush=True)
            again = [dict(kind=r['kind'], width=r['width'], cw=DIRS[r['dir']], seed=r['seed'],
                          keep_hist=True, **common) for r in replay]
            for k, row in enumerate(_iter_results(executor, again), 1):
                key = (row['kind'], row['width'], row['dir'], row['seed'])
                _progress(k, len(again), row, 'rejeu ')
                ref = first_fail[key[:3]]
                if 'hist' in row:
                    hists[key] = row
                if (row['outcome'], row['t_end'], row['laps']) != (ref['outcome'], ref['t_end'], ref['laps']):
                    say('ATTENTION : le rejeu de %s %.2f %s graine %d differe du premier passage '
                        '(%s, %s tour -> %s, %s tour) : simulation non deterministe ?' % (
                            key + (ref['outcome'], ref['laps'], row['outcome'], row['laps'])))
    finally:
        if executor is not None:
            executor.shutdown(wait=True, cancel_futures=True)
    elapsed = time.perf_counter() - t_start

    summary = summarise(rows)
    say()
    say(format_table(summary))
    say()
    say(TABLE_LEGEND)
    say()
    say(format_by_direction(rows))
    say()
    say(format_gate(rows))
    if opt['seeds'] < 20:
        say('  (indicatif : %d graine(s) par cas ; le seuil se juge sur --full, 30 graines et 3 tours)'
            % opt['seeds'])
    errors = [r for r in rows if r['outcome'] == 'erreur']
    if errors:
        say('ATTENTION : %d essai(s) en erreur ; le premier : %s' % (len(errors), errors[0]['stop_cause']))

    write_csv(out_dir / 'runs.csv', rows, RUN_FIELDS)
    write_csv(out_dir / 'summary.csv', summary, SUMMARY_FIELDS)
    figures = []
    if plots:
        veh, _ = build_config(args.overrides)
        for kind in opt['kinds']:
            for width in opt['widths']:
                base = '%s_%s' % (kind, width_tag(width))
                seed0 = {s: hists.get((kind, width, s, 0)) for s in opt['dirs']}
                if any(r is not None for r in seed0.values()):
                    plot_case(out_dir / (base + '.png'), veh, kind, width, seed0,
                              'Piste %s, couloir de %.2f m - %s' % (kind, width, name))
                    figures.append(base + '.png')
                # premier essai raté de chaque sens, quand ce n'est pas la graine 0 déjà tracée
                fails = {}
                for s in opt['dirs']:
                    r = first_fail.get((kind, width, s))
                    if r and r['seed'] != 0 and (kind, width, s, r['seed']) in hists:
                        fails[s] = hists[(kind, width, s, r['seed'])]
                if fails:
                    plot_case(out_dir / (base + '_echec.png'), veh, kind, width, fails,
                              'Piste %s, couloir de %.2f m : premier essai raté - %s' % (kind, width, name))
                    figures.append(base + '_echec.png')
        pl_t, pl_s = ('s' if opt['laps'] > 1 else ''), ('s' if opt['seeds'] > 1 else '')
        plot_summary(out_dir / 'summary.png', summary, opt['kinds'], opt['widths'], opt['dirs'],
                     'Essais réussis (%d tour%s bouclé%s), %d graine%s par case - %s' % (
                         opt['laps'], pl_t, pl_t, opt['seeds'], pl_s, name))
        figures.append('summary.png')
    say()
    say('Duree du banc : %.0f s. Resultats dans %s' % (elapsed, out_dir))
    say('  runs.csv, summary.csv, resume.txt' + (', %d figure(s) PNG' % len(figures) if figures else ''))
    with open(out_dir / 'resume.txt', 'w', encoding='utf-8') as f:
        f.write('python tools/bench_nav.py %s\n\n' % ' '.join(sys.argv[1:] if argv is None else argv))
        f.write('\n'.join(report) + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
