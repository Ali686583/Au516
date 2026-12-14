"""Journal d'essai sur disque, sans ROS (testable sur PC) : utilisé par le nœud run_recorder.

Un essai = un dossier ``essai_AAAAMMJJ_HHMMSS/`` contenant :
  * ``part_000.npz``, ``part_001.npz``… : mesures par tranche (écrites toutes les ``flush_s`` s,
    par fichier temporaire puis renommage : une coupure d'alimentation ne perd que la tranche en cours).
    Clés compatibles avec ``tools/record_run.py`` (odom, wheel, cmd, slam, scans, scan_t, amin, inc)
    plus ``odompose`` (TF odom->base_link).
  * ``map_<t>.npz`` : cartes SLAM (au plus une toutes les ``map_every_s`` s, + la dernière à la fin).
  * ``events.jsonl`` : états du navigateur, activations, journaux /rosout (une ligne JSON, écrite tout de suite).
  * ``nav_debug.jsonl`` : décision du navigateur à chaque scan (état, consigne, temps de calcul, infos).
  * ``config/`` : copie des fichiers de réglage et empreinte du code embarqué.

Avant l'activation, les ``pre_s`` dernières secondes sont gardées en mémoire et versées dans l'essai.
"""
import collections, json, os, shutil, time

import numpy as np

SERIES = ('odom', 'wheel', 'cmd', 'slam', 'odompose', 'scanstamp')
# colonnes : odom 6, wheel/cmd 3, slam/odompose 4, scanstamp 4 (réception, horodatage d'en-tête,
# scan_time du pilote, horodatage de la dernière TF map->odom)
NCOLS = {'odom': 6, 'wheel': 3, 'cmd': 3, 'slam': 4, 'odompose': 4, 'scanstamp': 4}


class RunLogger:
    def __init__(self, root, pre_s=20.0, post_s=10.0, flush_s=20.0, map_every_s=5.0, min_free_mb=300.0,
                 config_files=(), code_dirs=(), clock=time.time, log=print):
        self.root = os.path.expanduser(root)
        self.pre_s, self.post_s, self.flush_s, self.map_every_s = pre_s, post_s, flush_s, map_every_s
        self.min_free_mb, self.config_files, self.code_dirs = min_free_mb, list(config_files), list(code_dirs)
        self.clock, self.log = clock, log
        self.dir = None  # dossier de l'essai en cours
        self.stop_at = None  # fin programmée (post-enregistrement après désactivation)
        self.pre = collections.deque()  # (t, genre, données) avant activation
        self.amin = self.inc = None
        self.last_map = None  # (t, données) dernière carte reçue
        self.map_t = -1e9
        self.n_runs = 0
        self._reset_buffers()

    # ------------------------------------------------------------------ état
    @property
    def active(self):
        return self.dir is not None

    def _reset_buffers(self):
        self.buf = {k: [] for k in SERIES}
        self.scans, self.scan_t = [], []
        self.debug_lines, self.part, self.last_flush = [], 0, self.clock()

    def start(self, reason):
        """Ouvre un nouvel essai (ou annule l'arrêt programmé si un essai est en cours)."""
        if self.active:
            self.stop_at = None
            return self.dir
        try:
            os.makedirs(self.root, exist_ok=True)
            free = shutil.disk_usage(self.root).free / 1e6
            if free < self.min_free_mb:
                self.log('enregistrement NON lancé : %.0f Mo libres seulement dans %s' % (free, self.root))
                return None
            name = time.strftime('essai_%Y%m%d_%H%M%S', time.localtime(self.clock()))
            d = os.path.join(self.root, name)
            k = 1
            while os.path.exists(d):
                d = os.path.join(self.root, '%s_%d' % (name, k)); k += 1
            os.makedirs(d)
        except OSError as e:
            self.log('enregistrement impossible : %s' % e)
            return None
        self.dir, self.stop_at, self.n_runs = d, None, self.n_runs + 1
        self._reset_buffers()
        self._events = open(os.path.join(d, 'events.jsonl'), 'a', encoding='utf-8', buffering=1)
        self._debug = open(os.path.join(d, 'nav_debug.jsonl'), 'a', encoding='utf-8')
        self._save_config()
        pre = list(self.pre); self.pre.clear()
        for t, kind, data in pre:  # pré-enregistrement versé dans l'essai
            self._add(t, kind, data)
        self.event('debut_enregistrement', raison=reason, pre_s=self.pre_s)
        if self.last_map is not None:
            self._write_map(*self.last_map)
        self.log('enregistrement : %s (%s)' % (d, reason))
        return d

    def request_stop(self, reason):
        """Arrêt après ``post_s`` s (la voiture finit de freiner, la carte se met à jour)."""
        if self.active and self.stop_at is None:
            self.stop_at = self.clock() + self.post_s
            self.event('fin_demandee', raison=reason)

    def tick(self):
        """À appeler régulièrement : écrit les tranches, termine l'essai à l'heure dite."""
        now = self.clock()
        if not self.active:
            while self.pre and self.pre[0][0] < now - self.pre_s:
                self.pre.popleft()
            return
        if now - self.last_flush >= self.flush_s:
            self.flush()
        if self.stop_at is not None and now >= self.stop_at:
            self.close('fin normale')

    def close(self, reason):
        if not self.active:
            return
        try:
            self.event('fin_enregistrement', raison=reason)
            self.flush()
            if self.last_map is not None and self.last_map[0] > self.map_t:
                self._write_map(*self.last_map)
            self._events.close(); self._debug.close()
            self.log('enregistrement terminé : %s (%d tranches)' % (self.dir, self.part))
        except Exception as e:  # ne jamais planter à l'arrêt
            self.log('fin d\'enregistrement incomplète : %s' % e)
        self.dir, self.stop_at = None, None

    # ------------------------------------------------------------------ entrées
    def add(self, kind, row, t=None):
        """kind : odom (t,x,y,yaw,v,w), wheel (t,l,r), cmd (t,v,w), slam / odompose (t,x,y,yaw)."""
        self._route(kind, tuple(float(v) for v in row))

    def add_scan(self, t, ranges, amin, inc):
        self.amin, self.inc = float(amin), float(inc)
        self._route('scan', (float(t), np.asarray(ranges, dtype=np.float32)))

    def add_debug(self, t, record):
        self._route('debug', (float(t), record))

    def add_map(self, t, grid, width, height, res, ox, oy, oyaw):
        data = dict(grid=np.asarray(grid, dtype=np.int8).reshape(height, width), res=res, ox=ox, oy=oy, oyaw=oyaw)
        self.last_map = (float(t), data)
        if self.active and t - self.map_t >= self.map_every_s:
            self._write_map(float(t), data)

    def event(self, kind, t=None, **fields):
        if not self.active:
            if kind in ('etat', 'journal'):
                self.pre.append((self.clock() if t is None else t, 'event', dict(type=kind, **fields)))
            return
        rec = dict(t=round(self.clock() if t is None else t, 3), type=kind, **fields)
        self._events.write(json.dumps(rec, ensure_ascii=False) + '\n')

    def _route(self, kind, data):
        if self.active:
            self._add(data[0], kind, data)
        else:
            self.pre.append((data[0], kind, data))

    def _add(self, t, kind, data):
        if kind == 'scan':
            self.scan_t.append(data[0]); self.scans.append(data[1])
        elif kind == 'debug':
            rec = dict(data[1]); rec['t'] = round(data[0], 3)
            self.debug_lines.append(json.dumps(rec, ensure_ascii=False))
        elif kind == 'event':
            self.event(data.pop('type'), t=t, **data)
        else:
            self.buf[kind].append(data)

    # ------------------------------------------------------------------ écriture
    def flush(self):
        if not self.active:
            return
        self.last_flush = self.clock()
        if self.debug_lines:
            self._debug.write('\n'.join(self.debug_lines) + '\n'); self._debug.flush()
            self.debug_lines = []
        if not self.scans and not any(self.buf.values()):
            return
        L = max((s.size for s in self.scans), default=0)
        S = np.full((len(self.scans), L), np.inf, dtype=np.float32)
        for i, s in enumerate(self.scans):
            S[i, :s.size] = s
        arrays = {k: np.array(v, dtype=float) for k, v in self.buf.items()}
        path = os.path.join(self.dir, 'part_%03d.npz' % self.part)
        tmp = path + '.tmp.npz'
        np.savez_compressed(tmp, scans=S, scan_t=np.array(self.scan_t, dtype=float),
                            amin=self.amin or 0.0, inc=self.inc or 0.0, **arrays)
        os.replace(tmp, path)
        self.part += 1
        self.buf = {k: [] for k in SERIES}
        self.scans, self.scan_t = [], []

    def _write_map(self, t, data):
        self.map_t = t
        path = os.path.join(self.dir, 'map_%.1f.npz' % t)
        tmp = path + '.tmp.npz'
        np.savez_compressed(tmp, t=t, **data)
        os.replace(tmp, path)

    def _save_config(self):
        d = os.path.join(self.dir, 'config')
        os.makedirs(d, exist_ok=True)
        for f in self.config_files:
            try:
                shutil.copy2(f, d)
            except OSError as e:
                self.log('copie de %s impossible : %s' % (f, e))
        try:  # empreinte du code embarqué : savoir quelle version a roulé
            import hashlib
            lines = []
            for root in self.code_dirs:
                for dirpath, _, files in sorted(os.walk(root)):
                    for name in sorted(files):
                        if name.endswith('.py'):
                            p = os.path.join(dirpath, name)
                            with open(p, 'rb') as fh:
                                lines.append('%s  %s' % (hashlib.sha1(fh.read()).hexdigest()[:12], os.path.relpath(p, root)))
            with open(os.path.join(d, 'code_sha1.txt'), 'w', encoding='utf-8') as fh:
                fh.write('\n'.join(lines) + '\n')
        except OSError as e:
            self.log('empreinte du code impossible : %s' % e)


def load_run(path):
    """Relit un essai : dict de tableaux fusionnés (clés record_run.py) + événements, décisions, cartes."""
    parts = sorted(f for f in os.listdir(path) if f.startswith('part_') and f.endswith('.npz') and '.tmp' not in f)
    out = {k: [] for k in SERIES + ('scans', 'scan_t')}
    amin = inc = 0.0
    for f in parts:
        d = np.load(os.path.join(path, f))
        for k in SERIES + ('scan_t',):
            if k in d.files and d[k].size:  # anciens essais : pas de scanstamp
                out[k].append(d[k].reshape(-1, d[k].shape[-1]) if k != 'scan_t' else d[k])
        if d['scans'].size:
            out['scans'].append(d['scans'])
        amin, inc = float(d['amin']), float(d['inc'])
    res = {}
    for k in SERIES:
        res[k] = np.vstack(out[k]) if out[k] else np.zeros((0, NCOLS[k]))
    L = max((s.shape[1] for s in out['scans']), default=0)
    res['scans'] = np.vstack([np.pad(s, ((0, 0), (0, L - s.shape[1])), constant_values=np.inf) for s in out['scans']]) \
        if out['scans'] else np.zeros((0, 0), np.float32)
    res['scan_t'] = np.concatenate(out['scan_t']) if out['scan_t'] else np.zeros(0)
    res['amin'], res['inc'] = amin, inc

    def jl(name):
        p = os.path.join(path, name)
        if not os.path.exists(p):
            return []
        rows = []
        with open(p, encoding='utf-8') as fh:
            for line in fh:
                try:
                    rows.append(json.loads(line))
                except ValueError:  # dernière ligne coupée par une coupure de courant
                    pass
        return rows
    res['events'], res['debug'] = jl('events.jsonl'), jl('nav_debug.jsonl')
    res['maps'] = [os.path.join(path, f) for f in sorted(os.listdir(path), key=lambda f: float(f[4:-4]) if f.startswith('map_') and f.endswith('.npz') and '.tmp' not in f else 0)
                   if f.startswith('map_') and f.endswith('.npz') and '.tmp' not in f]
    return res
