"""Enregistreur d'essais (runlog) : pré-enregistrement, tranches, arrêt différé, essai coupé net."""
import json, os, sys, tempfile

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from au516_nav.runlog import RunLogger, load_run  # noqa: E402


def _feed(rec, clk, t_end):
    while clk[0] < t_end:
        t = clk[0]
        rec.add_scan(t, np.full(720, 1.0), -np.pi, np.pi / 360)
        rec.add('cmd', (t, 0.1, 0.0)); rec.add('slam', (t, t * 0.1, 0.0, 0.0))
        rec.add('odom', (t, t * 0.1, 0.0, 0.0, 0.1, 0.0))
        if rec.active:
            rec.add_debug(t, {'etat': 'DRIVE', 'calc_ms': 12.0})
        clk[0] = round(t + 0.1, 3); rec.tick()


def test_cycle_complet():
    with tempfile.TemporaryDirectory() as root:
        clk = [100.0]
        rec = RunLogger(root, pre_s=2.0, post_s=1.0, flush_s=1.0, clock=lambda: clk[0], log=lambda m: None)
        _feed(rec, clk, 105.0)  # 5 s d'attente : seules les 2 dernières sont gardées
        assert rec.start('test') is not None
        rec.event('activation')
        rec.add_map(clk[0], np.zeros(100), 10, 10, 0.05, 0.0, 0.0, 0.0)
        _feed(rec, clk, 108.0)
        rec.request_stop('test')
        _feed(rec, clk, 110.0)
        assert not rec.active
        d = os.path.join(root, os.listdir(root)[0])
        r = load_run(d)
        assert 55 <= len(r['scan_t']) <= 65, len(r['scan_t'])  # 2 s avant + 3 s + 1 s après, à 10 Hz
        assert r['scan_t'][0] >= 102.8 and r['scans'].shape[1] == 720
        assert len(r['slam']) == len(r['scan_t']) and len(r['debug']) >= 35 and r['maps']
        types = [e['type'] for e in r['events']]
        assert types[0] == 'debut_enregistrement' and types[-1] == 'fin_enregistrement'


def test_essai_coupe_net():
    """Coupure de courant : tranches déjà écrites lisibles, ligne JSON tronquée ignorée."""
    with tempfile.TemporaryDirectory() as root:
        clk = [0.0]
        rec = RunLogger(root, flush_s=1.0, clock=lambda: clk[0], log=lambda m: None)
        rec.start('test')
        _feed(rec, clk, 3.05)
        d = rec.dir
        rec._events.write('{"t": 3.1, "type": "etat", "et'); rec._events.flush()
        open(os.path.join(d, 'part_099.npz.tmp.npz'), 'wb').write(b'\x00' * 10)  # écriture interrompue
        r = load_run(d)  # sans close()
        assert len(r['scan_t']) >= 20 and r['events'][0]['type'] == 'debut_enregistrement'
        rec._events.close(); rec._debug.close()


def test_disque_plein():
    with tempfile.TemporaryDirectory() as root:
        rec = RunLogger(root, min_free_mb=1e12, log=lambda m: None)
        assert rec.start('test') is None and not rec.active
        _feed(rec, [0.0], 1.0)  # ne plante pas


if __name__ == '__main__':
    test_cycle_complet(); test_essai_coupe_net(); test_disque_plein(); print('ok')
