"""Calibration PC -> Pi : rejoue le navigateur (nav_core) sur l'essai et compare son temps de calcul
à calc_ms mesuré SUR LE PI pendant l'essai (nav_debug.jsonl). Mono-thread BLAS."""
import sys, time, copy, numpy as np
from common import *
sys.path.insert(0, PKG + '/tools')
r = load()
np.savez('rec_tmp.npz', scan_t=r['scan_t'], scans=r['scans'], amin=r['amin'], inc=r['inc'], cmd=r['cmd'],
         slam=r['slam'], odom=r['odom'], wheel=r['wheel'])
import replay_rec as rr
times = []
orig = rr.LocalNavigator.step
def timed(self, *a, **k):
    t0 = time.perf_counter(); out = orig(self, *a, **k); times.append(time.perf_counter() - t0); return out
rr.LocalNavigator.step = timed
rec = rr.Recording(rr.Path('rec_tmp.npz'))
veh0, p0 = rr.twin.load_config()
res = rr.replay(rec, copy.deepcopy(veh0), copy.deepcopy(p0), None, None, True)
pc = np.array(times) * 1000
pi = np.array([d['calc_ms'] for d in r['debug']])
print('navigateur PC : med %.2f ms p95 %.2f (n=%d) ; Pi (essai) : med %.1f ms p95 %.1f (n=%d) ; rapport des médianes %.1f' % (
    np.median(pc), np.percentile(pc, 95), pc.size, np.median(pi), np.percentile(pi, 95), pi.size, np.median(pi) / np.median(pc)))
os.remove('rec_tmp.npz')
