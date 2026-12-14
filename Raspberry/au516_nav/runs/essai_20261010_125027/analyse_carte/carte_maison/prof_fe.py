import cProfile, pstats, numpy as np
from common import *
r = load(); t = r['scan_t']
pts = prepare(r, deskew_order=-1)
odo = r['odompose'][:, 1:4]
fe = cm.FrontEnd()
def go():
    for k in range(len(t)): fe.step(k, pts[k], odo[k])
cProfile.run('go()', 'prof.out')
p = pstats.Stats('prof.out'); p.sort_stats('cumtime').print_stats(14)
import time
a = time.perf_counter()
for k in range(len(t)): cm.scan_to_base(r['scans'][k], r['amin'], r['inc'])
print('scan_to_base ms', (time.perf_counter() - a) / len(t) * 1000)
