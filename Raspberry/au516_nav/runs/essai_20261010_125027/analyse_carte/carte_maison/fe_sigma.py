"""Sensibilité du cap au flou du champ (analogue de correlation_search_space_smear_deviation)."""
import sys, numpy as np
from common import *
r = load(); t = r['scan_t']
pts = prepare(r, deskew_order=-1); odo = r['odompose'][:, 1:4]
for sig in [0.02, 0.04, 0.07, 0.10]:
    fe = cm.FrontEnd(sigma=sig)
    P = np.zeros((len(t), 3))
    for k in range(len(t)): P[k], _, _ = fe.step(k, pts[k], odo[k])
    np.savez('fe_sig%03d.npz' % int(sig * 100), P=P)
