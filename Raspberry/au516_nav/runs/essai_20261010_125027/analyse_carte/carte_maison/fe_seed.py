"""Le cap suit-il l'amorce quand le champ est flou ? Amorce = odométrie avec gain de lacet 1,153."""
import numpy as np
from common import *
r = load(); t = r['scan_t']
pts = prepare(r, deskew_order=-1)
od = r['odom']; dt = np.diff(od[:, 0], prepend=od[0, 0])
yaw = np.cumsum(1.153 * od[:, 5] * dt)
x = np.cumsum(od[:, 4] * np.cos(yaw) * dt); y = np.cumsum(od[:, 4] * np.sin(yaw) * dt)
odo = np.column_stack([np.interp(t, od[:, 0], x), np.interp(t, od[:, 0], y), np.interp(t, od[:, 0], yaw)])
np.save('odom_corrigee.npy', odo)
for sig in [0.04, 0.10]:
    fe = cm.FrontEnd(sigma=sig)
    P = np.zeros((len(t), 3))
    for k in range(len(t)): P[k], _, _ = fe.step(k, pts[k], odo[k])
    np.savez('fe_sig%03d_odocorr.npz' % int(sig * 100), P=P)
np.savez('odom_corr.npz', P=odo)
