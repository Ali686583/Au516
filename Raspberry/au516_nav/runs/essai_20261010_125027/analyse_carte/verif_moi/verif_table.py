import sys, math
import numpy as np
sys.argv = [sys.argv[0], sys.argv[1]]
exec(open(r'C:/Users/rmati/AppData/Local/Temp/claude/s/269303975443/scratchpad/carte/verif_moi/lib_moi.py', encoding='utf-8').read())
# segments où le braquage commandé (retardé de 0,17 s) est constant et la voiture avance
res = {}
for target, nom in ((-0.2548, '2000us(-14.6)'), (0.3246, '1000us(+18.6)')):
    num = den = 0.0; n = 0
    for i in range(0, len(st) - 6, 3):
        t0, t1 = st[i], st[i + 6]
        tt = np.linspace(t0, t1, 12)
        if not np.all(np.abs(delta_at(tt - 0.17) - target) < 1e-3): continue
        m = (tw > t0) & (tw <= t1)
        idx = np.where(m)[0]
        if len(idx) < 5: continue
        ds = float(np.sum(vw[idx] * np.diff(tw[np.r_[idx[0]-1, idx]])))
        if ds < 0.06: continue          # marche avant seulement, au moins 6 cm
        th, k = icp(pts(i + 6), pts(i), th0=yaw_odom_rec(t0, t1))
        if not np.isfinite(th): continue
        num += th; den += ds; n += 1
    if den <= 0: print(nom, "pas de donnees"); continue
    k = num / den
    print(f'{nom}: {n} fenêtres, {den:.2f} m, braquage effectif {math.degrees(math.atan(k*L)):+.2f} deg (table {math.degrees(target):+.2f})')
