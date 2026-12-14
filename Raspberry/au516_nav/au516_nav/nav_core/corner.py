"""Recherche de manœuvre complète pour sortir d'un virage où la voiture piétine.

Appelée par PlanNavigator quand la voiture reste plus de plan_stall_time s dans un disque de
25 cm (elle manœuvre sans avancer). A* sur des arcs avant/arrière (repère voiture), dans le champ
de distance local (scan + angle mort arrière bloqué sauf cases connues libres), jusqu'à une pose
qui a franchi le virage : chemin restant (champ de guidage) diminué de plan_stall_gain m et cap
aligné à 30° près sur la direction du chemin. Coût = longueur + pénalité par changement de sens :
la suite avant/arrière la plus courte, décidée en entier au lieu de coup par coup.

Résultat : liste de mouvements (sens, braquage, longueur) exécutés par PlanNavigator, chacun
revérifié sur le scan avant et pendant le mouvement.
"""

import heapq
import math
import time

import numpy as np

from .planner import footprint_samples


class CornerSearch:
    def __init__(self, veh, params):
        self.veh, self.p = veh, params
        fp = footprint_samples(veh, step=0.04)
        self.fx, self.fy = fp[:, 0], fp[:, 1]
        dl, dr = veh.steer_limit(1), veh.steer_limit(-1)
        prims = [(1, d, 0.08) for d in (-dr, -dr / 2, 0.0, dl / 2, dl)]
        prims += [(-1, d, 0.06) for d in (-dr, -dr / 2, 0.0, dl / 2, dl)]
        self.prims = []
        for gear, d, L in prims:
            k = math.tan(d) / veh.wheelbase
            n = 4
            s = gear * L * np.arange(1, n + 1) / n
            th = k * s
            if abs(k) < 1e-9:
                dx, dy = s, np.zeros(n)
            else:
                dx, dy = np.sin(th) / k, (1 - np.cos(th)) / k
            self.prims.append((gear, d, L, dx, dy, th))
        M = len(self.prims)
        DX = np.array([pr[3] for pr in self.prims])
        DY = np.array([pr[4] for pr in self.prims])
        TH = np.array([pr[5] for pr in self.prims])
        ct, st = np.cos(TH)[:, :, None], np.sin(TH)[:, :, None]
        self.OX = (DX[:, :, None] + ct * self.fx - st * self.fy).reshape(M, -1)
        self.OY = (DY[:, :, None] + st * self.fx + ct * self.fy).reshape(M, -1)
        self.EX, self.EY, self.ETH = DX[:, -1], DY[:, -1], TH[:, -1]
        self.PG = np.array([pr[0] for pr in self.prims])
        self.PD = np.array([pr[1] for pr in self.prims])
        self.PL = np.array([pr[2] for pr in self.prims])
        self.last_stats = {}

    def search(self, field, guide, margin=0.015, gain=0.35, gear_now=0, budget_s=1.5, max_nodes=8000):
        """Mouvements [(sens, braquage, longueur), ...] depuis l'origine du repère voiture, ou None."""
        p, veh = self.p, self.veh
        t0 = time.perf_counter()
        fo = veh.front_overhang - 0.05
        togo0 = float(guide.at(np.array([fo]), np.array([0.0]))[0])
        target = max(0.0, togo0 - gain)
        x_lo, x_hi = field.x0 + 0.05, field.x0 + field.nx * field.cell - 0.05
        y_lo, y_hi = field.y0 + 0.05, field.y0 + field.ny * field.cell - 0.05
        gear_pen = p.plan_stall_gear_cost  # m équivalents par changement de sens

        def herr(x, y, yaw):
            return float(guide.heading_error(np.array([x + 0.5 * veh.wheelbase * math.cos(yaw)]),
                                             np.array([y + 0.5 * veh.wheelbase * math.sin(yaw)]),
                                             np.array([yaw]))[0])

        nodes = [(0.0, 0.0, 0.0, gear_now, -1, -1)]
        openq = [(2.0 * (togo0 - target), 0.0, 0)]
        best = {}
        goal, n_exp = None, 0
        while openq:
            f, g, nid = heapq.heappop(openq)
            x, y, yaw, gear, _, _ = nodes[nid]
            key = (round(x / 0.03), round(y / 0.03), round(yaw / 0.0873) % 72, gear)
            if best.get(key, np.inf) < g - 1e-9:
                continue
            if nid > 0:
                tg = float(guide.at(np.array([x + fo * math.cos(yaw)]), np.array([y + fo * math.sin(yaw)]))[0])
                if tg <= target and herr(x, y, yaw) < math.radians(30):
                    goal = nid
                    break
            n_exp += 1
            if n_exp > max_nodes or (n_exp % 200 == 0 and time.perf_counter() - t0 > budget_s):
                break
            c, s = math.cos(yaw), math.sin(yaw)
            X = x + c * self.OX - s * self.OY
            Y = y + s * self.OX + c * self.OY
            inside = ((X > x_lo) & (X < x_hi) & (Y > y_lo) & (Y < y_hi)).all(axis=1)
            cl = field.at(X, Y).min(axis=1)
            ok = inside & (cl >= margin)
            if not ok.any():
                continue
            NX, NY, NYAW = x + c * self.EX - s * self.EY, y + s * self.EX + c * self.EY, yaw + self.ETH
            FX, FY = NX + fo * np.cos(NYAW), NY + fo * np.sin(NYAW)
            TG = guide.at(FX, FY)
            cost = self.PL * np.where(self.PG < 0, 1.2, 1.0)
            if gear != 0:
                cost = cost + gear_pen * (self.PG != gear)
            for m in np.nonzero(ok)[0]:
                ng = g + float(cost[m])
                nx, ny, nyaw, pg = float(NX[m]), float(NY[m]), float(NYAW[m]), int(self.PG[m])
                k2 = (round(nx / 0.03), round(ny / 0.03), round(nyaw / 0.0873) % 72, pg)
                if best.get(k2, np.inf) <= ng:
                    continue
                best[k2] = ng
                nodes.append((nx, ny, nyaw, pg, nid, int(m)))
                h = max(0.0, float(TG[m]) - target)
                heapq.heappush(openq, (ng + 2.0 * h, ng, len(nodes) - 1))
        self.last_stats = {'noeuds': n_exp, 'calcul_s': round(time.perf_counter() - t0, 3),
                           'reste0': round(togo0, 2)}
        if goal is None:
            return None
        chain = []
        while goal > 0:
            chain.append(nodes[goal][5])
            goal = nodes[goal][4]
        chain.reverse()
        moves = []
        for m in chain:  # mouvements élémentaires identiques regroupés
            g_, d_, L_ = int(self.PG[m]), float(self.PD[m]), float(self.PL[m])
            if moves and moves[-1][0] == g_ and abs(moves[-1][1] - d_) < 1e-6:
                moves[-1][2] += L_
            else:
                moves.append([g_, d_, L_])
        self.last_stats['mouvements'] = len(moves)
        self.last_stats['changements'] = sum(1 for a, b in zip(moves, moves[1:]) if a[0] != b[0])
        return [tuple(mv) for mv in moves]
