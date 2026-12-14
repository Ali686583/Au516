"""Chaîne hors ligne complète de la synthèse (essai_20261010_125027). Lancer depuis ce dossier :
    PYTHONDONTWRITEBYTECODE=1 python pipeline.py
Étapes : s1 odométrie corrigée (table d'odométrie + retard) -> s2 calage scan/odométrie + deskew -> s3 méthode LiDAR
(front-end, SLAM avec boucles, épreuve carte tour 1 + localisation) -> s3b localisation rapide -> s4 cartes et métriques
-> s5 figure avant_apres.png -> s6 fichiers de rejeu slam_toolbox -> s7 budget d'erreur par état -> référence de rejeu."""
import runpy
import sys
import time

for step in ['s1_odom', 's2_tau', 's3_lidar', 's3b_loc_rapide', 's4_cartes', 's5_figure', 's6_rejeu', 's7_budget']:
    t0 = time.time()
    print('=' * 20, step)
    runpy.run_path(step + '.py', run_name='__main__')
    print('(%.0f s)' % (time.time() - t0))
sys.argv = ['eval_rejeu.py', '--ref']
try:
    runpy.run_path('eval_rejeu.py', run_name='__main__')
except SystemExit:
    pass
