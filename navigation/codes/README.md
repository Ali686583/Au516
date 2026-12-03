# navigation/codes/ : les algorithmes expliqués en Python

Ces fichiers servent à **comprendre** les algorithmes. Ce ne sont pas des nœuds ROS : ils n'utilisent pas le robot et rien ne les lance automatiquement.

Chaque fichier contient une démonstration : `python3 <fichier>.py` (il faut `numpy`, et `scipy` pour `icp.py`).

| Fichier | Algorithme | En une phrase |
|---|---|---|
| `grille_occupation.py` | Grille d'occupation | La carte est un quadrillage ; chaque rayon du LiDAR rend « libres » les cases traversées et « occupée » la case touchée |
| `icp.py` | ICP (Iterative Closest Point) | Retrouve de combien la voiture a bougé en superposant deux scans successifs |
| `pure_pursuit.py` | Pure pursuit | Pour suivre un chemin, on vise un point un peu plus loin dessus et on calcule le braquage pour l'atteindre |
