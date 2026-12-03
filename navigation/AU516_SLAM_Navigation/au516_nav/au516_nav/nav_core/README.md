# nav_core/ : le cœur des algorithmes (sans ROS)

Ces fichiers ne dépendent **pas** de ROS : on peut les tester sur n'importe quel PC avec `python3 -m pytest`. Les nœuds ROS (`local_navigator`, `sim_2d`) ne font que les appeler.

## Les étapes, à chaque scan du LiDAR

1. `geometry.py` transforme le scan en points et mesure la place libre dans chaque direction.
2. `navigator.py` choisit la direction cible θ et la vitesse.
3. `control.py` transforme cela en angle de braquage.

## Les fichiers

| Fichier | Rôle |
|---|---|
| `params.py` | Toutes les valeurs réglables : dimensions de la voiture, marges, vitesses. Repère : origine au centre de l'essieu arrière, x vers l'avant, y vers la gauche |
| `geometry.py` | Analyse le scan : pour chaque direction, « balaye » une bande aussi large que la voiture + marges et mesure jusqu'où elle est libre. Un trou plus étroit que la voiture n'est donc jamais vu comme un passage |
| `navigator.py` | Choisit la meilleure direction (profondeur libre, distance aux murs, aller tout droit, stabilité), gère les impasses (demi-tour) et donne la vitesse |
| `control.py` | Convertit (vitesse, rotation) en angle de braquage avec le modèle bicyclette : δ = atan(L·ω / v) |
| `mapping.py` | Lit la carte du SLAM (cases inconnues / occupées) et mémorise les impasses pour ne pas y retourner |
| `sim2d.py` | Mini simulateur : murs en segments, LiDAR par lancer de rayons, voiture à direction Ackermann |
| `worlds.py` | Les circuits de test (scénarios A à G de `navigation_lidar.txt`) |
