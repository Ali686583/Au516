# nav_core/ : le cœur des algorithmes (sans ROS)

Ces fichiers ne dépendent **pas** de ROS : on les teste sur n'importe quel PC avec `python3 -m pytest`.

## Les étapes, à chaque scan du LiDAR

1. `geometry.py` transforme le scan en points et mesure la place libre dans chaque direction.
2. `navigator.py` choisit la direction cible θ et la vitesse (ou `race.py` à partir du tour 2).
3. `control.py` transforme cela en angle de braquage.
4. `drive.py` transforme l'angle en impulsion servo et la vitesse en consigne moteur, avec la même calibration que `odometry_node`.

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
| `drive.py` | Conversion (vitesse, braquage) ↔ `[vitesse moteur, impulsion servo]` : vitesse de −10 à 50, servo de 1000 µs (26,4° à gauche) à 2000 µs (21,4° à droite), même formule qu'`odometry_node` |
| `race.py` | **Mode course** : enregistre le tour 1, le lisse, l'écarte des murs, calcule un profil de vitesse selon la courbure, puis le fait suivre en pure pursuit aux tours suivants |
