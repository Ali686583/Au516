# au516_nav_integre/config/ : les réglages

| Fichier | Pour quoi | Contenu |
|---|---|---|
| `slam.yaml` | `slam_toolbox` | Réglages de la cartographie (le même fichier que l'équipe) |
| `nav.yaml` | `local_navigator`, `drive_mux` | Dimensions de la voiture, position du LiDAR, marge de sécurité, poids du choix de direction, vitesses, mode course |
| `slam.rviz` | RViz | Vue de la carte et de la voiture |
| `navigation.rviz` | RViz | Vue de la navigation : passages, direction cible, trajectoire. `ros2 launch au516_nav display_launch.py config:=navigation.rviz` |

Les valeurs de la voiture dans `nav.yaml` sont celles mesurées par l'équipe (`odometry_node.py`, `slam_launch.py`) : empattement 0,172 m, LiDAR à 0,18 m devant l'essieu arrière, braquage limité à 21,4° (le plus petit des deux côtés : 26,4° à gauche, 21,4° à droite). `test/test_drive.py` vérifie qu'elles restent identiques à celles d'`odometry_node.py`.
