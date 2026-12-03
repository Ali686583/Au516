# au516_nav_integre/config/ : les réglages

| Fichier | Pour quoi | Contenu |
|---|---|---|
| `slam.yaml` | `slam_toolbox` | Réglages de la cartographie (le même fichier que l'équipe) |
| `nav.yaml` | `local_navigator`, `drive_mux` | Dimensions de la voiture, position du LiDAR, marge de sécurité, poids du choix de direction, vitesses, mode course |
| `slam.rviz` | RViz | Vue de la carte et de la voiture |
| `navigation.rviz` | RViz | Vue de la navigation : passages, direction cible, trajectoire. `ros2 launch au516_nav display_launch.py config:=navigation.rviz` |

⚠️ Dans `nav.yaml`, l'empattement (`wheelbase: 0.165`) et la position du LiDAR (`laser_x: 0.22`) ne sont pas à jour : l'équipe a mesuré 0,172 m et 0,18 m (commits du 03/12).
