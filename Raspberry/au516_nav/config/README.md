# config/ : les réglages

## `slam.yaml` : réglages de la cartographie (slam_toolbox)

slam_toolbox construit la carte à partir du LiDAR (`/scan`) et de l'odométrie (`/odom`). Les réglages principaux :

| Réglage | Valeur | Signification |
|---|---|---|
| `mode` | `mapping` | On **crée** une carte (`localization` = se repérer sur une carte existante) |
| `scan_topic` | `/scan` | D'où viennent les mesures du LiDAR |
| `odom_frame` / `base_frame` / `map_frame` | `odom` / `base_link` / `map` | Les noms des repères |
| `resolution` | `0.05` | Une case de la carte = 5 cm |
| `max_laser_range` | `20.0` | Les mesures au-delà de 20 m sont ignorées |
| `minimum_travel_distance` | `0.5` | La carte n'est mise à jour qu'après 0,5 m parcouru… |
| `minimum_travel_heading` | `0.5` | …ou 0,5 rad (environ 29°) de rotation |
| `do_loop_closing` | `true` | Quand la voiture revient à un endroit déjà vu, la carte est recalée |
| `map_update_interval` | `5.0` | La carte publiée est rafraîchie toutes les 5 s |

## `slam.rviz` : configuration de l'affichage

Ce fichier indique à **RViz2** quoi afficher : la carte, les points du LiDAR et la position de la voiture. `launch/display_launch.py` l'utilise.

> Ces deux fichiers sont copiés à l'installation (`setup.py`). Après une modification, il faut relancer `colcon build`.
