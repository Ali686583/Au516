# au516_nav_integre/au516_nav/ : les nœuds (équipe + navigation)

Ce dossier contient les nœuds de l'équipe **et** ceux de la navigation autonome, branchés ensemble.

## Le chemin des informations

```
Clavier (move) ──/cmd_drive──┐
                             ▼
local_navigator ──/cmd_vel──► drive_mux ──/cmd_drive_mux──► serial_bridge ──série──► Pico
      ▲                                                          │
      │ /scan, /map                       /encoders, /steering_pwm
LiDAR + slam_toolbox ◄──── /odom ──── odometry_node ◄────────────┘
```

## Les nœuds

| Fichier | Rôle |
|---|---|
| `serial_bridge.py` | Seul nœud qui parle au Pico, avec la compensation du jeu de la direction (60 µs). Copie identique du fichier de l'équipe |
| `odometry_node.py` | Calcule la position de la voiture à partir des encodeurs et du braquage. Copie identique du fichier de l'équipe : c'est la référence de la calibration |
| `move.py` | Clavier. Nouveauté : la touche **`n`** lance la navigation autonome ; toute touche de conduite la coupe et rend la main |
| `drive_mux.py` | **L'aiguillage** : en mode MANUEL il laisse passer le clavier ; en mode AUTO il convertit `/cmd_vel` en `[vitesse, servo]` et ignore le clavier. Le mode est choisi par `/nav/enabled` |
| `local_navigator.py` | **Le pilote automatique** : passages libres → direction cible → `/cmd_vel`. Avec `race:=true`, à partir du tour 2 il suit la trajectoire lissée du tour 1 |
| `sim_2d.py` | Simulateur. Avec `emulate_pico`, il imite le vrai Pico sur un faux port série (jeu de la direction compris) : tous les autres nœuds tournent sans modification |
| `Lidar_map.py` | Vue du LiDAR dans un navigateur (`http://192.168.5.1:8000`) |
| `conversion_2D.py`, `scan_viewer.py` | Exercices de l'équipe |
| `nav_core/` | Les algorithmes, sans ROS (voir son README) |

Anciens fichiers / doublons : `encoder_reader.py` (remplacé par `serial_bridge`), `Lidar map.py` (copie), `conversion_2D.py.save` (sauvegarde de nano).
