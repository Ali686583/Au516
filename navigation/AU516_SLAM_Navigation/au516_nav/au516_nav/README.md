# AU516_SLAM_Navigation/au516_nav/au516_nav/ : les nœuds de la navigation autonome

Version **autonome** (indépendante du paquet de l'équipe). La version branchée sur les nœuds de l'équipe est `navigation/au516_nav_integre/`.

| Fichier | Rôle |
|---|---|
| `local_navigator.py` | **Le pilote automatique** : lit `/scan` (et `/map`), cherche les passages libres, choisit une direction et publie `/cmd_vel` (vitesse et rotation). C'est le seul nœud qui publie `/cmd_vel` |
| `pico_bridge.py` | Pont série avec le Pico **et** odométrie : transforme `/cmd_vel` en `C <vitesse> <servo>`, lit `E ...` et publie `/odom` et le TF `odom → base_link` |
| `sim_2d.py` | Simulateur 2D : remplace le robot (publie un faux `/scan` et `/odom`) pour tester sans voiture |
| `nav_core/` | Les algorithmes purs, sans ROS (voir son README) |
| `conversion_2D.py`, `scan_viewer.py`, `encoder_reader.py` | Copies des nœuds de l'équipe |

Le chemin des informations :
```
/scan ──► local_navigator ──/cmd_vel──► pico_bridge ──série──► Pico
             ▲ /map, TF                     │
        slam_toolbox ◄──── /odom, TF ───────┘
```
