# Calibration de la voiture AU516

Ce guide dit quoi mesurer sur la voiture et où reporter chaque valeur. Il concerne la navigation intégrée : `navigation/au516_nav_integre/`, identique aux branches `integration-navigation` et `course-tours-suivants`.

Deux sortes de fichiers sont concernées :
- **à nous** : `drive_mux.py`, `nav.yaml`, `robot_launch.py`, `nav_core/` ;
- **à l'équipe** : `odometry_node.py`, `serial_bridge.py`, `move.py`, `slam_launch.py`, `slam.yaml`, `Codes/main.py`. Les valeurs de base de la voiture (roues, servo, encodeurs) y sont écrites en dur, souvent en double. **Les modifier demande l'accord de l'équipe.**

Les numéros de ligne correspondent à la version du 03/12.

## 1. Position du LiDAR (le plus important)

- **À mesurer :**
  - `laser_x` : distance de l'essieu arrière au centre du LiDAR (m) ;
  - `laser_z` : hauteur du LiDAR (m) ;
  - `laser_yaw` : sens du LiDAR. Sur la page web `http://192.168.5.1:8000`, l'avant de la voiture doit être en haut ; sinon, mettre `3.14159`.
- **Où :** pas besoin de toucher au code, ça se passe au lancement :
  ```bash
  ros2 launch au516_nav robot_launch.py laser_x:=0.21 laser_yaw:=0.0
  ```
  Les valeurs par défaut sont dans [robot_launch.py:54-57](../au516_nav_integre/launch/robot_launch.py). Les mêmes valeurs servent à la TF `base_link → laser` (SLAM) et à la navigation. Celles de `nav.yaml` (lignes 20-22) sont remplacées par le lancement.
- **Équipe :** `slam_launch.py` a sa propre position du LiDAR, à 0 ([slam_launch.py:126-129](../../Raspberry/au516_nav/launch/slam_launch.py)).

## 2. Dimensions de la voiture (à nous)

- **À mesurer :** largeur totale, distances de l'essieu arrière aux pare-chocs avant et arrière, écart entre les roues arrière.
- **Où :** `width`, `front_overhang`, `rear_overhang`, `track` dans [nav.yaml:15-18](../au516_nav_integre/config/nav.yaml).

## 3. Direction (servo) : valeurs en double

### Roues droites à 1500 µs ?

Envoyer 1500 µs, puis regarder si les roues sont bien droites. Si elles ne le sont pas, la nouvelle valeur doit aller partout où 1500 est écrit :

| Fichier | Ligne | À qui |
|---|---|---|
| [drive_mux.py](../au516_nav_integre/au516_nav/drive_mux.py) (`servo_center_us`) | 56 | nous |
| [odometry_node.py](../../Raspberry/au516_nav/au516_nav/odometry_node.py) (`steering_center`) | 24 | équipe |
| [serial_bridge.py](../../Raspberry/au516_nav/au516_nav/serial_bridge.py) (`SERVO_CENTER`) | 7 | équipe |
| [move.py](../../Raspberry/au516_nav/au516_nav/move.py) (`STEER_CENTER`) | 26 (29 dans `au516_nav_integre`) | équipe |
| [Codes/main.py](../../Codes/main.py) (`SERVO_CENTER`, sur le Pico) | 15 | équipe |

### Vrai braquage maximum (20° aujourd'hui)

Faire tourner la voiture en rond à 1000 µs et mesurer le rayon R du cercle suivi par le milieu de l'essieu arrière. L'angle vaut alors δ = atan(0,165 / R).

| Fichier | Ligne | À qui |
|---|---|---|
| [drive_mux.py](../au516_nav_integre/au516_nav/drive_mux.py) (`max_steer`, en rad) | 55 | nous |
| [nav.yaml](../au516_nav_integre/config/nav.yaml) (`vehicle.max_steer`, en rad) | 19 | nous |
| [odometry_node.py](../../Raspberry/au516_nav/au516_nav/odometry_node.py) (`max_steering_deg`, en degrés) | 28 | équipe |

### Sens du braquage

`steering_sign = -1` veut dire qu'une impulsion de plus de 1500 µs braque à droite. Valeur dans [drive_mux.py:58](../au516_nav_integre/au516_nav/drive_mux.py) (à nous) et [odometry_node.py:30](../../Raspberry/au516_nav/au516_nav/odometry_node.py) (équipe).

## 4. Vitesse et odométrie

- **Test :** `set_speed(20)` pendant 3 s doit faire avancer la voiture d'environ 0,97 m. On peut aussi pousser la voiture de 2 m à la main et comparer avec `/odom`.
- **Si ça ne colle pas**, corriger le diamètre de roue `wheel_diameter` aux deux endroits :

  | Fichier | Ligne | À qui |
  |---|---|---|
  | [odometry_node.py](../../Raspberry/au516_nav/au516_nav/odometry_node.py) | 19 | équipe |
  | [drive_mux.py](../au516_nav_integre/au516_nav/drive_mux.py) | 53 | nous ; sinon les vitesses demandées seront fausses |

- **Nombre d'impulsions par tour** (`ticks_per_rev`, environ 1260) : [odometry_node.py:21](../../Raspberry/au516_nav/au516_nav/odometry_node.py) et [drive_mux.py:54](../au516_nav_integre/au516_nav/drive_mux.py).
- **Sens des encodeurs :** si `/odom` recule quand la voiture avance, c'est [odometry_node.py:91](../../Raspberry/au516_nav/au516_nav/odometry_node.py) (équipe).
- **Empattement** (0,165 m) :

  | Fichier | Ligne | À qui |
  |---|---|---|
  | [odometry_node.py](../../Raspberry/au516_nav/au516_nav/odometry_node.py) | 20 | équipe |
  | [nav.yaml](../au516_nav_integre/config/nav.yaml) | 14 | nous |
  | [robot_launch.py](../au516_nav_integre/launch/robot_launch.py) | 204 | nous |

## 5. Comportement de la navigation (à nous, à régler sur la piste)

- **Vitesses au lancement**, pour commencer : `v_max:=0.3` et `race_v_max:=0.4`.
- **Dans [nav.yaml](../au516_nav_integre/config/nav.yaml) :**

  | Réglage | Ligne | Rôle |
  |---|---|---|
  | `safety_margin` | 25 | marge autour de la voiture |
  | `a_lat_max` | 49 | accélération dans les virages |
  | `v_narrow` | 45 | vitesse dans les passages étroits |
  | `stop_distance`, `emergency_distance` | 51, 53 | distances d'arrêt |
  | section `race:` | 68 et suivantes | mode course |

- **`/race/status`** dit pourquoi la voiture suit ou quitte la trajectoire de course : utile pour régler le mode course sur la vraie piste.

## 6. SLAM (fichier de l'équipe)

Dans [slam.yaml](../../Raspberry/au516_nav/config/slam.yaml) :
- `max_laser_range: 20.0` (ligne 34), alors que le LiDAR C1 ne voit qu'à 12 m (c'est l'avertissement vu dans les journaux) ;
- `minimum_travel_distance: 0.5` (ligne 44).

## Après chaque modification

- Recompiler sur le Pi : `colcon build --packages-select au516_nav`. Les fichiers `.yaml` sont copiés à la compilation.
- [test_drive.py](../au516_nav_integre/test/test_drive.py) vérifie que nos valeurs correspondent à celles d'`odometry_node.py`. Si l'équipe change son fichier, ce test échoue et indique quoi mettre à jour de notre côté.

## Ordre conseillé, roues en l'air puis au sol

1. Centre du servo (1500 µs, roues droites) et sens du braquage.
2. Braquage maximum (rayon du cercle à 1000 µs).
3. Diamètre de roue (test des 0,97 m) et sens des encodeurs.
4. Position et sens du LiDAR (page web), puis dimensions de la voiture.
5. Sur la piste : `v_max:=0.3`, puis `race:=true race_v_max:=0.4`, en augmentant petit à petit.
