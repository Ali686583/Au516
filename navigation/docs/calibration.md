# Calibration de la voiture AU516

Ce guide dit quoi mesurer sur la voiture et où reporter chaque valeur. Il concerne la navigation intégrée : `navigation/au516_nav_integre/`.

Deux sortes de fichiers sont concernées :
- **à nous** : `drive_mux.py`, `nav.yaml`, `robot_launch.py`, `nav_core/` ;
- **à l'équipe** : `odometry_node.py`, `serial_bridge.py`, `move.py`, `slam_launch.py`, `slam.yaml`, `Codes/main.py`. Les valeurs de base de la voiture (roues, servo, encodeurs) y sont écrites en dur, souvent en double. **Les modifier demande l'accord de l'équipe.**

**La référence, c'est [odometry_node.py](../../Raspberry/au516_nav/au516_nav/odometry_node.py) de l'équipe.** `au516_nav_integre/` en contient une copie identique, et nos valeurs sont calées dessus. [test_drive.py](../au516_nav_integre/test/test_drive.py) vérifie qu'elles restent identiques.

Les numéros de ligne correspondent à la version du 03/12, après la calibration de l'équipe.

## État des mesures

| Valeur | Valeur actuelle | État |
|---|---|---|
| Diamètre de roue | 0,068 m | ✅ mesuré (équipe) |
| Empattement | 0,172 m (± 0,001) | ✅ mesuré (équipe) |
| Braquage maximum | 26,4° à gauche, 21,4° à droite | ✅ mesuré (équipe) |
| Jeu de la direction | 60 µs | ✅ mesuré (équipe), compensé par `serial_bridge` |
| Position avant du LiDAR `laser_x` | 0,18 m (± 0,002) | ✅ mesuré (équipe) |
| Orientation du LiDAR `laser_yaw` | 0 | ❌ à vérifier (`Ressources/test_yaw_lidar.py`) |
| Hauteur du LiDAR `laser_z` | 0,10 m (nous), 0 (équipe) | ❌ à mesurer (sans effet en 2D) |
| Largeur, dépassements avant/arrière, voie | 0,20 / 0,30 / 0,06 / 0,18 m | ❌ estimés, à mesurer |
| Centre du servo | 1500 µs | ⚠️ supposé ; à vérifier roues en l'air |
| Impulsions par tour | 1260 | ⚠️ valeur du constructeur |

## 1. Position du LiDAR (le plus important)

- **Déjà mesuré :** `laser_x` = 0,18 m, de l'essieu arrière au centre du LiDAR, et `laser_y` = 0 (LiDAR centré).
- **À vérifier, `laser_yaw` (sens du LiDAR) :** sur le Pi, avec le LiDAR lancé, exécuter `python3 ~/test_yaw_lidar.py`, puis mettre la main devant la voiture, à la hauteur du LiDAR. L'angle affiché doit être d'environ 0° devant, +90° à gauche et −90° à droite. Si on lit 180° devant, mettre `laser_yaw:=3.14159`.
- **À mesurer, `laser_z` :** la hauteur du LiDAR (m).
- **Où :** pas besoin de toucher au code, ça se passe au lancement :
  ```bash
  ros2 launch au516_nav robot_launch.py laser_yaw:=0.0 laser_z:=0.10
  ```
  Les valeurs par défaut sont dans [robot_launch.py:54-57](../au516_nav_integre/launch/robot_launch.py). Les mêmes valeurs servent à la TF `base_link → laser` (SLAM) et à la navigation. Celles de `nav.yaml` (lignes 20-22) sont remplacées par le lancement.
- **Équipe :** `slam_launch.py` a sa propre position du LiDAR ([slam_launch.py:125-128](../../Raspberry/au516_nav/launch/slam_launch.py) : x = 0,18, z = 0, yaw = 0). Il faut y reporter le même `yaw`.

## 2. Dimensions de la voiture (à nous)

- **À mesurer :** largeur totale, distances de l'essieu arrière aux pare-chocs avant et arrière, écart entre les roues arrière.
- **Où :** `track`, `width`, `rear_overhang`, `front_overhang` dans [nav.yaml:15-18](../au516_nav_integre/config/nav.yaml).
- **Pourquoi c'est important :** la largeur décide si un passage est assez large ; les dépassements servent à éviter les collisions et au demi-tour.

## 3. Direction (servo)

### Roues droites à 1500 µs ?

Envoyer 1500 µs, puis regarder si les roues sont bien droites. Si elles ne le sont pas, la nouvelle valeur doit aller partout où 1500 est écrit :

| Fichier | Ligne | À qui |
|---|---|---|
| [drive_mux.py](../au516_nav_integre/au516_nav/drive_mux.py) (`servo_center_us`) | 57 | nous |
| [odometry_node.py](../../Raspberry/au516_nav/au516_nav/odometry_node.py) (`steering_center`) | 24 | équipe |
| [serial_bridge.py](../../Raspberry/au516_nav/au516_nav/serial_bridge.py) (`SERVO_CENTER`) | 7 | équipe |
| [move.py](../../Raspberry/au516_nav/au516_nav/move.py) (`STEER_CENTER`) | 25 (28 dans `au516_nav_integre`) | équipe |
| [Codes/main.py](../../Codes/main.py) (`SERVO_CENTER`, sur le Pico) | 15 | équipe |

### Braquage maximum (mesuré : 26,4° à gauche, 21,4° à droite)

Le braquage n'est **pas symétrique**. Chaque côté est linéaire : de 1500 à 1000 µs on va de 0 à 26,4° à gauche, de 1500 à 2000 µs de 0 à 21,4° à droite.

- **Pour remesurer :** faire tourner la voiture en rond à 1000 µs, puis à 2000 µs. Mesurer le rayon R du cercle suivi par le milieu de l'essieu arrière : l'angle vaut δ = atan(0,172 / R).
- **Où :**

  | Fichier | Ligne | À qui |
  |---|---|---|
  | [odometry_node.py](../../Raspberry/au516_nav/au516_nav/odometry_node.py) (`maxleft_steering_deg`, `maxright_steering_deg`, en degrés) | 29-30 | équipe (**la référence**) |
  | [drive.py](../au516_nav_integre/au516_nav/nav_core/drive.py) (`max_steer_left`, `max_steer_right`, en rad) | 26-27 | nous |
  | [drive_mux.py](../au516_nav_integre/au516_nav/drive_mux.py) (`max_steer_left`, `max_steer_right`) | 55-56 | nous |
  | [nav.yaml](../au516_nav_integre/config/nav.yaml) (`vehicle.max_steer`, en rad) | 19 | nous : le **plus petit** des deux côtés (aujourd'hui 21,4° = 0,37350 rad) |
  | [params.py](../au516_nav_integre/au516_nav/nav_core/params.py) (`max_steer`, valeur par défaut) | 20 | nous : idem |

- La navigation ne demande jamais plus que le plus petit côté, pour que la voiture puisse faire le même virage à gauche et à droite.

### Jeu de la direction (mesuré : 60 µs)

Mesure de l'équipe : après être allées tout à gauche puis revenues à 1500 µs, les roues restent à la position de 1440 µs ; après être allées tout à droite, à celle de 1560 µs.

- **Compensation :** `serial_bridge` envoie 60 µs de plus dans le sens du mouvement, pour que les roues arrivent au bon endroit. `/steering_pwm`, et donc l'odométrie, reçoit la position voulue.
- **Où :** paramètre `steering_backlash_us` de [serial_bridge.py:36](../../Raspberry/au516_nav/au516_nav/serial_bridge.py) (0 = désactivé). Le simulateur ([sim_2d.py](../au516_nav_integre/au516_nav/sim_2d.py)) reproduit le même jeu.

### Sens du braquage

`steering_sign = -1` veut dire qu'une impulsion de plus de 1500 µs braque à droite. Valeur dans [drive_mux.py:58](../au516_nav_integre/au516_nav/drive_mux.py) (à nous) et [odometry_node.py:32](../../Raspberry/au516_nav/au516_nav/odometry_node.py) (équipe).

## 4. Vitesse et odométrie

- **Test :** avec la roue de 6,8 cm, `set_speed(20)` pendant 3 s doit faire avancer la voiture d'environ **1,02 m**. On peut aussi pousser la voiture de 2 m à la main et comparer avec `/odom`.
- **Vitesse maximale** (consigne 50) : environ **0,85 m/s**. `v_max` (0,6) et `race.v_max` (0,75) restent en dessous.
- **Si ça ne colle pas**, corriger le diamètre de roue `wheel_diameter` aux deux endroits :

  | Fichier | Ligne | À qui |
  |---|---|---|
  | [odometry_node.py](../../Raspberry/au516_nav/au516_nav/odometry_node.py) | 19 | équipe |
  | [drive_mux.py](../au516_nav_integre/au516_nav/drive_mux.py) | 53 | nous ; sinon les vitesses demandées seront fausses |
  | [drive.py](../au516_nav_integre/au516_nav/nav_core/drive.py) (valeur par défaut) | 24 | nous |

- **Nombre d'impulsions par tour** (`ticks_per_rev`, environ 1260) : [odometry_node.py:21](../../Raspberry/au516_nav/au516_nav/odometry_node.py) et [drive_mux.py:54](../au516_nav_integre/au516_nav/drive_mux.py).
- **Sens des encodeurs :** si `/odom` recule quand la voiture avance, c'est [odometry_node.py:93](../../Raspberry/au516_nav/au516_nav/odometry_node.py) (équipe).
- **Empattement** (mesuré : 0,172 m) :

  | Fichier | Ligne | À qui |
  |---|---|---|
  | [odometry_node.py](../../Raspberry/au516_nav/au516_nav/odometry_node.py) | 20 | équipe (**la référence**) |
  | [nav.yaml](../au516_nav_integre/config/nav.yaml) | 14 | nous |
  | [robot_launch.py](../au516_nav_integre/launch/robot_launch.py) | 204 | nous |
  | [drive_mux.py](../au516_nav_integre/au516_nav/drive_mux.py) (valeur par défaut) | 66 | nous |
  | [params.py](../au516_nav_integre/au516_nav/nav_core/params.py) (valeur par défaut) | 13 | nous |

## 5. Comportement de la navigation (à nous, à régler sur la piste)

- **Vitesses au lancement**, pour commencer : `v_max:=0.3` et `race_v_max:=0.4`.
- **Dans [nav.yaml](../au516_nav_integre/config/nav.yaml) :**

  | Réglage | Ligne | Rôle |
  |---|---|---|
  | `safety_margin` | 25 | marge autour de la voiture |
  | `v_narrow` | 45 | vitesse dans les passages étroits |
  | `a_lat_max` | 49 | accélération dans les virages |
  | `stop_distance`, `emergency_distance` | 51, 53 | distances d'arrêt |
  | section `race:` | 67 et suivantes | mode course |

- **`/race/status`** dit pourquoi la voiture suit ou quitte la trajectoire de course : utile pour régler le mode course sur la vraie piste.

## 6. SLAM (fichier de l'équipe)

Dans [slam.yaml](../../Raspberry/au516_nav/config/slam.yaml) :
- `max_laser_range: 20.0` (ligne 34), alors que le LiDAR C1 ne voit qu'à 12 m (c'est l'avertissement vu dans les journaux) ;
- `minimum_travel_distance: 0.5` (ligne 44).

## Après chaque modification

- Recompiler sur le Pi : `colcon build --packages-select au516_nav`. Les fichiers `.yaml` sont copiés à la compilation.
- Si l'équipe change `odometry_node.py` : recopier le fichier dans `au516_nav_integre/au516_nav/`, puis lancer `python3 -m pytest test/test_drive.py -v`. Le test indique quelles valeurs mettre à jour de notre côté.

## Ordre conseillé, roues en l'air puis au sol

1. Centre du servo (1500 µs, roues droites) et sens du braquage.
2. ~~Braquage maximum~~ (fait : 26,4° / 21,4°) et ~~jeu de la direction~~ (fait : 60 µs).
3. ~~Diamètre de roue~~ (fait : 6,8 cm) : vérifier avec le test des 1,02 m, et vérifier le sens des encodeurs.
4. Sens du LiDAR (`test_yaw_lidar.py`), puis dimensions de la voiture.
5. Sur la piste : `v_max:=0.3`, puis `race:=true race_v_max:=0.4`, en augmentant petit à petit.
