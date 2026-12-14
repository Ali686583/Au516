# au516_nav — paquet ROS 2 du robot AU516

Liaison avec le Pico, odométrie, SLAM, navigation autonome au LiDAR et conduite au clavier, dans **un seul paquet** et **un seul lancement**.
La navigation autonome vient du dossier `navigation/AU516_SLAM_Navigation/` du repo. Elle est maintenant branchée sur les nœuds de l'équipe (`serial_bridge`, `odometry_node`, `move`, `Lidar_map`) au lieu de les remplacer.

## Lancer le robot

Sur le Pi, après `colcon build --packages-select au516_nav` puis `source install/setup.bash` :

```bash
ros2 launch au516_nav robot_launch.py
```

Dans un deuxième terminal, pour le clavier :

```bash
ros2 run au516_nav move
```

- **Au départ**, la navigation est en attente et la voiture ne bouge pas.
- **Au clavier** : `z` / `s` pour la vitesse, `q` / `d` pour la direction, `c` pour centrer, `espace` pour s'arrêter.
- **Touche `n`** : la navigation autonome prend la main.
- **Reprise en main** : n'importe quelle touche de conduite (`z s q d c espace`) arrête la navigation et rend la main au clavier, en repartant d'une voiture arrêtée.
- **Sans `move`**, on peut démarrer et arrêter la navigation avec :
  ```bash
  ros2 topic pub --once /nav/enable std_msgs/msg/Bool "{data: true}"
  ```
  et `{data: false}` pour l'arrêter.
- **Vue de dessus du LiDAR** (page web de l'équipe) : `http://192.168.5.1:8000`.
- **Vue RViz sur le PC** :
  ```bash
  ros2 launch au516_nav display_launch.py config:=navigation.rviz
  ```

### Arguments utiles

| Argument | Défaut | Rôle |
|---|---|---|
| `sim` | `false` | `true` : robot simulé (voir plus bas) |
| `navigation` | `true` | `false` : pas de navigation, `move` pilote `serial_bridge` directement, comme avant |
| `autostart` | `false` | `true` : la navigation roule dès le lancement |
| `v_max` | `0.6` | vitesse max de la navigation en m/s (la voiture plafonne vers 0,81). **Commencer à `0.3`** |
| `race` | `false` | `true` : mode course, à partir du tour 2 la voiture suit la trajectoire du tour 1 (voir plus bas). Nécessite `slam:=true` |
| `race_v_max` | `0.75` | vitesse max sur la trajectoire de course (m/s) |
| `slam` | `true` | lance slam_toolbox avec `config/slam.yaml` |
| `laser_x`, `laser_y`, `laser_z`, `laser_yaw` | `0.22`, `0`, `0.10`, `0` | position du LiDAR par rapport à l'essieu arrière. **À mesurer.** Les mêmes valeurs servent à la TF `base_link → laser` (SLAM) et à la navigation. `laser_yaw:=3.14159` si le LiDAR est monté à l'envers |
| `lidar_port`, `lidar_scan_mode`, `pico_port` | ports `by-id` de l'équipe, `DenseBoost` | ports série |
| `web_viewer`, `web_port` | `true`, `8000` | page web `Lidar_map` |
| `rviz` | `false` | ouvre RViz (seulement s'il y a un écran) |

Premier essai conseillé, roues en l'air :

```bash
ros2 launch au516_nav robot_launch.py v_max:=0.3
```

puis `n` dans `move` : les roues doivent tourner et braquer du côté libre.

### Sans le robot (simulation)

```bash
ros2 launch au516_nav robot_launch.py sim:=true autostart:=true scenario:=ring
```

- **Ce qui est simulé** : `sim_2d` joue le rôle du **matériel**. Il publie `/scan` comme le RPLIDAR, et il crée un faux port série (`/tmp/au516_fake_pico`) qui répond exactement comme `Codes/main.py` sur le Pico :
  - il reçoit `C <speed> <pulse>` ;
  - il applique le chien de garde de 500 ms ;
  - il renvoie `E <enc_G> <enc_D>` toutes les 20 ms.
- **Ce qui tourne pour de vrai** : tous les autres nœuds sont ceux du robot, sans modification (`serial_bridge`, `odometry_node`, `drive_mux`, slam_toolbox, `local_navigator`, `lidar_map`).
- **Scénarios** : `ring` (anneau avec chicane), `circuit` (circuit de test d'environ 24 m : ligne droite de 6 m avec rétrécissement à 0,70 m, S, virages en deux temps), `A_straight`, `B_left`, `C_right`, `D_zigzag`, `E_narrow_ok`, `E_narrow_refused`, `F_obstacle`, `F_blocked`, `G_dead_end`, `T_junction`.
- **Topics propres au simulateur** : `/sim/collision`, `/sim/ground_truth` (vraie position) et `/sim/walls` (murs pour RViz).

## Mode course (`race:=true`)

```bash
ros2 launch au516_nav robot_launch.py race:=true
```

- **Tour 1** : navigation réactive habituelle. Pendant ce tour, `local_navigator` enregistre le chemin suivi et les murs vus par le LiDAR (repère `map`).
- **Fin du tour** : retour près du point de départ après environ 360°. La trajectoire de course est alors calculée dans un **processus séparé** (2 à 3 s en simulation) ; la navigation réactive continue pendant ce temps.
  - **Optimisation** (`nav_core/raceline_opt.py`, inspirée de la méthode « minimum curvature » de Heilmeier et al.) : chaque point du chemin du tour 1 peut glisser le long de sa normale, en restant à 0,27 m des murs vus au tour 1 ; on minimise « courbure² + μ × longueur ». Plusieurs μ sont essayés et on garde le meilleur temps au tour théorique. La voiture étant limitée par son moteur (environ 0,8 m/s) plus que par l'adhérence, couper les virages (trajectoire plus courte) compte autant que les élargir.
  - **Profil de vitesse** : à partir de la courbure, avec le cercle d'adhérence (on ne freine pas à fond dans un virage déjà pris à la limite) et le freinage anticipé avant les virages.
  - **Repli** : si aucune trajectoire optimisée n'est acceptable (courbure plus forte que le braquage maximal) ou si le calcul échoue, on reprend l'ancienne méthode (chemin du tour 1 lissé et écarté des murs). `optimize: false` dans `nav.yaml` force l'ancienne méthode.
- **Tours 2 et suivants** : la voiture suit cette trajectoire (pure pursuit) jusqu'à `race_v_max`.
- **Fermeture de boucle du tour 1** : pendant le tour 1, le cap du SLAM dérive (quelques degrés = plusieurs dizaines de cm à l'autre bout de la piste). slam_toolbox corrige sa propre carte en fermant sa boucle, mais les murs et le chemin enregistrés par `local_navigator` gardaient les poses non corrigées : murs décalés, trajectoire qui saute au départ. À la fin du tour 1 :
  - les sauts de la pose SLAM (fermeture de boucle de slam_toolbox) sont repérés en comparant avec l'odométrie, puis retirés ;
  - les scans de la fin du tour (à moins de 1 m de l'arrivée) sont recalés sur les murs vus au début : on obtient l'erreur accumulée ;
  - cette erreur est répartie le long du tour, puis murs et chemin sont reconstruits.

  Le résultat est affiché dans le journal (« boucle fermée : erreur du tour 1 … m / …° »).
- **Recalage** : à chaque scan, la position est recalée par ICP sur les murs du tour 1. Le point de départ du recalage est la pose **odométrie** (elle dérive lentement mais ne saute jamais, contrairement au SLAM). Si le recalage est perdu, une recherche plus large (±0,5 m, ±10°) retrouve la position. En simulation, le SLAM glisse d'environ 25 cm en 150 s dans les couloirs droits ; sans ce recalage, la trajectoire se décalait vers les murs.
- **Poses à l'instant du scan** : `local_navigator` lit la pose TF à l'heure du scan (et non la plus récente). Avec la plus récente, en virage (1 rad/s, 0,1 s de retard), un mur à 1,5 m était projeté 15 cm à côté.
- **Garde-fou** : la navigation réactive reprend la main dans ces cas :
  - la direction de la trajectoire n'est pas dans un passage libre ;
  - un obstacle se trouve sur les 3 prochains mètres de trajectoire ;
  - un obstacle est proche devant ;
  - la voiture s'écarte de plus de 0,3 m de la trajectoire ;
  - la pose SLAM est perdue.

  Dans un passage étroit, la vitesse est limitée à `v_narrow`.
- **Topics** :
  - `/race/lap_time` : durée de chaque tour ;
  - `/race/path` : la trajectoire, à afficher dans RViz ;
  - `/race/status` : la raison de chaque décision (`course`, `course : étroit`, `réactif : trajectoire bloquée`…), utile pour comprendre le comportement sur la vraie piste.
- **Réglages** : section `race:` de `config/nav.yaml`.
- **Résultats en simulation** (durée d'un tour, tours 2 et 3) :

  | Mode | Anneau (20 m, sans ROS) | Circuit (24 m, sans ROS) | Circuit (système ROS complet) |
  |---|---|---|---|
  | sans `race` | 51,8 s | 43,0 s | 42,4 s (tour 1) |
  | `race`, version précédente | 40,9 s | 37,25 s | — |
  | `race`, bug de vitesse corrigé, trajectoire du tour 1 lissée | 30,3 s | 32,15 s | — |
  | `race`, trajectoire optimisée | **27,2 s** | **31,8 s** | 33,2 à 33,8 s |

  Le plus gros gain vient d'une correction dans `race_step` : la course partait de la vitesse déjà abaissée par la navigation réactive au même cycle, et plafonnait vers 70 % du profil de vitesse. Elle part maintenant de la vitesse réellement envoyée au cycle précédent.

  Aucune collision sur 5 essais complets. Un obstacle ajouté après le tour 1 est contourné par la navigation réactive, puis la course reprend.

## Architecture

```
 RPLIDAR C1 ──/scan──┬──────────────► slam_toolbox ──/map, TF map→odom──┐
 (rplidar_ros)       │                                                  ▼
                     └────────────────/scan──────────────────────► local_navigator
                                                                        │ /cmd_vel (v, ω)
                                                                        ▼
 move (clavier) ──/cmd_drive [speed, pulse]──────────────────────► drive_mux ◄──/nav/enabled
                                                                        │ /cmd_drive_mux [speed, pulse]
                                                                        ▼
 Pico (Codes/main.py) ◄──série "C speed pulse"── serial_bridge ──/encoders, /steering_pwm──► odometry_node
                      ──série "E encG encD"────►                          /odom, TF odom→base_link ◄┘
```

| Nœud | Origine | Rôle |
|---|---|---|
| `serial_bridge` | équipe, **inchangé** | seul nœud qui ouvre le port du Pico. Dans `robot_launch.py`, son entrée `/cmd_drive` est remappée sur `/cmd_drive_mux` |
| `odometry_node` | équipe, **inchangé** | `/odom` et TF `odom → base_link` à partir des encodeurs et du servo |
| `move` | équipe, complété | clavier. Ajouts : touche `n` et reprise en main (voir plus haut) |
| `lidar_map`, `scan_viewer`, `conversion_2D` | équipe, **inchangés** | visualisation et outils |
| `local_navigator` | `navigation/`, adapté | passages traversables → θ_cible → `/cmd_vel`. Utilise `/map` et la pose SLAM si elles existent. Publie aussi son état sur `/nav/enabled` (latched) |
| `drive_mux` | **nouveau** | choisit la source de commande. **MANUEL** : le clavier passe tel quel. **AUTO** : `/cmd_vel` est converti en `[speed, pulse]` et le clavier est ignoré. Envoie un arrêt `[0, 1500]` à chaque changement de mode, et un arrêt si `/cmd_vel` manque plus de 0,3 s |
| `sim_2d` | `navigation/`, complété | simulateur. Ajouts : émulation du Pico sur un faux port série, et `/sim/ground_truth` |

### Conversion de la commande (`nav_core/drive.py`)

| Grandeur | Formule ou valeur | Source |
|---|---|---|
| `speed` | `round(v / k_v)`, borné à [-10, 50] | `MotorDriverI2C.clamp` |
| `k_v` | `100·π·0,065 / 1260 ≈ 0,0162` m/s par unité, soit une vitesse max d'environ 0,81 m/s | — |
| `pulse` | `1500 − 500·δ/δmax`, borné à [1000, 2000] | — |
| `δmax` | 20°. 1000 µs = 20° à gauche, 2000 µs = 20° à droite | `Commands list` |
| `δ` | `atan(L·ω / v)` (modèle bicyclette), avec `L = 0,165` m | — |

- `odometry_node` retransforme l'impulsion en angle avec exactement la même formule : `test/test_drive.py` vérifie que les deux restent cohérents.
- Si quelqu'un change les valeurs de `odometry_node.py`, ce test échoue tant que `nav_core/drive.py` et `config/nav.yaml` n'ont pas été mis à jour.

### Sécurités

| Situation | Réaction | Testé |
|---|---|---|
| LiDAR perdu plus de 0,5 s | `local_navigator` passe en `SAFE_STOP` et envoie une vitesse nulle | oui |
| Navigation muette plus de 0,3 s (mode AUTO) | `drive_mux` envoie un arrêt | oui |
| `/cmd_vel` invalide (NaN) | arrêt | oui |
| Plus de commande sur `serial_bridge` | il envoie `C 0 1500` après 0,3 s | oui |
| Liaison série coupée | le Pico s'arrête au bout de 500 ms | oui, arrêt mesuré à 0,55 s |
| Un nœud plante | `respawn` le relance au bout de 2 s ; avec un CTRL+C normal, rien n'est relancé | oui |
| Clavier pendant la navigation | n'importe quelle touche de conduite coupe la navigation | oui |

## Tests

```bash
colcon test --packages-select au516_nav && colcon test-result --verbose
```

Ou sans colcon : `python3 -m pytest test/`.

| Fichier | Ce qu'il vérifie | ROS nécessaire |
|---|---|---|
| `test_scenarios.py` | navigation en boucle fermée sur les scénarios A à G et l'anneau | non |
| `test_map_memory.py` | carte SLAM et mémoire des impasses | non |
| `test_drive.py` | cohérence entre la conversion `[speed, pulse]`, `odometry_node.py` et `nav.yaml` | non |
| `test_race.py` | mode course : trajectoire construite, tours plus rapides, vitesse qui suit le profil, distance aux murs, cercle d'adhérence, obstacle contourné, dérive du SLAM | non |
| `test_raceline_opt.py` | optimisation de la trajectoire : bornes, solveur, gain de temps théorique, calcul en processus séparé | non |
| `test_uturn.py` | demi-tour en impasse de 1,6 à 0,8 m : réussi ou arrêt sûr, jamais de collision | non |
| `test_integration_ros.py` | les vrais nœuds ensemble : `drive_mux`, `serial_bridge` sur un faux port série avec le Pico émulé, `odometry_node`, `local_navigator` | oui |
| `test_flake8.py`, `test_pep257.py`, `test_copyright.py` | style (modèles ROS) | — |

Les tests de style échouaient déjà avant l'intégration, à cause du style des fichiers de l'équipe (guillemets doubles, lignes longues). Les nouveaux fichiers passent flake8 sans erreur.

## Réglages (`config/`)

| Fichier | Rôle |
|---|---|
| `slam.yaml` | slam_toolbox, celui de l'équipe, utilisé tel quel par `slam_launch.py` et `robot_launch.py` |
| `nav.yaml` | `local_navigator` : géométrie de la voiture et paramètres de la navigation (marges, vitesses, demi-tour…) |
| `slam.rviz`, `navigation.rviz` | vues RViz (carte seule, ou carte + passages + θ_cible + trajectoire) |

**À mesurer sur la voiture** :
- dans `nav.yaml` : `laser_x` (et les arguments `laser_*` du lancement), `track`, `width`, `front_overhang`, `rear_overhang` ;
- sur la piste : vérifier que les tuyaux de VMC sont bien vus par le LiDAR.

## Limites connues

- **Testé** dans une machine Linux Ubuntu 24.04 avec ROS 2 Jazzy, comme le Pi, avec le LiDAR et le Pico simulés.
- **Pas testé** : sur la vraie voiture, et avec le vrai pilote `rplidar_ros` (absent de la machine de test). La composition du lancement en mode réel a été vérifiée sans l'exécuter.
- **Demi-tour en impasse** : un bug a été corrigé (l'angle de marche arrière était cumulé sur tout le demi-tour au lieu d'être compté par manœuvre, ce qui faisait abandonner la voiture dès 1,3 m de large), et le coin avant qui balaie pendant la marche arrière est maintenant surveillé. Résultats en simulation, 12 essais par largeur :
  - 1,6 m, 1,3 m, 1,1 m et 1,0 m : 12/12 réussis ;
  - 0,9 m : 6/12 réussis, les 6 autres terminés par un arrêt de sécurité ;
  - 0,8 m : arrêt de sécurité à chaque fois ;
  - aucune collision.

  Dans le système ROS complet : 3/3 réussis (impasse de 1,6 m).
- **Mode course** : l'optimisation n'utilise que les murs vus à moins de 2 m pendant le tour 1. Une personne ou un objet présent sur la piste pendant le tour 1 sera pris pour un mur. La trajectoire ne s'écarte pas de plus de `opt_max_shift` (0,8 m) du chemin du tour 1. Le simulateur ne modélise pas l'adhérence des pneus : sur la vraie piste, mesurer `a_lat_max`, `a_max` et `d_max`, et monter `race_v_max` progressivement.
- **Pas encore fait** : les deux moteurs reçoivent toujours la même consigne (pas de différentiel électronique). `/nav/wheel_speeds_ideal` montre seulement les vitesses théoriques.
