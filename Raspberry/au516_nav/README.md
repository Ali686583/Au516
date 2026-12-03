# au516_nav : le paquet ROS 2 de la voiture

Un **paquet ROS 2** est un dossier qui regroupe des programmes (les « nœuds ») et la façon de les lancer.

## Les dossiers et fichiers, pas à pas

| Élément | Rôle |
|---|---|
| `package.xml` | **La carte d'identité** du paquet : son nom, sa version, et les autres paquets dont il a besoin (`rclpy`, `slam_toolbox`, `rplidar_ros`, `python3-serial`…) |
| `setup.py` | **La liste des programmes** qu'on peut lancer avec `ros2 run au516_nav <nom>`, et des fichiers à installer (launch, config) |
| `setup.cfg` | Indique à ROS où installer les programmes (ne pas modifier) |
| `resource/au516_nav` | Fichier vide qui sert de « marqueur » pour que ROS trouve le paquet (ne pas modifier) |
| `au516_nav/` | **Le code Python des nœuds** |
| `launch/` | Les scripts qui lancent **plusieurs nœuds d'un coup** |
| `config/` | Les **réglages** de la cartographie et de l'affichage |
| `test/` | Tests automatiques de style du code |

## Le chemin des informations

```
LiDAR ──/scan──────────────────────────────► slam_toolbox ──► carte /map
Pico ──série──► serial_bridge ──/encoders──► odometry_node ──/odom──┘
                      ▲          /steering_pwm ──┘
Clavier (move) ──/cmd_drive──┘ ──série──► Pico ──► moteurs + servo
```

## Compiler et lancer

```bash
cd ~/ros2_ws
colcon build --packages-select au516_nav
source install/setup.bash          # sur Mac (zsh) : source install/setup.zsh

ros2 launch au516_nav slam_launch.py     # sur le Pi : LiDAR + Pico + odométrie + carte
ros2 run au516_nav move                  # sur le Pi, dans un 2e terminal : conduite au clavier
ros2 launch au516_nav display_launch.py  # sur le PC : voir la carte dans RViz
```

> Sur Mac, n'utilise pas `--symlink-install` : avec la version de setuptools installée, la compilation échoue.
