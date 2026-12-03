# au516_nav_integre/launch/ : les lancements

| Fichier | Où | Ce qu'il démarre |
|---|---|---|
| `robot_launch.py` | Pi | **Tout le robot en une commande** : LiDAR, `serial_bridge`, `odometry_node`, `slam_toolbox`, `drive_mux`, `local_navigator`. La navigation attend la touche `n` de `move` (ou `/nav/enable`) |
| `slam_launch.py` | Pi | La version de l'équipe : LiDAR + Pico + odométrie + carte, sans navigation |
| `display_launch.py` | PC | RViz. Option `config:=navigation.rviz` pour voir la navigation |

Exemples :
```bash
ros2 launch au516_nav robot_launch.py                    # vrai robot
ros2 run au516_nav move                                  # 2e terminal : clavier, n = autonome
ros2 launch au516_nav robot_launch.py sim:=true autostart:=true scenario:=ring   # sans robot
ros2 launch au516_nav robot_launch.py race:=true         # mode course
```
