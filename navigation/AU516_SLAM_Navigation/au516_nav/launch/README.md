# AU516_SLAM_Navigation/au516_nav/launch/ : les lancements

Ils s'emboîtent comme des poupées russes :

| Fichier | Ce qu'il démarre |
|---|---|
| `robot.launch.py` | Le **matériel** : LiDAR (`/scan`), position du LiDAR (TF `base_link → laser`), `pico_bridge` (`/odom`) |
| `slam.launch.py` | **slam_toolbox** : construit `/map` et publie le TF `map → odom` |
| `navigation.launch.py` | **local_navigator**, le pilote automatique |
| `bringup.launch.py` | **Tout sur le robot** : `robot` + `slam` + `navigation` (+ RViz en option) |
| `sim.launch.py` | **Tout sans robot** : `sim_2d` à la place du matériel, + SLAM + navigation + RViz. Exemple : `ros2 launch au516_nav sim.launch.py scenario:=D_zigzag` |
