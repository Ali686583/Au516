# launch/ : lancer plusieurs nœuds d'un coup

Un fichier **launch** évite d'ouvrir un terminal par programme : une seule commande démarre tout.

## `slam_launch.py` (à lancer sur le Pi)

```bash
ros2 launch au516_nav slam_launch.py
```

Il démarre, dans l'ordre :

1. **`rplidar_node`** : le pilote du LiDAR RPLIDAR C1, qui publie `/scan`.
   - Options : `lidar_port:=...` (port USB du LiDAR) et `lidar_scan_mode:=DenseBoost` ou `Standard`.
2. **`serial_bridge`** : la communication avec le Pico (encodeurs et commandes).
3. **`static_transform_publisher`** : indique où le LiDAR est fixé sur la voiture (repère `base_link → laser`).
   - Mesuré : le LiDAR est 18 cm devant l'essieu arrière (`x = 0.18`), centré (`y = 0`).
   - ⚠️ La hauteur (`z`) et l'orientation (`yaw`) restent à mesurer ou à vérifier (voir `Ressources/test_yaw_lidar.py`).
4. **`odometry_node`** : calcule la position de la voiture (`/odom`).
5. **`slam_toolbox`** : construit la carte `/map` avec les réglages de `config/slam.yaml`.

## `display_launch.py` (à lancer sur le PC)

```bash
ros2 launch au516_nav display_launch.py
```

- Il ouvre **RViz2** avec la configuration `config/slam.rviz` pour voir la carte et la voiture.
- Le PC doit être sur le WiFi du robot, avec le même `ROS_DOMAIN_ID` que le Pi.
- Sans compiler le paquet sur le PC : `rviz2 -d ../config/slam.rviz`
