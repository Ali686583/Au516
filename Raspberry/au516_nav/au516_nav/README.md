# au516_nav/au516_nav/ : le code des nœuds

Chaque fichier `.py` est un **nœud ROS 2**, c'est-à-dire un petit programme qui reçoit et/ou envoie des messages sur des **topics** (des « canaux » nommés comme `/scan` ou `/odom`).

`__init__.py` est vide : il indique seulement à Python que ce dossier est un module.

## Les nœuds, du capteur jusqu'au moteur

### 1. `serial_bridge.py` : le pont avec le Pico
- C'est le **seul** nœud qui ouvre le câble série du Pico (un port série ne peut être ouvert qu'une fois).
- Pico → Pi : il lit les lignes `E <encG> <encD>` et les publie sur **`/encoders`**.
- Pi → Pico : il écoute **`/cmd_drive`** `[vitesse, servo]` et envoie `C <vitesse> <servo>` au Pico.
- Il publie l'angle de direction réellement appliqué sur **`/steering_pwm`**.
- **Compensation du jeu de la direction** : les roues s'arrêtent environ 60 µs avant la position demandée, dans le sens où elles tournaient. Le nœud envoie donc 60 µs de plus dans ce sens au Pico pour qu'elles arrivent au bon endroit. Réglage : paramètre `steering_backlash_us` (60 par défaut, 0 pour désactiver).
- Sécurité : sans nouvelle commande pendant 0,3 s, il arrête la voiture.
- Lancement : `ros2 run au516_nav serial_bridge`

### 2. `odometry_node.py` : où est la voiture ?
- Il écoute `/encoders` et `/steering_pwm`.
- Étapes du calcul :
  1. Il calcule de combien de crans chaque roue a tourné depuis la dernière mesure.
  2. Il convertit les crans en mètres (roue de 6,8 cm de diamètre, 1260 crans par tour).
  3. Il convertit l'impulsion du servo en angle de braquage (mesuré : 26,4° au maximum à gauche, 21,4° au maximum à droite).
  4. Il applique le modèle « voiture » (Ackermann, empattement 17,2 cm) pour obtenir la rotation.
  5. Il met à jour la position (x, y, angle).
- Il publie **`/odom`** et le repère TF `odom → base_link`.
- Lancement : `ros2 run au516_nav odometry_node`

### 3. `move.py` : conduite au clavier
- Touches : `z`/`s` pour la vitesse, `q`/`d` pour la direction, `c` pour centrer les roues, `espace` pour s'arrêter. Les flèches marchent aussi.
- Il publie **`/cmd_drive`** toutes les 0,1 s.
- Il faut que `serial_bridge` tourne en même temps.
- Lancement : `ros2 run au516_nav move`

### 4. `Lidar_map.py` : voir le LiDAR dans un navigateur
- Il écoute **`/scan`**, convertit chaque mesure en point (x, y) et lance un mini site web sur le Pi.
- Sur le PC connecté au WiFi du robot, ouvre `http://192.168.5.1:8000`.
- Lancement : `ros2 run au516_nav lidar_map`

### 5. `conversion_2D.py` : exercice de conversion
- Il transforme chaque mesure du LiDAR (distance, angle) en point (x, y) avec `x = d·cos(a)` et `y = d·sin(a)`.
- Lancement : `ros2 run au516_nav conversion_2D`

### 6. `scan_viewer.py` : exemple du prof
- Il affiche dans la console le nombre de mesures de chaque scan.
- Lancement : `ros2 run au516_nav scan_viewer`

## Fichiers anciens ou en double

| Fichier | Remarque |
|---|---|
| `encoder_reader.py` | Ancienne version de la lecture des encodeurs, **remplacée par `serial_bridge`**. Il n'est pas dans `setup.py`. Ne pas le lancer en même temps que `serial_bridge` (même port série) |
| `Lidar map.py` | Copie de `Lidar_map.py` (avec une espace dans le nom) |
| `conversion_2D.py.save` | Sauvegarde automatique de l'éditeur `nano` |
