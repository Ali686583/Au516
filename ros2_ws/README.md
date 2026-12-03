# ros2_ws/ : un espace de travail ROS 2

Un **workspace** ROS 2 est le dossier où l'on compile les paquets. Il a toujours la même forme :

| Dossier | Rôle | Qui le crée ? |
|---|---|---|
| `src/` | Le **code source** des paquets (`AU516/`, `rplidar_ros/`) | Nous |
| `build/` | Fichiers intermédiaires de compilation | `colcon build`, automatiquement |
| `install/` | Les programmes prêts à lancer | `colcon build`, automatiquement |
| `log/` | Les journaux de compilation | `colcon build`, automatiquement |

## Pas à pas

1. On met les paquets dans `src/`.
2. On compile depuis la racine du workspace : `colcon build`
3. On « active » le résultat dans le terminal : `source install/setup.bash`
4. On peut lancer : `ros2 run ...` ou `ros2 launch ...`

## À savoir

- Ce dossier est une **copie du workspace du Pi** : il a été compilé sur le Pi, sous Linux, et il est là pour référence.
- `build/`, `install/` et `log/` sont régénérés à chaque compilation : on n'y modifie jamais rien à la main.
- Le code de l'équipe à modifier se trouve dans `Raspberry/au516_nav/`, pas ici.
