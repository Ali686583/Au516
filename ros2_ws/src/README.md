# ros2_ws/src/ : les sources du workspace

C'est ici que l'on range les paquets à compiler avec `colcon build`.

| Dossier | Contenu sur le Pi |
|---|---|
| `AU516/` | Le dépôt de l'équipe ; le paquet compilé est `AU516/au516_nav` (la copie à modifier est `Raspberry/au516_nav/`) |
| `rplidar_ros/` | Le pilote officiel du LiDAR RPLIDAR, qui publie `/scan` |

Dans ce dépôt GitHub, ces deux dossiers sont **vides** : git n'a enregistré qu'un lien vers un autre dépôt (comme un sous-module), pas leur contenu.
