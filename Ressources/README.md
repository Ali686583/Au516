# Ressources/ : documents et outils du projet

## Documents

| Fichier | Contenu |
|---|---|
| `Moodle/AU516_Project_2026.pdf` | Le **sujet du projet** |
| `Moodle/vehicle_manipulation.pdf` | Le guide d'utilisation de la voiture |
| `Moodle/tuto_scp (1).md` | Tutoriel pour copier des fichiers entre le PC et le Pi avec `scp` |
| `Moodle/scan_viewer.py` | Exemple de nœud ROS 2 fourni par le prof (même fichier que dans `Raspberry/au516_nav/`) |
| `SLAM_2D.md` | Cours pas à pas sur le SLAM 2D |
| `nav_github_trouve` | Liens vers des codes de navigation d'autres équipes (compétition F1TENTH) |
| `Info_complementaires_...` | Mesures de la voiture (diamètre des roues : 6,5 cm) |
| `Commands list.ipynb` | Aide-mémoire des commandes : connexion au Pi, lancement du LiDAR et des nœuds |
| `AU516_calibration_rviz_commandes.pdf` | Les commandes pour calibrer la voiture et l'afficher dans RViz |
| `test_yaw_lidar.py` | Test de l'orientation du LiDAR : affiche l'angle de l'objet le plus proche (entre 15 et 40 cm). Une main devant doit donner environ 0°, à gauche +90°, à droite −90°. Sur le Pi : `python3 ~/test_yaw_lidar.py` |

## Scripts Windows (PowerShell)

À lancer depuis le PC connecté au WiFi du robot (Pi : `192.168.5.1`). Ils ont besoin de PuTTY.

| Script | Rôle |
|---|---|
| `connect_pi.ps1` | Ouvre un terminal SSH sur le Pi |
| `push_to_pi.ps1` | **Envoie** `Raspberry/au516_nav` vers le Pi (`~/ros2_ws/src/AU516/au516_nav`) |
| `pull_from_pi.ps1` | **Récupère** la version du Pi et **remplace** la copie locale |

Cycle de travail habituel :
1. Modifier le code sur le PC.
2. `push_to_pi.ps1`
3. Compiler et tester sur le Pi.
4. Si tu as modifié des fichiers directement sur le Pi : `pull_from_pi.ps1` avant de committer.
