# navigation/corrections_au516_nav/ : corrections proposées à l'équipe

Ce sont des **versions corrigées** de fichiers de `Raspberry/au516_nav`. Elles **ne sont pas utilisées** tant que personne ne les copie à la place des originaux. Chaque fichier a le même chemin que dans le paquet.

| Fichier | Correction |
|---|---|
| `au516_nav/move.py` | Le clavier publie sur `/cmd_drive` (lu par `serial_bridge`) ; `q` et `d` braquent du bon côté |
| `setup.py` | Déclare `move` et `lidar_map` pour `ros2 run` |
| `config/slam.yaml` | Un point de carte tous les 20 cm au lieu de 50 cm (piste petite) |
| `package.xml` | Déclare toutes les dépendances utilisées |
| `gitignore_racine.txt` | Proposition de `.gitignore` pour ne plus envoyer `build/`, `install/`, `log/` sur GitHub |

⚠️ Ces corrections datent d'avant certains commits récents de l'équipe : avant de copier un fichier, comparer avec la version actuelle (`git diff --no-index`).
