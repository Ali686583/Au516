# AU516_SLAM_Navigation/au516_nav/test/ : tests automatiques

| Fichier | Ce qu'il vérifie | Besoin de ROS ? |
|---|---|---|
| `test_scenarios.py` | La voiture simulée réussit les scénarios A à G sans toucher de mur | Non |
| `test_map_memory.py` | La lecture de la carte SLAM et la mémoire des impasses | Non |
| `test_copyright.py`, `test_flake8.py`, `test_pep257.py` | Le style du code (générés par ROS) | Oui |

Lancement : `python3 -m pytest test/ -v` (ou `colcon test --packages-select au516_nav`).
