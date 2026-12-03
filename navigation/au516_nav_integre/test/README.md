# au516_nav_integre/test/ : tests automatiques

| Fichier | Ce qu'il vérifie | Besoin de ROS ? |
|---|---|---|
| `test_scenarios.py` | La voiture simulée réussit les scénarios A à G sans collision | Non |
| `test_uturn.py` | Le demi-tour en impasse réussit selon la largeur, sans collision | Non |
| `test_race.py` | Le mode course boucle les tours sur l'anneau | Non |
| `test_map_memory.py` | La lecture de la carte SLAM et la mémoire des impasses | Non |
| `test_drive.py` | La navigation et l'odométrie utilisent la même calibration (lue dans le code de la voiture) | Non |
| `test_integration_ros.py` | Les vrais nœuds communiquent entre eux, avec un faux Pico sur un faux port série | Oui (ignoré sinon) |
| `test_copyright.py`, `test_flake8.py`, `test_pep257.py` | Le style du code (générés par ROS) | Oui |

Lancement : `python3 -m pytest test/ -v` ou `colcon test --packages-select au516_nav`.
