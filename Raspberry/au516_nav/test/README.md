# test/ : tests automatiques

Ces trois fichiers sont créés automatiquement par ROS 2 avec chaque paquet Python. Ils ne testent pas le robot, seulement **la forme du code** :

| Fichier | Ce qu'il vérifie |
|---|---|
| `test_copyright.py` | Chaque fichier a un en-tête de licence |
| `test_flake8.py` | Le code respecte le style Python (PEP 8 : longueur des lignes, espaces…) |
| `test_pep257.py` | Les docstrings (commentaires `"""..."""`) sont bien écrites |

Lancement :

```bash
cd ~/ros2_ws
colcon test --packages-select au516_nav
colcon test-result --verbose
```
