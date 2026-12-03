# corrections_au516_nav/au516_nav/ : nœud corrigé

| Fichier | Remplacerait | Correction |
|---|---|---|
| `move.py` | `Raspberry/au516_nav/au516_nav/move.py` | Publie sur `/cmd_drive` au lieu de `/pico_cmd` (sinon la voiture ne bouge pas) ; `q` braque à gauche (1000 µs) et `d` à droite |
