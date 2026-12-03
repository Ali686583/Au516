# AU516_SLAM_Navigation/au516_nav/config/ : les réglages

| Fichier | Pour quel nœud | Contenu |
|---|---|---|
| `nav.yaml` | `local_navigator` | Dimensions de la voiture (empattement, largeur, position du LiDAR), marge de sécurité, poids des critères de choix de direction, vitesses |
| `pico_bridge.yaml` | `pico_bridge` | Port série, calibration du servo et des roues pour l'odométrie |
| `slam_toolbox.yaml` | `slam_toolbox` | Réglages de la cartographie (résolution, distance entre mises à jour, fermeture de boucle) |

Après une modification, relancer `colcon build`. Les valeurs à mesurer sont listées dans `navigation/docs/calibration.md`.
