# Raspberry/ : le code du Raspberry Pi

Ce dossier contient le code qui tourne sur le **Raspberry Pi** de la voiture, c'est-à-dire son « cerveau ». Le Pi utilise **ROS 2 Jazzy**.

## Contenu

| Dossier | Rôle |
|---|---|
| `au516_nav/` | Le paquet ROS 2 de l'équipe : lecture du LiDAR, communication avec le Pico, odométrie, conduite au clavier, cartographie (SLAM) |

## Comment ce dossier arrive sur le Pi

Sur le Pi, le paquet est rangé dans `~/ros2_ws/src/AU516/au516_nav`. Pour faire les allers-retours entre le PC et le Pi, on utilise les scripts de `Ressources/` :

- `push_to_pi.ps1` envoie ce dossier sur le Pi ;
- `pull_from_pi.ps1` récupère la version du Pi.

Chaque sous-dossier a son propre `README.md`.
