# Au516

Projet Au516

Lien tuto : https://www.youtube.com/watch?v=_ouzuI_ZPLs

## La voiture en une phrase

Le **LiDAR** voit les murs, le **Raspberry Pi** réfléchit avec ROS 2, et le **Pico** fait tourner les moteurs et le servo de direction.

## L'arborescence

```
Au516_github/
├── Codes/        → programme du Pico (MicroPython) : moteurs, servo, encodeurs
├── Raspberry/    → paquet ROS 2 de l'équipe (au516_nav), qui tourne sur le Pi
├── ros2_ws/      → copie du workspace compilé du Pi (généré, ne pas modifier)
├── navigation/   → navigation autonome (travail d'Ali) : docs, algorithmes, paquet intégré
├── Ressources/   → sujet, cours, scripts pour se connecter au Pi et y envoyer le code
└── Idees/        → brouillons de conception
```

Chaque dossier contient un `README.md` qui l'explique pas à pas.
