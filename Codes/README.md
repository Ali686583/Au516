# Codes/ : le programme du Pico

Ce dossier contient le code qui tourne sur le **Raspberry Pi Pico**, le petit microcontrôleur qui pilote les moteurs et la direction. Il est écrit en **MicroPython** (`machine`, `utime`) : on le copie sur le Pico, il ne tourne pas sur le Raspberry Pi.

## Le rôle du Pico, pas à pas

1. Il reçoit les ordres du Raspberry Pi par le câble série (UART, 115200 bauds, broches 0 et 1).
2. Il applique la vitesse aux moteurs (carte moteurs en I2C) et l'angle au servo de direction (broche 18).
3. Toutes les 20 ms, il renvoie la valeur des encodeurs des roues au Raspberry Pi.
4. Sécurité : s'il ne reçoit plus d'ordre pendant 0,5 s, il arrête la voiture.

## Le « langage » entre le Pi et le Pico

| Sens | Message | Exemple | Signification |
|---|---|---|---|
| Pi → Pico | `C <vitesse> <servo>` | `C 20 1500` | Avance à la vitesse 20, roues droites |
| Pico → Pi | `E <encodeurG> <encodeurD>` | `E 1260 -1258` | Nombre total de crans de chaque roue (~1260 par tour) |

- Vitesse : de −10 à 50 (impulsions par 10 ms)
- Servo : de 1000 µs (tout à gauche, ~26°) à 2000 µs (tout à droite, ~21°), 1500 = tout droit

## Les fichiers

| Fichier | Rôle |
|---|---|
| `main.py` | **Programme principal**. Le Pico le lance tout seul au démarrage. Il fait les étapes 1 à 4 ci-dessus |
| `motor_driver.py` | Classe `MotorDriverI2C` qui parle à la carte moteurs : vitesse, lecture des encodeurs, niveau de batterie |
| `test_driver.py` | Test des moteurs : affiche la batterie et les encodeurs, puis fait avancer la voiture |
| `test_servo.py` | Test du servo de direction |
| `i2c_scan.py` | Liste les composants branchés sur le bus I2C (pour vérifier que la carte moteurs répond) |

## Côté Raspberry Pi

C'est le nœud `serial_bridge`, dans `Raspberry/au516_nav/`, qui envoie les `C ...` et lit les `E ...`.
