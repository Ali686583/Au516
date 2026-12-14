#!/usr/bin/env bash
# Envoie le paquet intégré (navigation/au516_nav_integre) sur le Pi et le recompile.
# À lancer dans WSL (Ubuntu), depuis n'importe où, sur le PC connecté au réseau du robot :
#
#   bash Ressources/push_integre_to_pi.sh
#
# Le paquet va dans un espace de travail SÉPARÉ sur le Pi, ~/au516_integre_ws : la version de
# Raspberry/au516_nav (même nom de paquet, envoyée par push_to_pi.ps1 dans ~/ros2_ws) n'est pas
# touchée. Au lancement, c'est l'espace de travail « sourcé » qui choisit la version :
#   bash Ressources/lancer_robot_rviz.sh ...                      -> paquet intégré (ce script)
#   PI_WS=ros2_ws bash Ressources/lancer_robot_rviz.sh ...        -> version de ~/ros2_ws
#
# 1. sauvegarde le paquet déjà envoyé dans ~/au516_integre_sauvegarde_<date> ;
# 2. copie le paquet (sans __pycache__) dans ~/au516_integre_ws/src/au516_nav ;
# 3. le compile dans ~/au516_integre_ws.
# Pas de mot de passe dans ce script : ssh le demande, ou utiliser une clé
# (ssh-keygen puis ssh-copy-id pi@192.168.5.1, une seule fois).
# Variables optionnelles : PI (défaut pi@192.168.5.1), PI_WS (défaut au516_integre_ws).

set -euo pipefail

PI="${PI:-pi@192.168.5.1}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOCAL="$HERE/../navigation/au516_nav_integre/"
PI_WS="${PI_WS:-au516_integre_ws}"
REMOTE="$PI_WS/src/au516_nav"

command -v rsync > /dev/null || { echo "rsync manquant : sudo apt install rsync" >&2; exit 1; }

# Une seule connexion SSH réutilisée (le mot de passe n'est demandé qu'une fois)
CTL="/tmp/au516_ssh_$$"
SSH=(ssh -o ControlMaster=auto -o ControlPath="$CTL" -o ControlPersist=60)
trap '"${SSH[@]}" -O exit "$PI" 2> /dev/null || true' EXIT

STAMP="$(date +%F_%H%M)"
echo "1/3 Sauvegarde sur le Pi (si déjà envoyé) : ~/au516_integre_sauvegarde_$STAMP"
"${SSH[@]}" "$PI" "mkdir -p ~/$REMOTE && if [ -n \"\$(ls -A ~/$REMOTE)\" ]; then cp -r ~/$REMOTE ~/au516_integre_sauvegarde_$STAMP; fi"

echo "2/3 Copie de navigation/au516_nav_integre vers $PI:~/$REMOTE"
rsync -av -e "${SSH[*]}" --exclude '__pycache__' --exclude '*.pyc' "$LOCAL" "$PI:$REMOTE/"

echo "3/3 Compilation sur le Pi"
"${SSH[@]}" "$PI" "source /opt/ros/jazzy/setup.bash && cd ~/$PI_WS && \
colcon build --packages-select au516_nav"

echo
echo "Terminé. Lancement : bash Ressources/lancer_robot_rviz.sh race:=true race_v_max:=0.4"
echo "La version de ~/ros2_ws (Raspberry/au516_nav) n'a pas été touchée :"
echo "  PI_WS=ros2_ws bash Ressources/lancer_robot_rviz.sh ..."
