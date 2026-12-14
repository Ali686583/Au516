#!/usr/bin/env bash
# Envoie le paquet intégré (navigation/au516_nav_integre) sur le Pi et le recompile.
# À lancer dans WSL (Ubuntu), depuis n'importe où, sur le PC connecté au réseau du robot :
#
#   bash Ressources/push_integre_to_pi.sh
#
# 1. sauvegarde le paquet actuel du Pi dans ~/au516_nav_sauvegarde_<date> (retour arrière :
#    recopier ce dossier dans ~/ros2_ws/src/AU516/au516_nav puis recompiler) ;
# 2. copie le paquet (sans __pycache__) dans ~/ros2_ws/src/AU516/au516_nav ;
# 3. recompile au516_nav sur le Pi.
#
# Le paquet intégré remplace celui de Raspberry/au516_nav (même nom, même dossier sur le Pi).
# Pas de mot de passe dans ce script : ssh le demande, ou utiliser une clé
# (ssh-keygen puis ssh-copy-id pi@192.168.5.1, une seule fois).
# Variable optionnelle : PI (défaut pi@192.168.5.1).

set -euo pipefail

PI="${PI:-pi@192.168.5.1}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOCAL="$HERE/../navigation/au516_nav_integre/"
REMOTE="ros2_ws/src/AU516/au516_nav"

command -v rsync > /dev/null || { echo "rsync manquant : sudo apt install rsync" >&2; exit 1; }

# Une seule connexion SSH réutilisée (le mot de passe n'est demandé qu'une fois)
CTL="/tmp/au516_ssh_$$"
SSH=(ssh -o ControlMaster=auto -o ControlPath="$CTL" -o ControlPersist=60)
trap '"${SSH[@]}" -O exit "$PI" 2> /dev/null || true' EXIT

STAMP="$(date +%F_%H%M)"
echo "1/3 Sauvegarde sur le Pi : ~/au516_nav_sauvegarde_$STAMP"
"${SSH[@]}" "$PI" "if [ -d ~/$REMOTE ]; then cp -r ~/$REMOTE ~/au516_nav_sauvegarde_$STAMP; fi"

echo "2/3 Copie de navigation/au516_nav_integre vers $PI:~/$REMOTE"
rsync -av -e "${SSH[*]}" --exclude '__pycache__' --exclude '*.pyc' "$LOCAL" "$PI:$REMOTE/"

echo "3/3 Compilation sur le Pi"
"${SSH[@]}" "$PI" "source /opt/ros/jazzy/setup.bash && cd ~/ros2_ws && \
colcon build --packages-select au516_nav"

echo
echo "Terminé. Lancement : bash Ressources/lancer_robot_rviz.sh race:=true race_v_max:=0.4"
echo "Retour arrière : la sauvegarde est dans ~/au516_nav_sauvegarde_$STAMP sur le Pi."
