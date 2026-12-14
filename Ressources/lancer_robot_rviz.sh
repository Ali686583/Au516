#!/usr/bin/env bash
# Lance le robot (sur le Pi, via SSH) et RViz2 (sur ce PC) en une seule commande.
# À lancer dans WSL (Ubuntu), sur le PC connecté au réseau du robot.
#
#   bash Ressources/lancer_robot_rviz.sh                       # lancement par défaut
#   bash Ressources/lancer_robot_rviz.sh navigation:=false     # arguments passés à robot_launch.py
#   bash Ressources/lancer_robot_rviz.sh race:=true v_max:=0.3 race_v_max:=0.4
#
# Ctrl+C : arrête le lancement sur le robot (comme un Ctrl+C dans sa session SSH), puis
# ferme RViz2.
#
# Prérequis sur ce PC : ROS 2 Jazzy, et l'espace de travail ~/au516_ws compilé (il fournit
# la vue RViz config/navigation.rviz). WSL en mode réseau "mirrored" pour voir les topics du
# robot. Variables optionnelles : PI (défaut pi@192.168.5.1), RVIZ_CONFIG (défaut navigation,
# ou slam), PI_WS (espace de travail du Pi à utiliser, défaut au516_integre_ws, rempli par
# push_integre_to_pi.sh ; PI_WS=ros2_ws pour la version de Raspberry/au516_nav).

PI="${PI:-pi@192.168.5.1}"
PI_WS="${PI_WS:-au516_integre_ws}"
RVIZ_CONFIG="${RVIZ_CONFIG:-navigation}"

source /opt/ros/jazzy/setup.bash
source ~/au516_ws/install/setup.bash || {
    echo "Espace de travail ~/au516_ws introuvable : le compiler d'abord (colcon build)." >&2
    exit 1
}
CONFIG_FILE="$(ros2 pkg prefix au516_nav)/share/au516_nav/config/${RVIZ_CONFIG}.rviz"

rviz2 -d "$CONFIG_FILE" > /tmp/au516_rviz.log 2>&1 &
RVIZ_PID=$!
trap 'kill "$RVIZ_PID" 2>/dev/null' EXIT

echo "RViz2 ouvert sur ce PC (journal : /tmp/au516_rviz.log)."
echo "Lancement sur le robot ($PI, ~/$PI_WS) : robot_launch.py $*"
echo "Ctrl+C pour tout arrêter."
# -t : terminal sur le robot, pour que Ctrl+C y arrive comme dans une session SSH normale
ssh -t "$PI" "source /opt/ros/jazzy/setup.bash && source ~/$PI_WS/install/setup.bash && \
ros2 launch au516_nav robot_launch.py $*"
