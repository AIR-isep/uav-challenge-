#!/usr/bin/env bash
# Scénario complet en une commande : isep_vtol décolle, fait la trajectoire A, s'arrête en
# stationnaire et largue le petit drone, qui cherche la personne et revient 2 m sous lui.
#
#   sim/largage_mini.sh                 # avec la fenêtre Gazebo
#   sim/largage_mini.sh gui:=false      # sans fenêtre ; autres arguments passés à ros2 launch
#
# Départ automatique 10 s après la prise du GPS par l'EKF d'isep_vtol. Ctrl-C pour tout arrêter.
# Suivre le petit drone : ros2 topic echo /isep_mini/mission_state (autre terminal, ROS sourcé)
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENV="${ARDUPILOT_VENV:-$HOME/venv-ardupilot}"

# pymavlink (armement du petit drone) vient du venv ArduPilot
if [[ -f "$VENV/bin/activate" ]]; then source "$VENV/bin/activate"; fi
source /opt/ros/jazzy/setup.bash
source "$REPO/ros2_ws/install/setup.bash"

exec ros2 launch isep_bringup sim.launch.py mission_file:=02_largage_mini.waypoints auto_start:=true "$@"
