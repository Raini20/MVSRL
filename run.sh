#!/bin/bash
# Startet die Lösung mit einem Befehl: Docker-Image bauen (beim ersten Mal), Pakete bauen, starten.
#
#   bash run.sh demo [ibvs|pbvs|both] [1-8]  Durchlauf mit Kamerabildern (Standard: ibvs 3)
#                                            both: erst IBVS, dann PBVS vom selben Start
#   bash run.sh eval                      Evaluierung S1-S8, beide Regler, alle Verstärkungen
#   bash run.sh robustness                Robustheitstests
#
# Optionen (an beliebiger Stelle):
#   --novnc      Windows / macOS: Anzeige im Browser unter http://localhost:8080/vnc.html
#   --nvidia     Linux mit NVIDIA-GPU
#   --headless   ohne Gazebo-Fenster und ohne Bildanzeige
set -e
cd "$(dirname "$0")"

service=sim
compose=(docker compose)
launch_args=()
novnc=false
args=()
for arg in "$@"; do
    case "$arg" in
        --novnc) novnc=true ;;
        --nvidia) service=sim-nvidia ;;
        --headless) launch_args+=(gazebo_gui:=false show_image:=false) ;;
        *) args+=("$arg") ;;
    esac
done

mode=${args[0]:-demo}
case "$mode" in
    demo) launch_args+=(controller:="${args[1]:-ibvs}" start:="${args[2]:-3}") ;;
    eval|robustness) ;;
    *) sed -n '2,14p' "$0"; exit 1 ;;
esac

if $novnc; then
    compose+=(-f docker-compose.novnc.yml)
    "${compose[@]}" up -d novnc
    echo "Anzeige: http://localhost:8080/vnc.html"
elif command -v xhost > /dev/null; then
    xhost +local:docker > /dev/null || true
fi

tty=()
[ -t 0 ] || tty=(-T)

"${compose[@]}" run --rm "${tty[@]}" "$service" bash -c \
    "cd /ws/student && colcon build --symlink-install && source install/setup.bash \
     && ros2 launch vs_common vs.launch.py mode:=$mode ${launch_args[*]}"
