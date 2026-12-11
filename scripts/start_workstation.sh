#!/usr/bin/env bash
# Project 3 layout (tmux). Gazebo opens with PX4; QGroundControl and the dashboard are separate windows.
#   px4      : PX4 SITL + Gazebo x500 (the pxh> shell lives here: try `commander status`)
#   ros      : MicroXRCEAgent + spoof detector + injector + MQTT bridge (ATTACK=none|jump|ramp|drag)
#   mission  : MAVSDK box flight over MAVLink
#   ground   : mosquitto broker | raw MQTT feed | detector status
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
WS="$HERE/drone_ws"
ATTACK=${ATTACK:-drag}
S=drone
SRC="source /opt/ros/jazzy/setup.bash && source $WS/install/setup.bash"
tmux has-session -t $S 2>/dev/null && exec tmux attach -t $S

tmux new-session -d -s $S -n px4
tmux send-keys -t $S:px4 "cd ~/PX4-Autopilot && make px4_sitl gz_x500" C-m

tmux new-window -t $S -n ground
tmux send-keys -t $S:ground "mosquitto -c $HERE/ground_station/mosquitto.conf -v" C-m
tmux split-window -h -t $S:ground
tmux send-keys -t $S:ground.1 "sleep 3 && mosquitto_sub -h localhost -t 'drones/#' -v" C-m

tmux new-window -t $S -n ros
tmux send-keys -t $S:ros "$SRC && sleep 20 && ros2 launch drone_spoof_detection spoof_detection.launch.py attack:=$ATTACK" C-m
tmux split-window -v -t $S:ros
tmux send-keys -t $S:ros.1 "$SRC && sleep 30 && ros2 topic echo /spoof_detector/status --field data" C-m

tmux new-window -t $S -n mission
tmux send-keys -t $S:mission "$SRC && sleep 40 && ros2 run drone_spoof_detection mission --laps 3" C-m

tmux select-window -t $S:px4
echo "Dashboard: open $HERE/ground_station/dashboard.html in a browser"
exec tmux attach -t $S
