#!/usr/bin/env bash
# Project 3 dependencies: PX4 SITL, Micro XRCE-DDS Agent, px4_msgs, MQTT, MAVSDK.
# PX4's setup script installs Gazebo Harmonic and the build toolchain. Takes a while.
set -euo pipefail
PX4_BRANCH=${PX4_BRANCH:-release/1.16}      # px4_msgs MUST match the firmware branch
HERE="$(cd "$(dirname "$0")/.." && pwd)"

echo "== PX4-Autopilot ($PX4_BRANCH)"
[ -d ~/PX4-Autopilot ] || git clone -b $PX4_BRANCH --recursive https://github.com/PX4/PX4-Autopilot.git ~/PX4-Autopilot
bash ~/PX4-Autopilot/Tools/setup/ubuntu.sh
(cd ~/PX4-Autopilot && make px4_sitl)                   # first build only; `make px4_sitl gz_x500` to run

echo "== Micro XRCE-DDS Agent (PX4 <-> ROS 2 bridge)"
if ! command -v MicroXRCEAgent >/dev/null; then
  git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/xrce_agent
  cmake -S /tmp/xrce_agent -B /tmp/xrce_agent/build && make -C /tmp/xrce_agent/build -j"$(nproc)"
  sudo make -C /tmp/xrce_agent/build install && sudo ldconfig /usr/local/lib/
fi

echo "== MQTT broker + clients, MAVSDK"
sudo apt install -y mosquitto mosquitto-clients python3-paho-mqtt
pip install --user mavsdk pyserial

echo "== ROS 2 workspace (px4_msgs from source, matching branch)"
cd "$HERE/drone_ws"
[ -d src/px4_msgs ] || git clone -b $PX4_BRANCH https://github.com/PX4/px4_msgs.git src/px4_msgs
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install

cat << 'MSG'

QGroundControl (ground station GUI): download the Linux AppImage from qgroundcontrol.com, then
  sudo usermod -aG dialout $USER && sudo apt remove -y modemmanager
  sudo apt install -y gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl libfuse2 libxcb-xinerama0
  chmod +x QGroundControl*.AppImage   (log out and back in once for the dialout group)
Next: bash scripts/start_workstation.sh
MSG
