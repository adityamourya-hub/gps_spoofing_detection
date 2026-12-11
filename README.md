# 3. Drone Telemetry & GPS-Spoofing Detection

**PX4 SITL · Gazebo · ROS 2 · MAVLink · MQTT** (résumé: Dec 2026 – Present)

> **This is a technical reconstruction of the workstation.** It shows what the setup, screen and workflow look like
> when this project is built with the code in this folder. Only describe what you have actually run. Because the
> project is marked *Present*, be ready to say exactly what works today and what is next (see the end of this page).

![Project 3 workstation screen](docs/screen_layout.png)

## Your workstation

**The same Ubuntu laptop, but with a simulated drone instead of a ground robot.** PX4, the real open-source flight-control
software, runs on your laptop in *software-in-the-loop* (SITL) mode. Gazebo simulates the quadcopter's physics and sensors.
Nothing flies physically.

| Area | What you see there | Why you look at it |
|---|---|---|
| **Gazebo** | The x500 quadcopter taking off and flying a box pattern | Physical behaviour: is it flying the mission? |
| **QGroundControl** | Map with the flight path, flight mode, arming, GPS satellites, battery; MAVLink Inspector | The pilot's / ground station's view of the vehicle |
| **Terminals** (tmux `drone`) | PX4 shell (`pxh>`), XRCE-DDS agent, detector logs, raw MQTT feed | Is data flowing? What did the detector decide and why? |
| **VS Code** | `dead_reckoning.py` (detector), MQTT bridge, attack injector | Where the logic lives |
| **Browser dashboard** | `ground_station/dashboard.html`: detector state, the *z* statistic over time, alerts | What a remote operator would see over MQTT |

`ATTACK=drag bash scripts/start_workstation.sh` opens the terminal layout and starts everything in order.

## What was installed?

| Software | Purpose | Installed by |
|---|---|---|
| Ubuntu 24.04 + ROS 2 Jazzy | Base | [`install_ros2_jazzy.sh`](../00_common_workstation/setup/install_ros2_jazzy.sh) |
| PX4-Autopilot (SITL) | The flight controller, running on the laptop | [`scripts/install_deps.sh`](scripts/install_deps.sh) (`Tools/setup/ubuntu.sh`) |
| Gazebo Harmonic | Simulates the drone and environment | installed by PX4's setup script |
| Micro XRCE-DDS Agent | Bridges PX4's internal topics (uORB) into ROS 2 | same (built from source) |
| px4_msgs | ROS 2 message definitions matching the PX4 version | same (**branch must match the firmware**) |
| MAVLink tools: QGroundControl, MAVSDK-Python | Ground station GUI; scripted missions | AppImage; `pip install mavsdk` |
| Mosquitto + paho-mqtt | MQTT broker and Python client for telemetry | apt |
| Python | Detector, injector, bridge, mission | – |

## What did your workspace look like?

```
03_drone_gps_spoofing_detection/
├── README.md · INTERVIEW_QA.md
├── docs/                          ← screen layout, pipeline, detector results
├── scripts/install_deps.sh        ← PX4, XRCE agent, px4_msgs, MQTT, MAVSDK
├── scripts/start_workstation.sh   ← tmux: px4 | ground | ros | mission
├── ground_station/
│   ├── mosquitto.conf             ← 1883 (MQTT) + 9001 (WebSockets)
│   └── dashboard.html             ← browser view of the MQTT feed
└── drone_ws/src/drone_spoof_detection/
    ├── drone_spoof_detection/dead_reckoning.py      ← the detector (ROS-free)
    ├── drone_spoof_detection/geo.py                 ← lat/lon → metres, quaternions, gravity
    ├── drone_spoof_detection/spoof_detector_node.py ← ROS 2 wrapper (px4_msgs, best-effort QoS)
    ├── drone_spoof_detection/attacks.py             ← jump / ramp / drag profiles
    ├── drone_spoof_detection/gps_spoof_injector.py  ← replays GPS with an attack (shadow mode)
    ├── drone_spoof_detection/mqtt_telemetry_bridge.py
    ├── drone_spoof_detection/mission.py             ← MAVSDK box flight (MAVLink)
    ├── config/detector.yaml · launch/spoof_detection.launch.py
    └── test/test_detector.py                        ← 20 tests
```

## How the system works

![Project 3 pipeline](docs/pipeline.png)

```
PX4 SITL (flight stack) <──> Gazebo (x500 physics: IMU, GPS, baro)
   │  MAVLink (UDP 14550/14540) ──> QGroundControl, mission.py (commands + telemetry)
   │  uXRCE-DDS (UDP 8888) ──> MicroXRCEAgent ──> ROS 2 topics /fmu/out/*
   v
sensor_combined (IMU 200 Hz) + vehicle_attitude ──┐
vehicle_gps_position ──> [spoof injector] ────────┼──> spoof_detector: compare GPS motion with IMU dead reckoning
                                                  │        │
                                                  │        v  OK / SUSPECT / SPOOFED (+ z, residuals)
                                                  └──> mqtt_telemetry_bridge ──> Mosquitto ──> dashboard / cloud
```

**The central idea:** a spoofer can make the GPS report any position, but it can't change what the accelerometer feels.
Integrate the IMU from a trusted GPS fix, and flag the GPS when it moves further from that prediction than IMU error can
explain. A flag is a **detection signal, not proof** of spoofing. Multipath, receiver glitches or a badly tuned IMU error
budget can also trigger it, which is why the alarm is debounced and needs an operator to acknowledge it.

## What did you actually do at the workstation?

**1. Install and build** (PX4 takes a while the first time)
```bash
cd 03_drone_gps_spoofing_detection && bash scripts/install_deps.sh
```

**2. Fly PX4 SITL by hand first**
```bash
cd ~/PX4-Autopilot && make px4_sitl gz_x500
pxh> commander takeoff          # in the PX4 shell; then: commander land
```
Open QGroundControl: it connects automatically over UDP 14550 and shows the vehicle on the map.

**3. Get PX4 topics into ROS 2**
```bash
MicroXRCEAgent udp4 -p 8888
ros2 topic list | grep fmu       # /fmu/out/sensor_combined, /fmu/out/vehicle_gps_position, ...
ros2 topic hz /fmu/out/sensor_combined
ros2 topic echo /fmu/out/vehicle_gps_position --once
```
*If topics are listed but `echo` prints nothing:* it's a QoS mismatch. PX4 publishes best-effort.

**4. Run the detector on clean flight (no attack)**
```bash
ros2 launch drone_spoof_detection spoof_detection.launch.py attack:=none
ros2 run drone_spoof_detection mission --laps 3          # MAVLink box flight
ros2 topic echo /spoof_detector/status --field data      # status should stay OK
```

**5. Inject an attack and watch it get caught**
```bash
ros2 launch drone_spoof_detection spoof_detection.launch.py attack:=drag   # starts 60 s after the first fix
```
*You should see:* `status OK -> SPOOFED  GPS disagrees with IMU dead reckoning`, the dashboard banner turn red, and an alert on MQTT.

**6. Watch the MQTT side**
```bash
mosquitto -c ground_station/mosquitto.conf -v
mosquitto_sub -t 'drones/#' -v                  # status (retained), telemetry, spoof, alerts
xdg-open ground_station/dashboard.html
```

**7. Acknowledge the alarm and repeat with other attacks**
```bash
ros2 service call /spoof_detector/reset std_srvs/srv/Trigger
# attack:=jump | ramp | drag ; record the detection latency for each
```

## Commands you should recognize

```bash
make px4_sitl gz_x500                     # PX4 SITL + Gazebo quadcopter
pxh> commander status | commander takeoff | listener vehicle_gps_position   # PX4 shell
MicroXRCEAgent udp4 -p 8888               # PX4 <-> ROS 2 bridge
ros2 topic list | grep fmu
ros2 topic info /fmu/out/sensor_combined -v      # check QoS: BEST_EFFORT
ros2 topic echo /spoof_detector/status --field data
ros2 service call /spoof_detector/reset std_srvs/srv/Trigger
mosquitto_sub -h localhost -t 'drones/#' -v
mosquitto_pub -h localhost -t test -m hello
python3 -m pytest -q test/                # detector tests, no PX4 needed
```

## How you tested it

- **Unit tests on synthetic flights** (no PX4): `python3 -m pytest -q test/` gives 20 tests. There are no false alarms in 5 × 10 min of clean
  flight, every attack profile is detected, and one test deliberately documents the case the detector *cannot* catch.
  Results plot: [`docs/detector_results.png`](docs/detector_results.png).
- **SITL clean flight:** box mission with `attack:=none`; count false alarms.
- **SITL attacks:** jump / ramp / drag injected 60 s after the first fix, with the same timing every run; record detection latency.
- **MQTT path:** kill the bridge and check the dashboard shows `offline` (Last Will); check alerts arrive at QoS 1.

| Attack (synthetic test flight) | Detection latency |
|---|---|
| Jump 40–50 m | first spoofed GPS fix |
| Ramp 2 m/s (position + velocity) | ~0.2 s |
| Drag-off 1.0 m/s² | ~0.9 s |
| Drag-off ≤ 0.4 m/s² | not detected: inside the IMU error budget |

These are synthetic numbers. Measure them again in SITL and quote those.

## Problems you would have hit

| Symptom | Cause | Fix |
|---|---|---|
| `/fmu/out/*` listed but callbacks never fire | QoS mismatch: PX4 publishes best-effort | Subscribe with BEST_EFFORT QoS |
| Message type errors on build or at runtime | px4_msgs branch doesn't match the PX4 firmware | Check out the matching `release/x.y` branch of both |
| No `/fmu` topics at all | Agent not running, or wrong port | `MicroXRCEAgent udp4 -p 8888`; PX4 log shows `uxrce_dds_client` status |
| Topic names differ from the docs | Newer PX4 adds version suffixes (e.g. `vehicle_status_v1`) | `ros2 topic list | grep fmu` and update `detector.yaml` |
| Detector false-alarms on aggressive manoeuvres | IMU error budget (`accel_sigma_ms2`) too small | Estimate it from logged clean flights |
| Alarm "clears itself" during a long attack | Holdover error bound keeps growing | Latch the alarm until an operator resets it |
| MAVSDK can't connect | Address format changed between versions | `udpin://0.0.0.0:14540` (new) vs `udp://:14540` (old) |

## Interview explanation

> "I used a software-in-the-loop setup to work with drone telemetry. PX4 SITL is the real flight-control software running
> on my laptop, Gazebo simulates the quadcopter, and MAVLink is how QGroundControl and my mission script talk to it.
> For the detector I brought PX4's raw IMU, attitude and GPS topics into ROS 2 over uXRCE-DDS. The idea is to compare
> how the GPS says the drone moved with what the IMU measured. A spoofer can fake GPS, but it can't fake the accelerometer.
> When the two disagree more than the IMU's own error can explain, the node raises an alert and publishes it over MQTT
> to a ground-station dashboard. It's a detection signal, not proof, and it has a known blind spot: very slow drag-off
> attacks hide inside normal IMU drift."

## Implemented vs in progress (say this honestly: the résumé says *Present*)

| Status | Item |
|---|---|
| ✅ in this repo, tested | Detector core with unit tests on synthetic flights; attack profiles; ROS 2 detector node; MQTT bridge with QoS / retained / Last Will; dashboard; MAVSDK mission; launch + tmux workflow |
| 🔄 to verify in your SITL runs | Topic names and QoS for your PX4 version; detection latency and false-alarm rate in SITL (fill in the table in `INTERVIEW_QA.md`) |
| ⏭ next steps | Closed-loop test (feed the spoofed GPS into PX4 EKF2 and check failsafe); a chi-square test on the full innovation instead of max(z); CUSUM for slow drifts; TLS + credentials on MQTT |

**If they push deeper:** [`INTERVIEW_QA.md`](INTERVIEW_QA.md) has the detector maths, the physical detection limit, and
the reasoning behind uXRCE-DDS vs MAVLink, MQTT QoS, and latching the alarm.
