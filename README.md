# gps_spoofing_detection

A GPS consistency monitor for PX4 vehicles. It integrates IMU acceleration from a recent GPS fix and raises a latched alarm when subsequent fixes depart from that prediction by more than the expected error. The repository includes the detector, a ROS 2 node for PX4 topics, a repeatable attack injector for simulation and an MQTT status bridge.

Status: the detector core is tested on synthetic flights. The PX4 SITL pipeline is provided, but no recorded SITL results are included, and the detector has not been evaluated on flight data or a real receiver.

## Method

At a trusted fix the detector stores position and velocity, then propagates them with NED acceleration (attitude-rotated, gravity removed). At each new fix, `dt` seconds after the anchor, it compares horizontal residuals with their expected spread:

    sigma_p = sqrt(2 * s_pos^2 + (0.5 * s_acc * dt^2)^2)
    sigma_v = sqrt(2 * s_vel^2 + (s_acc * dt)^2)
    z = max(|dp| / sigma_p, |dv| / sigma_v)

| State | Condition |
|---|---|
| OK | `z <= 4`. Re-anchors every 5 s |
| SUSPECT | `z > 4` |
| SPOOFED | `z > 4` for three consecutive fixes, or a step of more than 10 m that the reported velocity does not explain. Latched until reset |

Defaults are `s_pos` 0.5 m (the receiver's `eph` if larger), `s_vel` 0.1 m/s and `s_acc` 0.1 m/s^2. They are set in [`detector.yaml`](drone_ws/src/drone_spoof_detection/config/detector.yaml).

The detection floor follows from the model. Both the prediction error and a constant-acceleration drag-off grow with `dt^2`, so an attack slower than roughly `k * s_acc` = 0.4 m/s^2 is indistinguishable from accelerometer error. `s_acc` includes attitude error: half a degree of tilt already contributes 0.09 m/s^2.

Re-anchoring is a tradeoff. It bounds IMU drift, but an attack that stays under the threshold becomes part of the next anchor.

## Results on synthetic flights

    pip install numpy matplotlib pillow
    python3 demo/spoof_sim.py

A 101 s box flight with a 200 Hz IMU and 10 Hz GPS. The attack starts at 60 s.

| Input | Time to alarm |
|---|---|
| No attack | No alarm, maximum z of 1.91 |
| 50 m jump | First spoofed fix |
| 2 m/s ramp | 0.2 s |
| 1.0 m/s^2 drag-off | 1.0 s, 0.5 m offset |

| Drag-off acceleration, five seeds each | Detected | Mean latency | Offset at alarm |
|---|---|---|---|
| 0.30 m/s^2 and below | 0 of 5 within 41 s | | |
| 0.40 m/s^2 | 5 of 5 | 8.4 s | 14.1 m |
| 0.60 m/s^2 | 5 of 5 | 1.7 s | 0.9 m |
| 1.00 m/s^2 | 5 of 5 | 0.9 s | 0.4 m |

![Drag-off sweep](docs/demo/drag_sweep.png)

One clean flight does not establish a false-alarm rate.

    cd drone_ws/src/drone_spoof_detection && python3 -m pytest -q test       # 20 tests

## ROS 2 interface

| Name | Type | Use |
|---|---|---|
| `/fmu/out/sensor_combined`, `/fmu/out/vehicle_attitude` | `px4_msgs` | IMU and attitude |
| `/fmu/out/vehicle_gps_position` | `px4_msgs/SensorGps` | GPS, or the injector's copy during tests |
| `/spoof_detector/status`, `/spoof_detector/alarm` | `String` (JSON), `Bool` | Output |
| `/spoof_detector/reset` | `std_srvs/Trigger` | Operator acknowledgement |

PX4 timestamps are used throughout, so transport jitter does not enter the integration. Subscriptions are best effort to match PX4.

The injector publishes a modified copy of the GPS topic. PX4's own estimator continues to use the true signal, so the simulated flight is unaffected.

## Running in SITL

Requires Ubuntu with ROS 2 Jazzy. The script clones and builds PX4.

    bash scripts/install_deps.sh
    ATTACK=drag bash scripts/start_workstation.sh        # none, jump, ramp or drag

    ros2 topic echo /spoof_detector/status --field data
    ros2 service call /spoof_detector/reset std_srvs/srv/Trigger

`px4_msgs` must match the PX4 release. `ground_station/` holds a Mosquitto configuration and a browser dashboard for the MQTT bridge.

## Limitations

- Attacks below the acceleration floor are not detected. Lowering it requires a better IMU or an independent source such as visual odometry or signal-level checks.
- Vertical residuals are ignored.
- If spoofing is already active at the first fix, the anchor is wrong and only later inconsistency can be detected.
- An IMU gap longer than 0.2 s while healthy discards the prediction, and the next fix becomes the anchor unchecked.
- The monitor reports only. It does not switch navigation source or command the vehicle.

The ROS package manifest declares Apache-2.0. No license file is included.
