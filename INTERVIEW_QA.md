# Project 3: Drone Telemetry & GPS-Spoofing Detection

> **Deeper interview Q&A.** The workstation walkthrough (setup, screen, step-by-step workflow, commands) is in [README.md](README.md). Paths in the tables below are relative to the workspace `src/` folder.


**Stack:** PX4 SITL · Gazebo Harmonic (x500) · ROS 2 Jazzy · uXRCE-DDS (px4_msgs) · MAVLink (MAVSDK) · MQTT (paho, Mosquitto)

## 30-second pitch

> "I run a PX4 quadcopter in Gazebo SITL and stream its telemetry two ways. Raw uORB topics come into ROS 2 over uXRCE-DDS,
> and a ground-station feed goes out over MQTT. A ROS 2 node detects GPS spoofing with IMU dead reckoning. A spoofer can fake
> what the GPS receiver reports, but it can't fake what the accelerometer feels. So I integrate the IMU from a trusted GPS anchor
> and flag the GPS when it drifts further from that prediction than IMU error can explain. Step and ramp attacks are caught
> within a fraction of a second. I also measured the limit: a slow drag-off below about 0.5 m/s² hides inside the IMU's own drift."

## Architecture

```mermaid
flowchart LR
  subgraph SITL
    PX4[PX4 autopilot<br/>EKF2, uORB] --- GZ[Gazebo x500]
  end
  PX4 -- uXRCE-DDS UDP 8888 --> AG[MicroXRCEAgent]
  AG -- /fmu/out/sensor_combined<br/>/fmu/out/vehicle_attitude --> DET[spoof_detector]
  AG -- /fmu/out/vehicle_gps_position --> INJ[gps_spoof_injector<br/>shadow mode]
  INJ -- /spoof/vehicle_gps_position --> DET
  DET -- /spoof_detector/status, /alarm --> BR[mqtt_telemetry_bridge]
  AG -- local position, status, GPS --> BR
  BR -- drones/id/telemetry QoS0<br/>drones/id/alerts QoS1<br/>drones/id/status retained+LWT --> MQ[(Mosquitto)]
  MS[mission.py MAVSDK] -- MAVLink UDP 14540 --> PX4
  QGC[QGroundControl] -- MAVLink 14550 --> PX4
```

## Files and what to say about each

| File | What it does | Talking point |
|---|---|---|
| `dead_reckoning.py` | Detector core (ROS-free) | Anchor → integrate IMU → normalised residual vs a **time-growing** error bound → debounce → latch. |
| `geo.py` | NED tangent plane, quaternion rotation, specific force → NED accel | `a_ned = R(q)·f_body + [0,0,g]`. At rest the accelerometer reads −g on FRD z. |
| `spoof_detector_node.py` | ROS 2 wrapper | `BEST_EFFORT` QoS to match PX4. Uses PX4 µs timestamps, not receive time. |
| `attacks.py` / `gps_spoof_injector.py` | jump / ramp / drag attacks | Shadow mode: PX4 flies on real GPS, only the detector sees the fake. Safe and repeatable. |
| `mqtt_telemetry_bridge.py` | ROS 2 → MQTT | Topic design, QoS 0 vs 1, retained status + Last Will, async connect with back-off. |
| `mission.py` | MAVSDK box flight | MAVLink for commands, DDS for high-rate sensors: why both. |
| `test/test_detector.py` | 20 tests on synthetic flights | No false alarms in 5 × 10 min clean flights. Every attack profile is caught. The limit case is documented. |

## How to run

The quickest path is `bash scripts/install_deps.sh` followed by `bash scripts/start_workstation.sh`. The manual steps are:

```bash
# PX4 + agent (once)
git clone https://github.com/PX4/PX4-Autopilot.git --recursive && cd PX4-Autopilot
bash ./Tools/setup/ubuntu.sh && make px4_sitl gz_x500        # terminal 1
# Micro XRCE-DDS Agent: build from source or `sudo snap install micro-xrce-dds-agent`
# px4_msgs: clone the branch matching your PX4 version into ~/ros2_ws/src
sudo apt install mosquitto mosquitto-clients python3-paho-mqtt && pip install mavsdk

ros2 launch drone_spoof_detection spoof_detection.launch.py attack:=drag   # terminal 2
ros2 run drone_spoof_detection mission                                      # terminal 3
mosquitto_sub -t 'drones/#' -v                                              # terminal 4
ros2 topic echo /spoof_detector/status
ros2 service call /spoof_detector/reset std_srvs/srv/Trigger                # acknowledge alarm
```

## How the detector works (be ready to whiteboard this)

1. **Anchor** on a trusted GPS fix: position p₀ and velocity v₀ at t₀.
2. **Predict** with the IMU: `a_ned = R(q)·f_body + g`, then integrate to get v_pred and p_pred.
3. **Residuals** at each GPS fix (horizontal): `r_p = |p_gps − p_pred|` and `r_v = |v_gps − v_pred|`.
4. **Expected error grows with time since the anchor:**
   `σ_p(dt) = √(2σ_gps² + (½·σ_acc·dt²)²)` and `σ_v(dt) = √(2σ_vel² + (σ_acc·dt)²)`.
   The factor of 2 is there because the anchor fix and the current fix are both noisy.
5. **Test:** `z = max(r_p/σ_p, r_v/σ_v) > k (= 4)` for 3 consecutive fixes gives **SPOOFED** (latched).
6. **Re-anchor** only while healthy and only every 5 s. If the detector re-anchored on every fix, a slow spoofer could pull the anchor along with it.
7. **Instant jump gate:** if a position step is larger than 10 m beyond what the GPS's own velocity explains, alarm immediately.

## Results on the synthetic test flight (`test/test_detector.py`, reproducible)

200 Hz IMU with a 0.03 m/s² bias and 0.05 m/s² noise, 10 Hz GPS with 0.3 m / 0.05 m/s noise, manoeuvring up to 0.8 m/s²:

| Attack (onset at t = 60 s) | Detection latency |
|---|---|
| Step 40 m | first spoofed fix (jump gate) |
| Step 6 m (below jump gate) | 0.2 s |
| Ramp 2 m/s, position + velocity spoofed consistently | 0.2 s |
| Ramp 1.5 m/s, position only | 2.2 s |
| Drag-off 1.0 m/s² | 0.9 s |
| Drag-off 0.5 m/s² | 2.3 s |
| Drag-off ≤ 0.4 m/s² | **not detected** (inside the IMU error budget) |
| Clean flight, 5 runs × 10 min | 0 alarms |

These are **synthetic** numbers. Re-measure in SITL and quote those. SITL IMU noise and attitude error differ.

## Design decisions (the "why" questions)

**1. Why IMU dead reckoning?**
The IMU is self-contained and can't be spoofed by RF. It is the one sensor on every drone that is independent of GNSS.
The weakness is drift: position error grows with t², so it only works as a short-horizon reference. That is why the detector re-anchors.

**2. What is the fundamental detection limit?**
A constant-acceleration drag-off offsets position by ½·a_s·t², the same shape as IMU drift (½·σ_acc·t²).
If a_s is less than about k·σ_acc, no window length separates them. σ_acc is the accelerometer bias plus g × attitude error, and 0.5° of tilt error alone
is about 0.09 m/s². To push the limit down you need a better IMU or an independent source: optical flow/VIO, multi-antenna GNSS (angle of arrival),
or receiver-level signal checks such as C/N0 uniformity and AGC jumps.

**3. Why latch the alarm?**
During holdover the bound σ_p(t) keeps growing, so the residual would eventually fall back under the threshold and the alarm would clear itself.
A safety alarm should be acknowledged by an operator (`/spoof_detector/reset`), not time out.

**4. Why compare velocity as well as position?**
A careful spoofer keeps position and velocity consistent, but the onset of a ramp is still a velocity step the IMU never felt.
The velocity test catches it in about 0.2 s, while the position residual needs a few seconds to grow.

**5. Why shadow mode for the attack?**
Spoofing PX4's real GPS input makes EKF2 fly the drone somewhere else, which is unsafe even in SITL and not repeatable.
Shadow mode isolates the question "does the detector see it?". The next step is closed-loop: feed the spoofed fix to EKF2 and check that failsafe triggers.

**6. Why BEST_EFFORT QoS?**
PX4's uXRCE-DDS client publishes best-effort. A RELIABLE subscriber is QoS-incompatible and receives nothing, with no error.
`ros2 topic info -v` shows the mismatch.

**7. Why uXRCE-DDS and MAVLink?**
- uXRCE-DDS gives raw uORB topics at full rate (IMU at around 200 Hz) as typed ROS 2 messages. That is what the detector needs.
- MAVLink is the standard command and telemetry link for ground stations and mission control (arm, takeoff, goto, RTL). It works over low-bandwidth radios.

**8. MQTT design: QoS and retained messages?**
- Telemetry is QoS 0: the newest sample supersedes the old one, so a retransmission is wasted bandwidth.
- Alerts are QoS 1, at-least-once delivery. The consumer must be idempotent, so the alert includes a timestamp.
- `status` is retained and is also the Last Will (`offline`), so a dashboard that connects late immediately knows whether the drone is alive.
- The connection is async with exponential back-off, so a broker outage never blocks the ROS executor.
- In production you would add TLS on port 8883, per-device credentials, and topic ACLs on the broker.

**9. Why PX4 timestamps instead of ROS time?**
IMU and GPS both carry FCU-boot microseconds, so integration uses one clock. Using ROS receive time would add DDS and Wi-Fi jitter straight into `dt`.

## Likely follow-up questions

- *What does PX4 itself do?* EKF2 runs innovation consistency checks on GPS (gates on the GPS position and velocity innovations) and can reject GNSS. Modern receivers also report `spoofing_state`, which the detector forwards. My detector is an independent second opinion.
- *Real IMU vs SITL?* Vibration (aliasing in the accelerometer), temperature-dependent bias, and attitude-estimate error all raise σ_acc. You would estimate σ_acc from logged flights (ULog) before setting k.
- *Why not a chi-square test on the full innovation?* That is the proper next step: a 4-DOF NIS on [r_pn, r_pe, r_vn, r_ve] with the full covariance instead of max(z). It also handles correlation between position and velocity.
- *CUSUM?* A cumulative-sum test on z would catch slow, persistent biases earlier than a per-sample threshold, at the cost of a tuned drift parameter.
- *Scaling to a fleet?* Use one MQTT prefix per vehicle, a shared broker cluster, and alert routing from the broker into an incident system.

## Your SITL results (fill in)

| Attack | Onset | First alarm | Latency | False alarms in clean flight |
|---|---|---|---|---|
| jump 50 m | | | | |
| ramp 2 m/s | | | | |
| drag 1.0 m/s² | | | | |
| none, 10 min box flight | – | – | – | |
