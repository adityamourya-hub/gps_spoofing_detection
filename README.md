# Drone Telemetry & GPS-Spoofing Detection

<!-- portfolio-context -->
**Research track — Verification.** Offline sensor-integrity evaluation using independent motion measurements. [Research index](https://github.com/adityamourya-hub).
<!-- /portfolio-context -->


A ground-station side project for detecting GPS spoofing on a drone: PX4 SITL flies a simulated quadcopter, telemetry flows into ROS 2, and a detector compares GPS motion against IMU dead reckoning — because a spoofer can fake the position report, but it can't fake what the accelerometer felt.

**Stack:** PX4 SITL · Gazebo (x500) · ROS 2 Jazzy · Micro XRCE-DDS · MAVLink · MQTT · Python.

## Demo: the detector catching attacks

![Drag-off attack being detected](docs/demo/drag_attack.gif)

Everything in this section comes from running `demo/spoof_sim.py` on 2026-12-12. It is an
**offline Python simulation, not PX4 SITL**. The detector (`SpoofDetector`, tuned as in
`config/detector.yaml`) and the attack profiles (`attacks.py`, with the injector's defaults)
are the repo's own code. The flight is the 40 m box that `mission.py` flies, here with a
synthetic 200 Hz IMU (bias + noise) and 10 Hz GPS, the same error model as `test/test_detector.py`.

In the animation the spoofer starts dragging the GPS position east at 1 m/s² at t = 60 s.
The IMU feels no such acceleration, so the alarm fires at t = 61.0 s, when the fake offset is
only 0.5 m. The red path then keeps drifting away from the real one.

**All four injector profiles.** Top: true path vs. what GPS reported. Bottom: the normalised
residual *z* against the k = 4 threshold. With no attack, *z* stays below 2 for the whole
101 s flight (no false alarm). Jump, ramp and drag attacks are flagged 0.0 s, 0.2 s and 1.0 s
after they begin.

![Attack overview](docs/demo/attacks_overview.png)

**The documented limit, measured.** Drag-off attacks gentler than k·σ_acc = 0.4 m/s² look like
IMU drift and were *not* detected in the remaining 41 s of flight. Stronger ones are caught
within about 1 s.

![Drag sweep](docs/demo/drag_sweep.png)

<details><summary>Unit tests + console output of the run</summary>

![Run log](docs/demo/run_log.png)

</details>

Reproduce with `pip install numpy matplotlib pillow && python3 demo/spoof_sim.py`.

<!-- SITL slot: add a screen recording of scripts/start_workstation.sh (PX4 SITL + Gazebo x500 +
     ground_station/dashboard.html showing the SPOOFED banner) as docs/demo/sitl_run.gif here. -->

The picture below is a drawn **illustration** of the intended workstation layout, not a screenshot:

![Workstation screen (illustration)](docs/screen_layout.png)

## The core idea

Integrate the IMU from a trusted GPS fix, and flag the GPS when it reports a position further from that prediction than IMU error can explain. When they disagree, you raise an alarm — debounced, and requiring operator acknowledgement, because a flag is a **detection signal, not proof**: multipath, receiver glitches or a badly tuned error budget can also trigger it.

```
PX4 SITL (flight stack) <──> Gazebo (x500 physics: IMU, GPS, baro)
   │  MAVLink (UDP 14550/14540) ──> QGroundControl, mission.py (commands + telemetry)
   │  uXRCE-DDS (UDP 8888) ──> MicroXRCEAgent ──> ROS 2 topics /fmu/out/*
   v
sensor_combined (IMU 200 Hz) + vehicle_attitude ──┐
vehicle_gps_position ──> [spoof injector] ────────┼──> spoof_detector: GPS motion vs IMU dead reckoning
                                                  │        │
                                                  │        v  OK / SUSPECT / SPOOFED (+ z, residuals)
                                                  └──> mqtt_telemetry_bridge ──> Mosquitto ──> dashboard / cloud
```

![Pipeline](docs/pipeline.png)

## Repository layout

```
├── README.md
├── INTERVIEW_QA.md               ← detector maths, physical limits, design rationale
├── docs/                         ← screen layout, pipeline, detector results
├── scripts/
│   ├── install_deps.sh           ← PX4, XRCE agent, px4_msgs, MQTT, MAVSDK
│   └── start_workstation.sh      ← tmux: px4 | ground | ros | mission (ATTACK=drag ...)
├── ground_station/
│   ├── mosquitto.conf            ← 1883 (MQTT) + 9001 (WebSockets)
│   └── dashboard.html            ← browser view of the MQTT feed
└── drone_ws/src/drone_spoof_detection/
    ├── drone_spoof_detection/dead_reckoning.py      ← detector core (ROS-free)
    ├── drone_spoof_detection/geo.py                 ← lat/lon → metres, quaternions, gravity
    ├── drone_spoof_detection/spoof_detector_node.py ← ROS 2 wrapper (px4_msgs, best-effort QoS)
    ├── drone_spoof_detection/attacks.py             ← jump / ramp / drag profiles
    ├── drone_spoof_detection/gps_spoof_injector.py  ← replays GPS with an attack (shadow mode)
    ├── drone_spoof_detection/mqtt_telemetry_bridge.py
    ├── drone_spoof_detection/mission.py             ← MAVSDK box flight (MAVLink)
    ├── config/detector.yaml · launch/spoof_detection.launch.py
    └── test/test_detector.py                        ← 20 tests
```

## Getting started

### Install

```bash
bash scripts/install_deps.sh    # PX4-Autopilot (SITL), XRCE agent, px4_msgs, Mosquitto, MAVSDK
```

PX4's first build takes a while. `px4_msgs` must match the PX4 firmware version — check out the matching `release/x.y` branch of both.

### Fly first, then add the detector

```bash
# 1. PX4 SITL + Gazebo quadcopter
cd ~/PX4-Autopilot && make px4_sitl gz_x500
pxh> commander takeoff        # PX4 shell; then: commander land

# 2. Bridge PX4 topics into ROS 2
MicroXRCEAgent udp4 -p 8888
ros2 topic list | grep fmu    # /fmu/out/sensor_combined, /fmu/out/vehicle_gps_position, ...
ros2 topic hz /fmu/out/sensor_combined

# 3. Clean flight — detector should stay OK
ros2 launch drone_spoof_detection spoof_detection.launch.py attack:=none
ros2 run drone_spoof_detection mission --laps 3     # MAVLink box flight
ros2 topic echo /spoof_detector/status --field data
```

QGroundControl connects automatically over UDP 14550.

### Inject an attack

```bash
ATTACK=drag bash scripts/start_workstation.sh   # or:
ros2 launch drone_spoof_detection spoof_detection.launch.py attack:=drag
```

Attack profiles (`jump`, `ramp`, `drag`) start 60 s after the first GPS fix, replayed through a shadow-mode injector so the flight itself is unaffected. You'll see `status OK -> SPOOFED`, the dashboard banner turn red, and an alert on MQTT.

```bash
mosquitto -c ground_station/mosquitto.conf -v
mosquitto_sub -t 'drones/#' -v       # status (retained), telemetry, spoof, alerts
xdg-open ground_station/dashboard.html

# Acknowledge and repeat with other attacks
ros2 service call /spoof_detector/reset std_srvs/srv/Trigger
```

## Results (synthetic test flights)

| Attack | Detection latency |
|---|---|
| Jump 40–50 m | first spoofed GPS fix |
| Ramp 2 m/s (position + velocity) | ~0.2 s |
| Drag-off 1.0 m/s² | ~0.9 s |
| Drag-off ≤ 0.4 m/s² | **not detected** — inside the IMU error budget |

That last row is the honest part: slow drag-offs hide inside normal IMU drift. These are synthetic numbers — measure again in SITL for real figures. Plot: [`docs/detector_results.png`](docs/detector_results.png).

## Testing

```bash
cd drone_ws/src/drone_spoof_detection && python3 -m pytest -q test/   # 20 tests, no PX4 needed
```

The tests cover synthetic flights: no false alarms in 5 × 10 min of clean flight, every attack profile detected, plus one test that deliberately documents the case the detector *cannot* catch. In SITL: run `attack:=none` box missions to count false alarms, then each attack profile with fixed timing to record detection latency, and kill the MQTT bridge to verify the dashboard shows `offline` (Last Will) and alerts arrive at QoS 1.

## Things that bit me

| Symptom | Cause | Fix |
|---|---|---|
| `/fmu/out/*` listed but callbacks never fire | QoS mismatch: PX4 publishes best-effort | Subscribe with BEST_EFFORT QoS |
| Message type errors | px4_msgs branch doesn't match PX4 firmware | Match the `release/x.y` branch of both |
| No `/fmu` topics at all | Agent not running or wrong port | `MicroXRCEAgent udp4 -p 8888`; check `uxrce_dds_client` in PX4 log |
| Detector false-alarms on aggressive manoeuvres | `accel_sigma_ms2` error budget too small | Estimate it from logged clean flights |
| Alarm "clears itself" during a long attack | Holdover error bound keeps growing | Latch the alarm until operator reset |
| MAVSDK can't connect | Address format changed between versions | `udpin://0.0.0.0:14540` (new) vs `udp://:14540` (old) |

## Status

Working in SITL: detector, attack injector, MQTT bridge with QoS/retained/Last-Will, dashboard, MAVSDK mission, launch + tmux workflow.

Next steps, roughly in order: close the loop (feed spoofed GPS into PX4's EKF2 and check failsafe behaviour), replace the max-z test with a chi-square on the full innovation, add CUSUM for slow drifts, and put TLS + credentials on MQTT.

## Docs

- [`INTERVIEW_QA.md`](INTERVIEW_QA.md) — detector maths, the physical detection limit, and the reasoning behind uXRCE-DDS vs MAVLink and the MQTT design
- [`docs/`](docs/) — screen layout, pipeline diagram, detector results
