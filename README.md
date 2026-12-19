# Drone Telemetry & GPS-Spoofing Detection

<!-- portfolio-context -->
**Research track — Verification.** Offline sensor-integrity evaluation using independent motion measurements. [Research index](https://github.com/adityamourya-hub).
<!-- /portfolio-context -->

A ground-station project that detects **GPS spoofing** on a drone. PX4 SITL flies a simulated quadcopter, telemetry flows into ROS 2, and a detector compares GPS motion with **IMU dead reckoning**. A spoofer can fake the position report, but it can't fake what the accelerometer felt. Alerts and telemetry go out over MQTT to a browser dashboard.

**Stack:** PX4 SITL · Gazebo (x500) · ROS 2 Jazzy · Micro XRCE-DDS · px4_msgs · MAVLink / MAVSDK · MQTT (Mosquitto) · Python

| | |
|---|---|
| **Robot type** | Multirotor UAV (PX4 x500 quadcopter, simulated) |
| **Robotics layers covered** | Navigation sensors · coordinate frames (body/NED/geodetic) · inertial navigation · statistical fault detection · flight-stack integration · telemetry |
| **Status** | Detector core tested (20/20 tests) and evaluated on synthetic flights with the real attack profiles; SITL integration code complete. See [Status](#status-limits-and-roadmap) |

**Contents:** [Demo](#demo-the-detector-catching-attacks) · [Concepts](#robotics-concepts-in-this-project) · [Architecture](#architecture) · [The detector, step by step](#the-detector-step-by-step) · [Results](#results) · [How it's done in industry](#how-professionals-build-this) · [Getting started](#getting-started) · [Testing](#testing-and-verification) · [Roadmap](#status-limits-and-roadmap)

---

## Demo: the detector catching attacks

![Drag-off attack being detected](docs/demo/drag_attack.gif)

Everything in this section comes from running `demo/spoof_sim.py` on 2026-12-12. It is an **offline Python simulation, not PX4 SITL**. The detector (`SpoofDetector`, tuned as in `config/detector.yaml`) and the attack profiles (`attacks.py`, with the injector's defaults) are the repo's own code. The flight is the 40 m box that `mission.py` flies, with a synthetic 200 Hz IMU (bias + noise) and 10 Hz GPS, the same error model as `test/test_detector.py`.

In the animation the spoofer starts dragging the GPS position east at 1 m/s² at t = 60 s. The IMU feels no such acceleration, so the alarm fires at t = 61.0 s, when the fake offset is only 0.5 m. The red path then keeps drifting away from the real one.

**All four injector profiles.** Top: true path vs. what GPS reported. Bottom: the normalised residual *z* against the k = 4 threshold. With no attack, *z* stays below 2 for the whole 101 s flight (no false alarm). Jump, ramp and drag attacks are flagged 0.0 s, 0.2 s and 1.0 s after they begin.

![Attack overview](docs/demo/attacks_overview.png)

**The documented limit, measured.** Drag-off attacks gentler than k·σ_acc = 0.4 m/s² look like IMU drift and were *not* detected in the remaining 41 s of flight. Stronger ones are caught within about 1 s.

![Drag sweep](docs/demo/drag_sweep.png)

<details><summary>Unit tests + console output of the run</summary>

![Run log](docs/demo/run_log.png)

</details>

```bash
pip install numpy matplotlib pillow && python3 demo/spoof_sim.py
```

<!-- SITL slot: add a screen recording of scripts/start_workstation.sh (PX4 SITL + Gazebo x500 +
     ground_station/dashboard.html showing the SPOOFED banner) as docs/demo/sitl_run.gif here. -->

The picture below is a drawn **illustration** of the intended workstation layout, not a screenshot:

![Workstation screen (illustration)](docs/screen_layout.png)

---

## Robotics concepts in this project

| Concept | What it means | Where it lives here |
|---|---|---|
| **GNSS / GPS fix** | Satellite-based position and velocity, ~5–10 Hz, metre-level accuracy. The receiver reports its own accuracy estimate (`eph`). | `px4_msgs/SensorGps` |
| **GPS spoofing** | Broadcasting fake satellite signals so the receiver reports a false position. Unlike jamming, the drone thinks everything is fine. | `attacks.py` |
| **IMU / specific force** | An accelerometer measures *specific force* (acceleration minus gravity) in the **body** frame. At rest it reads ≈ 1 g upwards, not zero. | `sensor_combined` → `geo.py` |
| **Coordinate frames** | **FRD** body (forward-right-down), **NED** local world (north-east-down), **geodetic** (lat/lon/alt). Every vector must be in the right frame before it is added. | `geo.py` |
| **Quaternion** | A 4-number rotation representation without gimbal lock. PX4's attitude quaternion rotates body FRD into NED. | `vehicle_attitude` |
| **Local tangent plane** | A flat NED approximation around a reference point, to turn lat/lon into metres. | `LocalTangentPlane` |
| **Dead reckoning / inertial navigation** | Integrate acceleration twice from a known start: `v += a·Δt`, `p += v·Δt + ½·a·Δt²`. Accurate for seconds, drifts quadratically after. | `SpoofDetector.on_imu()` |
| **Error budget** | Expected size of the prediction error, from GPS noise and IMU error. Residuals are compared against it, not against a fixed number of metres. | `_sigmas()` |
| **Normalised residual (z-score)** | Residual divided by its expected standard deviation. z ≈ 1 is normal; z > 4 is very unlikely by chance. | `z = max(r_p/σ_p, r_v/σ_v)` |
| **Debouncing & latching** | Require several consecutive bad fixes before alarming; then hold the alarm until a human resets it. | `consecutive: 3`, `reset()` |
| **Detectability limit** | Some faults are, in principle, indistinguishable from normal sensor drift. Knowing that boundary is part of the design. | see [the fundamental limit](#the-fundamental-limit) |
| **SITL** | Software-in-the-loop: the real PX4 flight code runs against a simulated vehicle. | `make px4_sitl gz_x500` |
| **uXRCE-DDS** | PX4's bridge that exposes its internal uORB topics as ROS 2 topics (`/fmu/out/*`). | `MicroXRCEAgent udp4 -p 8888` |
| **MAVLink** | The common drone telemetry/command protocol, used by ground stations and MAVSDK. | `mission.py`, QGroundControl |
| **MQTT** | Lightweight publish/subscribe over one TCP connection; per-message QoS, retained messages and a "Last Will" for offline detection. | `mqtt_telemetry_bridge.py` |

---

## Architecture

```mermaid
flowchart LR
  subgraph SIM["Simulation"]
    GZ["Gazebo x500<br/>IMU · GPS · baro physics"] <--> PX4["PX4 SITL<br/>flight stack + EKF2"]
  end
  PX4 -->|"MAVLink UDP 14550"| QGC["QGroundControl"]
  PX4 <-->|"MAVLink UDP 14540"| MS["mission.py<br/>MAVSDK box flight"]
  PX4 <-->|"uXRCE-DDS UDP 8888"| AG["MicroXRCEAgent"]
  AG -->|"/fmu/out/sensor_combined<br/>IMU ~200 Hz"| DET
  AG -->|"/fmu/out/vehicle_attitude"| DET
  AG -->|"/fmu/out/vehicle_gps_position"| INJ["gps_spoof_injector<br/>(shadow mode)<br/>none · jump · ramp · drag"]
  INJ -->|"/spoof/vehicle_gps_position"| DET["spoof_detector<br/>IMU dead reckoning vs GPS"]
  DET -->|"/spoof_detector/status (JSON)"| BR["mqtt_telemetry_bridge"]
  DET -->|"/spoof_detector/alarm (latched)"| BR
  AG -->|"local position, GPS, vehicle status"| BR
  BR -->|"MQTT drones/&lt;id&gt;/…"| MQ["Mosquitto<br/>1883 + WS 9001"]
  MQ --> DASH["dashboard.html"]
  RST["/spoof_detector/reset<br/>Trigger"] --> DET
```

**Shadow mode:** the injector republishes GPS with the attack applied on a *separate* topic that only the detector reads. PX4 keeps flying on clean GPS, so attacks can be repeated safely and timed exactly (60 s after the first fix).

### Interfaces

| Name | Type | Notes |
|---|---|---|
| `/fmu/out/sensor_combined` | `px4_msgs/SensorCombined` | Body-frame specific force, ~200 Hz, best-effort |
| `/fmu/out/vehicle_attitude` | `px4_msgs/VehicleAttitude` | Quaternion body FRD → NED, `[w,x,y,z]` |
| `/fmu/out/vehicle_gps_position` | `px4_msgs/SensorGps` | lat/lon/alt + NED velocity + `eph` |
| `/spoof/vehicle_gps_position` | `px4_msgs/SensorGps` | Injector output (attack applied) |
| `/spoof_detector/status` | `std_msgs/String` (JSON) | Status, z, residuals, sigmas |
| `/spoof_detector/alarm` | `std_msgs/Bool` | Latched alarm |
| `/spoof_detector/reset` | `std_srvs/Trigger` | Operator acknowledgement |

### MQTT topic design

| Topic | Payload | QoS | Retained | Why |
|---|---|---|---|---|
| `drones/<id>/status` | `online` / `offline` | 1 | yes, and set as **Last Will** | A dashboard that connects later still sees the state; a crashed bridge shows `offline` automatically |
| `drones/<id>/telemetry` | JSON @ 2 Hz | 0 | no | Latest value wins; a lost sample doesn't matter |
| `drones/<id>/spoof` | detector JSON @ ≤ 2 Hz | 0 | no | Same |
| `drones/<id>/alerts` | JSON on alarm change | 1 | no | Must arrive at least once |

---

## The detector, step by step

`dead_reckoning.py` contains the whole algorithm, with no ROS imports.

**1. Convert the IMU to world acceleration (`geo.py`).** Rotate specific force from body FRD to NED with the attitude quaternion, then add gravity back: `a_NED = R(q)·f_body + [0, 0, g]`. A vehicle at rest, level or tilted, gives ≈ 0.

**2. Anchor.** Take a trusted GPS fix: position `p₀`, velocity `v₀`, time `t₀`.

**3. Predict.** Integrate every IMU sample from the anchor: `p += v·Δt + ½·a·Δt²`, `v += a·Δt`. A gap longer than 0.2 s invalidates the prediction and forces a re-anchor.

**4. Compare at every GPS fix** (horizontal only; the vertical channel has its own failure modes):

```text
r_p = | p_gps − p_pred |              r_v = | v_gps − v_pred |

σ_p(Δt) = √( 2·σ_gps,pos² + (½·σ_acc·Δt²)² )      σ_gps,pos = max(0.5 m, receiver eph)
σ_v(Δt) = √( 2·σ_gps,vel² + (σ_acc·Δt)² )         σ_gps,vel = 0.1 m/s,  σ_acc = 0.10 m/s²

z = max( r_p / σ_p ,  r_v / σ_v )
```

The factor 2 is there because two GPS fixes are involved: the anchor and the current one.

**5. Decide.** `z > 4` on 3 consecutive fixes (~0.3 s at 10 Hz) → `SPOOFED`, latched until `/spoof_detector/reset`. One or two bad fixes → `SUSPECT`. There is also an instant check: if the position jumps more than 10 m between consecutive fixes beyond what the GPS's own velocity explains, alarm immediately.

**6. Re-anchor only while healthy, and only every 5 s.** A slow spoofer then can't "walk" the anchor along with it.

```mermaid
stateDiagram-v2
  [*] --> INIT
  INIT --> OK: first fix (anchor)
  OK --> SUSPECT: z > 4
  SUSPECT --> OK: z ≤ 4
  SUSPECT --> SPOOFED: z > 4 for 3 fixes
  OK --> SPOOFED: jump > 10 m
  SPOOFED --> INIT: operator reset
```

### The fundamental limit

The predicted error grows like `½·σ_acc·Δt²`. A constant-acceleration "drag-off" attack moves the fake position by `½·a·Δt²`, exactly the same shape. So an attacker who accelerates more gently than roughly `k·σ_acc` (here 4 × 0.10 = 0.4 m/s²) is indistinguishable from IMU drift over **any** window. σ_acc is the IMU bias plus g × attitude error; 0.5° of tilt error alone is about 0.09 m/s². Only a better IMU or a second independent source (visual odometry, multi-antenna GNSS, signal-level checks) moves this limit.

---

## Results

Synthetic test flights (the same numbers appear in the demo and in the tests):

| Attack | What it does | Detection latency |
|---|---|---|
| None | Clean flight | No false alarm in 5 × 10 min (tests) and 101 s (demo); z < 2 |
| Jump 50 m | Instant position offset (naive spoofer, receiver re-acquisition) | First spoofed fix |
| Ramp 2 m/s | Position and velocity walk off together (meaconing) | ~0.2 s |
| Drag-off 1.0 m/s² | Classic capture: offset = ½·a·t² | ~1.0 s |
| Drag-off ≤ 0.4 m/s² | Same, gentler | **Not detected** — inside the IMU error budget |

The last row is the honest part. These are synthetic numbers; SITL figures are to be measured. Plot: [`docs/detector_results.png`](docs/detector_results.png).

---

## How professionals build this

| Area | This repo | Production practice |
|---|---|---|
| **Where detection runs** | Ground-station side, read-only | On board, inside the navigation filter, so the vehicle can react in milliseconds |
| **Consistency test** | Independent dead-reckoning window, max-z threshold | **Innovation tests inside the main EKF**: PX4's EKF2 computes test ratios for every GNSS measurement and rejects ones that fail, with GPS quality checks (`EKF2_GPS_CHECK`) before GNSS is used at all. Chi-square on the full innovation vector plus CUSUM/sequential tests for slow drift |
| **Receiver-level checks** | None | Multi-band, multi-constellation receivers with built-in spoofing and jamming detection (signal power, clock jumps, angle-of-arrival). Recent PX4 versions can report such receiver flags, for example through Septentrio's resilience reporting |
| **Independent references** | IMU only | Visual-inertial odometry, optical flow, barometer, magnetometer, multi-antenna GNSS heading, terrain matching |
| **Response** | Alarm + operator reset | Exclude GNSS, switch to a GNSS-denied mode, hold or return using other sensors, and a pre-configured failsafe |
| **Telemetry** | MQTT, no auth | MAVLink to the GCS plus cloud telemetry over TLS with per-device credentials and audit logging |
| **Validation** | Synthetic flights + SITL | SITL/HIL with recorded attack datasets, then controlled RF tests in shielded chambers or authorised ranges (live spoofing is illegal without authorisation in most countries) |

The detection idea here (compare GNSS with an inertial prediction and normalise by the expected error) is the same one used in industry, in a simpler, standalone form.

---

## Repository layout

```
├── README.md
├── INTERVIEW_QA.md                        detector maths, physical limits, design rationale
├── demo/spoof_sim.py                      offline flights used for the figures
├── docs/                                  pipeline, detector results, screen illustration, demo images
├── scripts/
│   ├── install_deps.sh                    PX4, XRCE agent, px4_msgs, MQTT, MAVSDK
│   └── start_workstation.sh               tmux: px4 | ground | ros | mission  (ATTACK=drag …)
├── ground_station/
│   ├── mosquitto.conf                     1883 (MQTT) + 9001 (WebSockets)
│   └── dashboard.html                     browser view of the MQTT feed
└── drone_ws/src/drone_spoof_detection/
    ├── drone_spoof_detection/dead_reckoning.py      detector core (ROS-free)
    ├── drone_spoof_detection/geo.py                 lat/lon → metres, quaternions, gravity
    ├── drone_spoof_detection/spoof_detector_node.py ROS 2 wrapper (px4_msgs, best-effort QoS)
    ├── drone_spoof_detection/attacks.py             jump / ramp / drag profiles
    ├── drone_spoof_detection/gps_spoof_injector.py  replays GPS with an attack (shadow mode)
    ├── drone_spoof_detection/mqtt_telemetry_bridge.py
    ├── drone_spoof_detection/mission.py             MAVSDK box flight (MAVLink)
    ├── config/detector.yaml · launch/spoof_detection.launch.py
    └── test/test_detector.py                        20 tests
```

---

## Getting started

### Install

```bash
bash scripts/install_deps.sh    # PX4-Autopilot (SITL), XRCE agent, px4_msgs, Mosquitto, MAVSDK
```

PX4's first build takes a while. `px4_msgs` must match the PX4 firmware version: check out the matching `release/x.y` branch of both. Base ROS 2 setup: [workstation](https://github.com/adityamourya-hub/workstation).

### Fly first, then add the detector

```bash
# 1. PX4 SITL + Gazebo quadcopter
cd ~/PX4-Autopilot && make px4_sitl gz_x500
pxh> commander takeoff        # PX4 shell; then: commander land

# 2. Bridge PX4 topics into ROS 2
MicroXRCEAgent udp4 -p 8888
ros2 topic list | grep fmu
ros2 topic hz /fmu/out/sensor_combined

# 3. Clean flight — detector should stay OK
ros2 launch drone_spoof_detection spoof_detection.launch.py attack:=none
ros2 run drone_spoof_detection mission --laps 3
ros2 topic echo /spoof_detector/status --field data
```

QGroundControl connects automatically over UDP 14550.

### Inject an attack

```bash
ATTACK=drag bash scripts/start_workstation.sh   # or:
ros2 launch drone_spoof_detection spoof_detection.launch.py attack:=drag
```

Attacks (`jump`, `ramp`, `drag`) start 60 s after the first GPS fix. Expect `status OK -> SPOOFED`, a red dashboard banner and an MQTT alert.

```bash
mosquitto -c ground_station/mosquitto.conf -v
mosquitto_sub -t 'drones/#' -v
xdg-open ground_station/dashboard.html
ros2 service call /spoof_detector/reset std_srvs/srv/Trigger    # acknowledge, then try another attack
```

---

## Testing and verification

```bash
cd drone_ws/src/drone_spoof_detection && python3 -m pytest -q test/   # 20 passed, no PX4 needed (re-checked 2026-12-19)
```

| Level | What is checked |
|---|---|
| Frames | Accelerometer at rest → zero NED acceleration, also when tilted; 90° yaw rotates forward to east; lat/lon ↔ NED round trip |
| Detection | No false alarm in 5 × 10 min clean flights; jump, small step, consistent ramp, position-only ramp and aggressive drag are caught; every injector profile is caught at default settings |
| Known limit | A test that asserts a gentle drag-off (below the error budget) is **not** caught, so the limit stays documented |
| Behaviour | Alarm latches until reset |
| SITL | `attack:=none` box missions to count false alarms; each attack with fixed timing for latency; kill the MQTT bridge to check `offline` via Last Will and QoS 1 alerts |

---

## Things that bit me

| Symptom | Cause | Fix |
|---|---|---|
| `/fmu/out/*` listed but callbacks never fire | QoS mismatch: PX4 publishes best-effort | Subscribe with BEST_EFFORT QoS |
| Message type errors | px4_msgs branch doesn't match PX4 firmware | Match the `release/x.y` branch of both |
| No `/fmu` topics at all | Agent not running or wrong port | `MicroXRCEAgent udp4 -p 8888`; check `uxrce_dds_client` in the PX4 log |
| False alarms on aggressive manoeuvres | `accel_sigma_ms2` error budget too small | Estimate it from logged clean flights |
| Alarm "clears itself" during a long attack | Holdover error bound keeps growing | Latch the alarm until operator reset |
| MAVSDK can't connect | Address format changed between versions | `udpin://0.0.0.0:14540` (new) vs `udp://:14540` (old) |

---

## Status, limits and roadmap

**Works:** detector core, attack profiles, injector, ROS 2 node, MQTT bridge (QoS, retained, Last Will), dashboard, MAVSDK mission, launch and tmux workflow.

**Honest limits**

- Published latencies come from synthetic flights; SITL measurements are still to be added.
- Horizontal channel only.
- The IMU error budget is a fixed number, not estimated online.
- Gentle drag-offs (≤ 0.4 m/s²) are undetectable with this IMU model, by design of the physics.
- Detection doesn't change the vehicle's behaviour; PX4 keeps trusting its GPS.
- MQTT has no TLS or authentication.

**Roadmap (in order)**

1. Record SITL runs for every profile and replace the synthetic latency table.
2. Chi-square test on the full innovation vector instead of max-z.
3. CUSUM on the normalised residual to accumulate evidence of slow drift.
4. Estimate `accel_sigma_ms2` from logged clean flights automatically.
5. Close the loop: feed spoofed GPS into PX4's EKF2 in SITL and observe its own innovation checks and failsafes.
6. Add a second independent source (optical flow or visual odometry in Gazebo) and measure how far the detection floor drops.
7. TLS and credentials on Mosquitto.

---

## Where to study each concept

| Topic | Study |
|---|---|
| Frames, rotations, quaternions | Handbook ch. 3.2–3.3 |
| IMU, GNSS, barometer, drift | Handbook ch. 6 |
| Probability, Gaussians, z-scores | Handbook ch. 2.5 |
| State estimation, innovation, gating | Handbook ch. 8 |
| Quadcopter dynamics | Handbook ch. 12.3 |
| Reliability, fault detection, latching alarms | Handbook ch. 18 |
| PX4 estimator | [PX4 ECL EKF guide](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf.html) |

## Related projects

Part of a set that shares one [workstation](https://github.com/adityamourya-hub/workstation): [lidar_imu_sensor](https://github.com/adityamourya-hub/lidar_imu_sensor) (EKF fusion and gating on a ground robot) · [exploration_amr](https://github.com/adityamourya-hub/exploration_amr) · [microros-obstacle-rover](https://github.com/adityamourya-hub/microros-obstacle-rover) · [fpga_dvs_event_processing](https://github.com/adityamourya-hub/fpga_dvs_event_processing).

## Docs

- [`INTERVIEW_QA.md`](INTERVIEW_QA.md) — detector maths, the physical detection limit, uXRCE-DDS vs MAVLink, the MQTT design
- [`docs/`](docs/) — pipeline diagram, detector results, screen layout
