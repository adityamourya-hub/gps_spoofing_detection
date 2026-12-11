"""Detector tests on a synthetic flight (no ROS / PX4 needed).

The flight: 200 Hz IMU with bias + noise, 10 Hz GPS with noise, smooth manoeuvring.
Attacks are applied to the GPS stream only, as a spoofer would.

    cd src/drone_spoof_detection && python3 -m pytest -q test/
"""
import math
import random

import pytest

from drone_spoof_detection.attacks import attack_offset
from drone_spoof_detection.dead_reckoning import DetectorConfig, SpoofDetector, Status
from drone_spoof_detection.geo import (
    LocalTangentPlane, body_specific_force_to_ned_accel, offset_latlon, quat_rotate)

IMU_HZ, GPS_HZ = 200, 10


def fly(seconds, attack=None, attack_start=60.0, seed=1, cfg=None,
        imu_bias=(0.03, -0.02, 0.0), imu_noise=0.05, gps_pos_noise=0.3, gps_vel_noise=0.05):
    """Run the detector over a synthetic flight. attack(t_rel) -> (dn, de, dvn, dve)."""
    rng = random.Random(seed)
    det = SpoofDetector(cfg or DetectorConfig())
    dt = 1.0 / IMU_HZ
    p = [0.0, 0.0, -20.0]
    v = [0.0, 0.0, 0.0]
    statuses, first_alarm = [], None
    for i in range(int(seconds * IMU_HZ)):
        t = i * dt
        # smooth manoeuvring: up to ~0.8 m/s^2, speeds of a few m/s
        a = [0.8 * math.sin(0.21 * t), 0.6 * math.cos(0.13 * t + 0.5), 0.0]
        for k in range(3):
            p[k] += v[k] * dt + 0.5 * a[k] * dt * dt
            v[k] += a[k] * dt
        meas_a = [a[k] + imu_bias[k] + rng.gauss(0, imu_noise) for k in range(3)]
        det.on_imu(t, meas_a)

        if i % (IMU_HZ // GPS_HZ) == 0:
            gp = [p[k] + rng.gauss(0, gps_pos_noise) for k in range(3)]
            gv = [v[k] + rng.gauss(0, gps_vel_noise) for k in range(3)]
            if attack is not None and t >= attack_start:
                dn, de, dvn, dve = attack(t - attack_start)
                gp[0] += dn
                gp[1] += de
                gv[0] += dvn
                gv[1] += dve
            out = det.on_gps(t, gp, gv)
            statuses.append((t, out.status))
            if out.status == Status.SPOOFED and first_alarm is None:
                first_alarm = t
    return det, statuses, first_alarm


# --------------------------------------------------------------------------- no attack

@pytest.mark.parametrize('seed', [1, 2, 3, 4, 5])
def test_no_false_alarm_in_10_minutes_of_clean_flight(seed):
    det, statuses, first_alarm = fly(600, seed=seed)
    assert first_alarm is None
    assert det.status in (Status.OK, Status.SUSPECT)


# --------------------------------------------------------------------------- attacks

def test_step_jump_is_caught_immediately():
    _, _, alarm = fly(90, attack=lambda tr: (40.0, 0.0, 0.0, 0.0))
    assert alarm is not None and alarm - 60.0 <= 0.11          # first spoofed fix


def test_small_step_caught_by_residual_test():
    # 6 m step: below the 10 m jump gate, but far outside the dead-reckoning bound
    _, _, alarm = fly(90, attack=lambda tr: (0.0, 6.0, 0.0, 0.0))
    assert alarm is not None and alarm - 60.0 < 1.0


def test_consistent_velocity_ramp_is_caught_at_onset():
    # sophisticated: position AND velocity spoofed consistently, drifting 2 m/s east
    _, _, alarm = fly(120, attack=lambda tr: (0.0, 2.0 * tr, 0.0, 2.0))
    assert alarm is not None and alarm - 60.0 < 1.0


def test_naive_ramp_position_only_is_caught():
    _, _, alarm = fly(120, attack=lambda tr: (1.5 * tr, 0.0, 0.0, 0.0))
    assert alarm is not None and alarm - 60.0 < 5.0


def test_aggressive_drag_off_is_caught():
    acc = 1.0      # m/s^2, consistent position + velocity
    _, _, alarm = fly(120, attack=lambda tr: (0.5 * acc * tr * tr, 0.0, acc * tr, 0.0))
    assert alarm is not None and alarm - 60.0 < 3.0


def test_gentle_drag_off_below_imu_error_budget_is_NOT_caught():
    """Documents the physical limit: 0.03 m/s^2 is inside the IMU error budget (0.1 m/s^2)."""
    acc = 0.03
    _, _, alarm = fly(180, attack=lambda tr: (0.5 * acc * tr * tr, 0.0, acc * tr, 0.0))
    assert alarm is None


def test_alarm_latches_until_reset():
    det, statuses, alarm = fly(90, attack=lambda tr: (40.0, 0.0, 0.0, 0.0) if tr < 5 else (0, 0, 0, 0))
    assert alarm is not None
    assert statuses[-1][1] == Status.SPOOFED       # attack stopped at +5 s, alarm still latched
    det.reset()
    assert det.status == Status.INIT


# --------------------------------------------------------------------------- geometry helpers

def test_accelerometer_at_rest_gives_zero_ned_acceleration():
    level = (1.0, 0.0, 0.0, 0.0)
    a = body_specific_force_to_ned_accel(level, (0.0, 0.0, -9.80665))
    assert a == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)


def test_quaternion_yaw_90_rotates_forward_to_east():
    yaw = math.pi / 2
    q = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
    assert quat_rotate(q, (1.0, 0.0, 0.0)) == pytest.approx((0.0, 1.0, 0.0), abs=1e-12)


def test_tilted_vehicle_at_rest_still_zero():
    roll = math.radians(20)
    q = (math.cos(roll / 2), math.sin(roll / 2), 0.0, 0.0)
    # at rest the accelerometer reads gravity reaction expressed in the tilted body frame
    f_body = (0.0, -9.80665 * math.sin(roll), -9.80665 * math.cos(roll))
    assert body_specific_force_to_ned_accel(q, f_body) == pytest.approx((0, 0, 0), abs=1e-9)


def test_local_tangent_plane_round_trip():
    ltp = LocalTangentPlane(47.397742, 8.545594, 488.0)     # PX4 SITL default home (Zurich)
    lat, lon = offset_latlon(47.397742, 8.545594, north_m=100.0, east_m=-50.0)
    n, e, d = ltp.to_ned(lat, lon, 498.0)
    assert n == pytest.approx(100.0, abs=0.01)
    assert e == pytest.approx(-50.0, abs=0.01)
    assert d == pytest.approx(-10.0)


# --------------------------------------------------------------------------- injector profiles

P = {'jump_m': 50.0, 'ramp_speed_ms': 2.0, 'drag_accel_ms2': 1.0}


def test_attack_profiles():
    assert attack_offset('none', 10.0, P) == (0.0, 0.0)
    assert attack_offset('drag', -1.0, P) == (0.0, 0.0)          # before onset
    assert attack_offset('jump', 3.0, P) == (50.0, 0.0)
    assert attack_offset('ramp', 3.0, P) == (6.0, 2.0)
    assert attack_offset('drag', 4.0, P) == (8.0, 4.0)
    with pytest.raises(ValueError):
        attack_offset('teleport', 1.0, P)


@pytest.mark.parametrize('profile', ['jump', 'ramp', 'drag'])
def test_detector_catches_every_injector_profile_at_default_settings(profile):
    """End-to-end on synthetic data: the SITL injector's default attacks are all detected."""
    def atk(tr):
        d, v = attack_offset(profile, tr, P)
        return 0.0, d, 0.0, v                 # east, position + velocity spoofed
    _, _, alarm = fly(120, attack=atk)
    assert alarm is not None and alarm - 60.0 < 3.0
