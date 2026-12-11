"""GPS-spoofing detector based on IMU dead reckoning (ROS-free core).

Idea
----
A spoofer can make the GPS receiver report any position and velocity, but it cannot change
what the accelerometer feels. So:

  1. Anchor:   take a trusted GPS fix (position p0, velocity v0) at time t0.
  2. Predict:  integrate IMU acceleration (rotated to NED, gravity removed) from the anchor
               to get where the vehicle *should* be:  p_pred(t), v_pred(t).
  3. Compare:  at every GPS fix, residuals  r_p = |p_gps - p_pred|,  r_v = |v_gps - v_pred|
               (horizontal only: baro/vertical has its own failure modes).
  4. Normalise each residual by how much error we *expect* after dt seconds of dead reckoning:
        sigma_p(dt) = sqrt(2*sigma_gps_pos^2 + (0.5 * sigma_acc * dt^2)^2)
        sigma_v(dt) = sqrt(2*sigma_gps_vel^2 + (sigma_acc * dt)^2)
     (2x GPS variance: one for the anchor fix, one for the current fix.)
     Statistic z = max(r_p / sigma_p, r_v / sigma_v).
  5. Debounce: z > k for `consecutive` fixes in a row -> SPOOFED (latched until reset()).
  6. Re-anchor only while healthy and only every `window_s` seconds, so a slow spoofer
     cannot "walk" the anchor with it.

Plus an instant check: if the GPS position jumps by more than `jump_threshold_m` between two
consecutive fixes relative to what its own velocity explains, flag at once (naive spoofers
and receiver re-acquisition).

Fundamental limit (say this in the interview)
---------------------------------------------
IMU-predicted error grows like 0.5 * sigma_acc * dt^2, and so does the position offset
of a constant-acceleration "drag-off" attack. A spoofer that accelerates the fake position
more gently than about k * sigma_acc is indistinguishable from IMU drift over ANY window.
sigma_acc is the IMU bias plus g times the attitude error (0.5 deg of tilt is already ~0.09 m/s^2).
Better IMU, or a second independent source (visual odometry, multi-antenna GNSS,
signal-level checks), is the only way to push that limit down.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import Optional, Sequence


class Status(str, Enum):
    INIT = 'INIT'          # waiting for first GPS fix / IMU
    OK = 'OK'
    SUSPECT = 'SUSPECT'    # threshold exceeded, debouncing
    SPOOFED = 'SPOOFED'    # latched alarm


@dataclass
class DetectorConfig:
    window_s: float = 5.0             # re-anchor period while healthy
    gps_pos_sigma_m: float = 0.5      # floor; receiver eph is used if larger
    gps_vel_sigma_ms: float = 0.1
    accel_sigma_ms2: float = 0.10     # IMU accel error budget (bias + g * attitude error)
    k_sigma: float = 4.0              # alarm threshold on the normalised residual
    consecutive: int = 3              # fixes above threshold before SPOOFED
    jump_threshold_m: float = 10.0    # instant flag for a position step
    max_imu_gap_s: float = 0.2        # larger gaps invalidate the prediction (re-anchor)


@dataclass
class DetectorOutput:
    status: Status
    z: float = 0.0                    # normalised residual (max of position / velocity)
    pos_residual_m: float = 0.0
    vel_residual_ms: float = 0.0
    pos_sigma_m: float = 0.0
    vel_sigma_ms: float = 0.0
    dt_since_anchor_s: float = 0.0
    reason: str = ''


class SpoofDetector:

    def __init__(self, cfg: Optional[DetectorConfig] = None):
        self.cfg = cfg or DetectorConfig()
        self.status = Status.INIT
        self.reason = ''
        self._anchor_t: Optional[float] = None
        self._p = [0.0, 0.0, 0.0]          # predicted NED position
        self._v = [0.0, 0.0, 0.0]          # predicted NED velocity
        self._last_imu_t: Optional[float] = None
        self._last_gps = None              # (t, p, v) of previous fix
        self._count = 0
        self.alarm_time: Optional[float] = None

    # ------------------------------------------------------------------ inputs
    def on_imu(self, t: float, accel_ned: Sequence[float]) -> None:
        """Kinematic acceleration in NED (gravity already removed), seconds timestamp."""
        if self._anchor_t is None:
            self._last_imu_t = t
            return
        if self._last_imu_t is None:
            self._last_imu_t = t
            return
        dt = t - self._last_imu_t
        self._last_imu_t = t
        if dt <= 0.0:
            return
        if dt > self.cfg.max_imu_gap_s:
            # prediction is no longer trustworthy; force a re-anchor at next healthy fix
            if self.status in (Status.OK, Status.INIT):
                self._anchor_t = None
            return
        for i in range(3):
            self._p[i] += self._v[i] * dt + 0.5 * accel_ned[i] * dt * dt
            self._v[i] += accel_ned[i] * dt

    def on_gps(self, t: float, pos_ned: Sequence[float], vel_ned: Sequence[float],
               eph_m: float = 0.0) -> DetectorOutput:
        c = self.cfg
        prev = self._last_gps
        self._last_gps = (t, tuple(pos_ned), tuple(vel_ned))

        if self.status == Status.SPOOFED:
            return self._output(t, pos_ned, vel_ned, eph_m, reason=self.reason)

        if self._anchor_t is None:
            self._anchor(t, pos_ned, vel_ned)
            if self.status == Status.INIT:
                self.status = Status.OK
            return DetectorOutput(self.status, reason='anchored')

        # ---- instant jump check, using the GPS's own velocity to explain the step
        if prev is not None:
            pt, pp, pv = prev
            dt_fix = t - pt
            if 0.0 < dt_fix < 1.0:
                ex = pos_ned[0] - (pp[0] + 0.5 * (pv[0] + vel_ned[0]) * dt_fix)
                ey = pos_ned[1] - (pp[1] + 0.5 * (pv[1] + vel_ned[1]) * dt_fix)
                jump = math.hypot(ex, ey)
                if jump > c.jump_threshold_m:
                    return self._alarm(t, pos_ned, vel_ned, eph_m,
                                       f'position jump of {jump:.1f} m between fixes')

        out = self._output(t, pos_ned, vel_ned, eph_m)

        if out.z > c.k_sigma:
            self._count += 1
            if self._count >= c.consecutive:
                return self._alarm(t, pos_ned, vel_ned, eph_m,
                                   f'GPS disagrees with IMU dead reckoning: z={out.z:.1f} '
                                   f'(pos {out.pos_residual_m:.1f} m, vel {out.vel_residual_ms:.2f} m/s)')
            self.status = Status.SUSPECT
            out.status = Status.SUSPECT
            return out

        # healthy
        self._count = 0
        self.status = Status.OK
        out.status = Status.OK
        if out.dt_since_anchor_s >= c.window_s:
            self._anchor(t, pos_ned, vel_ned)
        return out

    def reset(self) -> None:
        """Operator acknowledges the alarm; next fix becomes the new anchor."""
        self.status = Status.INIT
        self.reason = ''
        self._anchor_t = None
        self._count = 0
        self.alarm_time = None

    # ------------------------------------------------------------------ internals
    def _anchor(self, t, pos_ned, vel_ned):
        self._anchor_t = t
        self._p = list(pos_ned)
        self._v = list(vel_ned)
        self._count = 0

    def _sigmas(self, dt, eph_m):
        c = self.cfg
        s_gps = max(c.gps_pos_sigma_m, eph_m)
        s_p = math.sqrt(2.0 * s_gps ** 2 + (0.5 * c.accel_sigma_ms2 * dt * dt) ** 2)
        s_v = math.sqrt(2.0 * c.gps_vel_sigma_ms ** 2 + (c.accel_sigma_ms2 * dt) ** 2)
        return s_p, s_v

    def _output(self, t, pos_ned, vel_ned, eph_m, reason='') -> DetectorOutput:
        dt = 0.0 if self._anchor_t is None else t - self._anchor_t
        r_p = math.hypot(pos_ned[0] - self._p[0], pos_ned[1] - self._p[1])
        r_v = math.hypot(vel_ned[0] - self._v[0], vel_ned[1] - self._v[1])
        s_p, s_v = self._sigmas(dt, eph_m)
        z = max(r_p / s_p, r_v / s_v)
        return DetectorOutput(self.status, z, r_p, r_v, s_p, s_v, dt, reason)

    def _alarm(self, t, pos_ned, vel_ned, eph_m, reason) -> DetectorOutput:
        out = self._output(t, pos_ned, vel_ned, eph_m, reason)
        self.status = Status.SPOOFED
        self.reason = reason
        self.alarm_time = t
        out.status = Status.SPOOFED
        out.reason = reason
        return out
