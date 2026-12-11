"""Small geodesy + attitude helpers (ROS-free).

Local tangent plane: equirectangular approximation around a reference fix. Error is a few
cm per km, which is fine for a SITL flight box of a few hundred metres. For longer flights
use a proper WGS84 -> ECEF -> NED conversion (e.g. pymap3d).
"""
import math
from typing import Sequence, Tuple

EARTH_RADIUS_M = 6378137.0       # WGS84 equatorial radius
GRAVITY = 9.80665


class LocalTangentPlane:
    """Converts lat/lon/alt to North-East-Down metres relative to a reference point."""

    def __init__(self, lat0_deg: float, lon0_deg: float, alt0_m: float):
        self.lat0 = math.radians(lat0_deg)
        self.lon0 = math.radians(lon0_deg)
        self.alt0 = alt0_m
        self._cos_lat0 = math.cos(self.lat0)

    def to_ned(self, lat_deg: float, lon_deg: float, alt_m: float) -> Tuple[float, float, float]:
        n = (math.radians(lat_deg) - self.lat0) * EARTH_RADIUS_M
        e = (math.radians(lon_deg) - self.lon0) * EARTH_RADIUS_M * self._cos_lat0
        d = -(alt_m - self.alt0)
        return n, e, d


def offset_latlon(lat_deg: float, lon_deg: float, north_m: float, east_m: float) -> Tuple[float, float]:
    """Move a lat/lon by (north, east) metres. Used by the spoof injector."""
    dlat = north_m / EARTH_RADIUS_M
    dlon = east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat_deg)))
    return lat_deg + math.degrees(dlat), lon_deg + math.degrees(dlon)


def quat_rotate(q_wxyz: Sequence[float], v: Sequence[float]) -> Tuple[float, float, float]:
    """Rotate vector v by unit quaternion q (Hamilton, [w, x, y, z]): v' = q v q*."""
    w, x, y, z = q_wxyz
    vx, vy, vz = v
    # t = 2 * cross(q_vec, v)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    # v' = v + w * t + cross(q_vec, t)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def body_specific_force_to_ned_accel(q_body_to_ned_wxyz, f_body) -> Tuple[float, float, float]:
    """Accelerometer (specific force, FRD body) -> kinematic acceleration in NED.

    An accelerometer at rest reads -g along body Z (it measures the floor pushing UP, and
    FRD Z points down). Rotate to NED, then add gravity (+g, because NED Z is down):
        a_ned = R(q) * f_body + [0, 0, g]
    PX4's VehicleAttitude.q is exactly this body(FRD) -> NED rotation, [w, x, y, z].
    """
    fx, fy, fz = quat_rotate(q_body_to_ned_wxyz, f_body)
    return fx, fy, fz + GRAVITY
