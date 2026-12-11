"""spoof_detector: ROS 2 wrapper around SpoofDetector for a PX4 vehicle (uXRCE-DDS).

Subscribes (PX4 -> ROS 2 via MicroXRCEAgent, px4_msgs):
    /fmu/out/sensor_combined        px4_msgs/SensorCombined   accel (FRD body, specific force), ~200 Hz
    /fmu/out/vehicle_attitude       px4_msgs/VehicleAttitude  q body(FRD) -> NED, [w,x,y,z]
    <gps_topic>                     px4_msgs/SensorGps        lat/lon/alt + NED velocity, ~5-10 Hz
Publishes:
    /spoof_detector/status          std_msgs/String  JSON, every GPS fix (throttled)
    /spoof_detector/alarm           std_msgs/Bool    latched alarm state
Services:
    /spoof_detector/reset           std_srvs/Trigger operator acknowledges the alarm

PX4 publishes with BEST_EFFORT reliability. A default (RELIABLE) subscriber is
incompatible and silently receives nothing, which is the #1 "why is my callback never called"
issue with px4_msgs.

All PX4 timestamps are microseconds since FCU boot, so IMU and GPS share one clock. We use
them (not ROS receive time), which keeps DDS transport jitter out of the integration.
"""
import json

import rclpy
from px4_msgs.msg import SensorCombined, SensorGps, VehicleAttitude
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from drone_spoof_detection.dead_reckoning import DetectorConfig, SpoofDetector, Status
from drone_spoof_detection.geo import LocalTangentPlane, body_specific_force_to_ned_accel

PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=10)


def gps_lat_lon_alt(msg: SensorGps):
    """PX4 >= v1.14 uses latitude_deg/longitude_deg/altitude_msl_m; older used scaled ints."""
    if hasattr(msg, 'latitude_deg'):
        return msg.latitude_deg, msg.longitude_deg, msg.altitude_msl_m
    return msg.lat * 1e-7, msg.lon * 1e-7, msg.alt * 1e-3


class SpoofDetectorNode(Node):

    def __init__(self):
        super().__init__('spoof_detector')
        d = DetectorConfig()
        self.declare_parameter('gps_topic', '/fmu/out/vehicle_gps_position')
        self.declare_parameter('imu_topic', '/fmu/out/sensor_combined')
        self.declare_parameter('attitude_topic', '/fmu/out/vehicle_attitude')
        self.declare_parameter('window_s', d.window_s)
        self.declare_parameter('gps_pos_sigma_m', d.gps_pos_sigma_m)
        self.declare_parameter('gps_vel_sigma_ms', d.gps_vel_sigma_ms)
        self.declare_parameter('accel_sigma_ms2', d.accel_sigma_ms2)
        self.declare_parameter('k_sigma', d.k_sigma)
        self.declare_parameter('consecutive', d.consecutive)
        self.declare_parameter('jump_threshold_m', d.jump_threshold_m)
        self.declare_parameter('min_fix_type', 3)          # 3D fix or better
        self.declare_parameter('status_rate_hz', 5.0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.det = SpoofDetector(DetectorConfig(
            window_s=g('window_s'), gps_pos_sigma_m=g('gps_pos_sigma_m'),
            gps_vel_sigma_ms=g('gps_vel_sigma_ms'), accel_sigma_ms2=g('accel_sigma_ms2'),
            k_sigma=g('k_sigma'), consecutive=g('consecutive'),
            jump_threshold_m=g('jump_threshold_m')))
        self.min_fix_type = g('min_fix_type')
        self.status_period = 1.0 / g('status_rate_hz')

        self.q = None          # latest attitude
        self.ltp = None        # local tangent plane, set at first good fix
        self._last_status_pub = 0.0
        self._last_status = None

        self.create_subscription(SensorCombined, g('imu_topic'), self._on_imu, PX4_QOS)
        self.create_subscription(VehicleAttitude, g('attitude_topic'), self._on_att, PX4_QOS)
        self.create_subscription(SensorGps, g('gps_topic'), self._on_gps, PX4_QOS)
        self.status_pub = self.create_publisher(String, '/spoof_detector/status', 10)
        self.alarm_pub = self.create_publisher(Bool, '/spoof_detector/alarm', 10)
        self.create_service(Trigger, '/spoof_detector/reset', self._on_reset)
        self.get_logger().info(f'GPS from {g("gps_topic")}; k={g("k_sigma")}, window={g("window_s")} s')

    def _on_att(self, msg: VehicleAttitude):
        self.q = tuple(float(v) for v in msg.q)     # [w, x, y, z]

    def _on_imu(self, msg: SensorCombined):
        if self.q is None:
            return
        a_ned = body_specific_force_to_ned_accel(self.q, msg.accelerometer_m_s2)
        t_us = msg.timestamp
        rel = getattr(msg, 'accelerometer_timestamp_relative', 0)
        if rel != getattr(SensorCombined, 'RELATIVE_TIMESTAMP_INVALID', 2147483647):
            t_us += rel                       # accel sample time, not the message time
        self.det.on_imu(t_us * 1e-6, a_ned)

    def _on_gps(self, msg: SensorGps):
        if msg.fix_type < self.min_fix_type or not msg.vel_ned_valid:
            return
        lat, lon, alt = gps_lat_lon_alt(msg)
        if self.ltp is None:
            self.ltp = LocalTangentPlane(lat, lon, alt)
        pos = self.ltp.to_ned(lat, lon, alt)
        vel = (msg.vel_n_m_s, msg.vel_e_m_s, msg.vel_d_m_s)
        t = msg.timestamp * 1e-6

        out = self.det.on_gps(t, pos, vel, eph_m=float(msg.eph))

        if out.status != self._last_status:
            log = self.get_logger().error if out.status == Status.SPOOFED else self.get_logger().info
            log(f'status {self._last_status} -> {out.status.value} {out.reason}')
            self._last_status = out.status
            self.alarm_pub.publish(Bool(data=out.status == Status.SPOOFED))
            self._publish_status(out, msg, force=True)
        else:
            self._publish_status(out, msg)

    def _publish_status(self, out, gps_msg, force=False):
        now = self.get_clock().now().nanoseconds * 1e-9
        if not force and now - self._last_status_pub < self.status_period:
            return
        self._last_status_pub = now
        payload = {
            'status': out.status.value,
            'z': round(out.z, 2),
            'pos_residual_m': round(out.pos_residual_m, 2),
            'vel_residual_ms': round(out.vel_residual_ms, 3),
            'pos_sigma_m': round(out.pos_sigma_m, 2),
            'dt_since_anchor_s': round(out.dt_since_anchor_s, 2),
            'reason': out.reason,
            'satellites': int(gps_msg.satellites_used),
            'eph_m': round(float(gps_msg.eph), 2),
            # receiver-side flag (real u-blox receivers set it; SITL leaves it 0 = unknown)
            'receiver_spoofing_state': int(getattr(gps_msg, 'spoofing_state', 0)),
        }
        self.status_pub.publish(String(data=json.dumps(payload)))

    def _on_reset(self, _req, resp):
        self.det.reset()
        self._last_status = None
        self.alarm_pub.publish(Bool(data=False))
        resp.success = True
        resp.message = 'detector reset; next GPS fix becomes the new anchor'
        self.get_logger().warn(resp.message)
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = SpoofDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
