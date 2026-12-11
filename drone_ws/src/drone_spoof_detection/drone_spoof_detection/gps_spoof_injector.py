"""gps_spoof_injector: replays the vehicle's GPS with a controlled, repeatable attack.

Shadow-mode evaluation: PX4's own EKF2 keeps flying on the real GPS; only the detector sees
the spoofed copy. That keeps the vehicle safe in SITL and makes every attack exactly
repeatable (same onset, same profile), which you need in order to measure detection latency.

    /fmu/out/vehicle_gps_position  -->  [attack profile]  -->  /spoof/vehicle_gps_position

Attack profiles (all start `start_after_s` after the first GPS fix, along `direction_deg`
measured clockwise from north):
    none   pass-through
    jump   instant offset of `jump_m`                        (naive spoofer, re-acquisition)
    ramp   offset grows at `ramp_speed_ms`                   (meaconing / slow walk-off)
    drag   offset grows with `drag_accel_ms2` (0.5*a*t^2)    (classic "drag-off" capture)
`spoof_velocity: true` also shifts the reported NED velocity so position and velocity stay
self-consistent, as a careful attacker would make them.
"""
import math

import rclpy
from px4_msgs.msg import SensorGps
from rclpy.node import Node

from drone_spoof_detection.attacks import attack_offset
from drone_spoof_detection.geo import offset_latlon
from drone_spoof_detection.spoof_detector_node import PX4_QOS, gps_lat_lon_alt


class GpsSpoofInjector(Node):

    def __init__(self):
        super().__init__('gps_spoof_injector')
        self.declare_parameter('input_topic', '/fmu/out/vehicle_gps_position')
        self.declare_parameter('output_topic', '/spoof/vehicle_gps_position')
        self.declare_parameter('profile', 'drag')
        self.declare_parameter('start_after_s', 60.0)
        self.declare_parameter('direction_deg', 90.0)       # push the fake position east
        self.declare_parameter('jump_m', 50.0)
        self.declare_parameter('ramp_speed_ms', 2.0)
        self.declare_parameter('drag_accel_ms2', 1.0)
        self.declare_parameter('spoof_velocity', True)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.profile = g('profile')
        self.start_after = g('start_after_s')
        th = math.radians(g('direction_deg'))
        self.dir_n, self.dir_e = math.cos(th), math.sin(th)
        self.p = {k: g(k) for k in ('jump_m', 'ramp_speed_ms', 'drag_accel_ms2')}
        self.spoof_velocity = g('spoof_velocity')
        self.t_first = None
        self._announced = False

        self.pub = self.create_publisher(SensorGps, g('output_topic'), PX4_QOS)
        self.create_subscription(SensorGps, g('input_topic'), self._on_gps, PX4_QOS)
        self.get_logger().info(f'attack "{self.profile}" starts {self.start_after:.0f} s after first fix')

    def _on_gps(self, msg: SensorGps):
        t = msg.timestamp * 1e-6
        if self.t_first is None:
            self.t_first = t
        t_attack = t - self.t_first - self.start_after
        dist, speed = attack_offset(self.profile, t_attack, self.p)

        if dist != 0.0 or speed != 0.0:
            if not self._announced:
                self.get_logger().warn(f'ATTACK ACTIVE: {self.profile}')
                self._announced = True
            lat, lon, _ = gps_lat_lon_alt(msg)
            new_lat, new_lon = offset_latlon(lat, lon, dist * self.dir_n, dist * self.dir_e)
            if hasattr(msg, 'latitude_deg'):
                msg.latitude_deg, msg.longitude_deg = new_lat, new_lon
            else:
                msg.lat, msg.lon = int(new_lat * 1e7), int(new_lon * 1e7)
            if self.spoof_velocity:
                msg.vel_n_m_s += speed * self.dir_n
                msg.vel_e_m_s += speed * self.dir_e
                msg.vel_m_s = math.hypot(msg.vel_n_m_s, msg.vel_e_m_s)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GpsSpoofInjector()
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
