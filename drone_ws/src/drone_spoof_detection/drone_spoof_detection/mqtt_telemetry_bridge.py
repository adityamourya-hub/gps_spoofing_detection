"""mqtt_telemetry_bridge: PX4 telemetry + spoof alerts from ROS 2 to an MQTT broker.

Why MQTT on top of ROS 2? DDS is built for the robot's own LAN. MQTT is the de-facto
protocol for getting data to a ground station, cloud or dashboard over flaky links: one TCP
connection out through NAT, broker-side fan-out, QoS levels per message, and last-will.

Topic layout (one vehicle = one prefix):
    drones/<id>/status       "online"/"offline"   QoS 1, retained, set as Last Will -> "offline"
    drones/<id>/telemetry    JSON @ telemetry_rate_hz   QoS 0 (latest value wins; loss is fine)
    drones/<id>/spoof        JSON detector status @ <= 2 Hz   QoS 0
    drones/<id>/alerts       JSON on alarm state change     QoS 1 (must arrive), not retained

Subscribes (ROS 2):
    /fmu/out/vehicle_local_position   px4_msgs/VehicleLocalPosition
    /fmu/out/vehicle_gps_position     px4_msgs/SensorGps
    /fmu/out/vehicle_status           px4_msgs/VehicleStatus   (newer PX4: vehicle_status_v1)
    /spoof_detector/status            std_msgs/String (JSON)
    /spoof_detector/alarm             std_msgs/Bool
"""
import json
import time

import paho.mqtt.client as mqtt
import rclpy
from px4_msgs.msg import SensorGps, VehicleLocalPosition, VehicleStatus
from rclpy.node import Node
from std_msgs.msg import Bool, String

from drone_spoof_detection.spoof_detector_node import PX4_QOS, gps_lat_lon_alt


def make_client(client_id: str) -> mqtt.Client:
    """paho-mqtt 2.x needs an explicit callback API version; 1.x does not have the enum."""
    if hasattr(mqtt, 'CallbackAPIVersion'):
        return mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    return mqtt.Client(client_id=client_id)


class MqttTelemetryBridge(Node):

    def __init__(self):
        super().__init__('mqtt_telemetry_bridge')
        self.declare_parameter('vehicle_id', 'x500_01')
        self.declare_parameter('mqtt_host', 'localhost')
        self.declare_parameter('mqtt_port', 1883)
        self.declare_parameter('mqtt_username', '')
        self.declare_parameter('mqtt_password', '')
        self.declare_parameter('mqtt_tls', False)
        self.declare_parameter('telemetry_rate_hz', 2.0)
        self.declare_parameter('local_position_topic', '/fmu/out/vehicle_local_position')
        self.declare_parameter('gps_topic', '/fmu/out/vehicle_gps_position')
        self.declare_parameter('status_topic', '/fmu/out/vehicle_status')

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        vid = g('vehicle_id')
        self.t_status = f'drones/{vid}/status'
        self.t_telemetry = f'drones/{vid}/telemetry'
        self.t_spoof = f'drones/{vid}/spoof'
        self.t_alerts = f'drones/{vid}/alerts'
        self.vid = vid

        self.local = None
        self.gps = None
        self.vstatus = None
        self._last_spoof_pub = 0.0
        self._alarm = None

        # ---- MQTT client: connect asynchronously so a missing broker never blocks ROS
        self.mqtt = make_client(f'{vid}-ros2-bridge')
        self.mqtt.will_set(self.t_status, 'offline', qos=1, retain=True)
        if g('mqtt_username'):
            self.mqtt.username_pw_set(g('mqtt_username'), g('mqtt_password') or None)
        if g('mqtt_tls'):
            self.mqtt.tls_set()
        self.mqtt.on_connect = self._on_connect
        self.mqtt.on_disconnect = self._on_disconnect
        self.mqtt.reconnect_delay_set(min_delay=1, max_delay=30)   # exponential back-off
        self.mqtt.connect_async(g('mqtt_host'), g('mqtt_port'), keepalive=15)
        self.mqtt.loop_start()                                     # network loop in its own thread

        self.create_subscription(VehicleLocalPosition, g('local_position_topic'), self._on_local, PX4_QOS)
        self.create_subscription(SensorGps, g('gps_topic'), self._on_gps, PX4_QOS)
        self.create_subscription(VehicleStatus, g('status_topic'), self._on_vstatus, PX4_QOS)
        self.create_subscription(String, '/spoof_detector/status', self._on_spoof_status, 10)
        self.create_subscription(Bool, '/spoof_detector/alarm', self._on_alarm, 10)
        self.create_timer(1.0 / g('telemetry_rate_hz'), self._publish_telemetry)
        self.get_logger().info(f'MQTT -> {g("mqtt_host")}:{g("mqtt_port")}, prefix drones/{vid}/')

    # ---------------- MQTT callbacks (paho thread) ----------------
    def _on_connect(self, client, userdata, flags, reason_code, properties=None):
        ok = (reason_code == 0) if isinstance(reason_code, int) else not reason_code.is_failure
        if ok:
            client.publish(self.t_status, 'online', qos=1, retain=True)
            self.get_logger().info('MQTT connected')
        else:
            self.get_logger().error(f'MQTT connect failed: {reason_code}')

    def _on_disconnect(self, client, userdata, *args):
        self.get_logger().warn('MQTT disconnected; paho will reconnect with back-off')

    # ---------------- ROS callbacks ----------------
    def _on_local(self, msg):
        self.local = msg

    def _on_gps(self, msg):
        self.gps = msg

    def _on_vstatus(self, msg):
        self.vstatus = msg

    def _on_spoof_status(self, msg: String):
        now = time.monotonic()
        if now - self._last_spoof_pub >= 0.5:
            self._last_spoof_pub = now
            self.mqtt.publish(self.t_spoof, msg.data, qos=0)

    def _on_alarm(self, msg: Bool):
        if msg.data == self._alarm:
            return
        self._alarm = msg.data
        alert = {
            'vehicle': self.vid,
            'type': 'GPS_SPOOFING' if msg.data else 'GPS_SPOOFING_CLEARED',
            'severity': 'critical' if msg.data else 'info',
            'ts': time.time(),
        }
        if self.gps is not None:
            lat, lon, alt = gps_lat_lon_alt(self.gps)
            alert['last_gps'] = {'lat': lat, 'lon': lon, 'alt_m': alt}
        self.mqtt.publish(self.t_alerts, json.dumps(alert), qos=1)
        self.get_logger().warn(f'alert published: {alert["type"]}')

    def _publish_telemetry(self):
        if self.local is None and self.gps is None:
            return
        t = {'vehicle': self.vid, 'ts': time.time()}
        if self.local is not None:
            lp = self.local
            t['local'] = {'x': round(lp.x, 2), 'y': round(lp.y, 2), 'z': round(lp.z, 2),
                          'vx': round(lp.vx, 2), 'vy': round(lp.vy, 2), 'vz': round(lp.vz, 2),
                          'heading': round(lp.heading, 3)}
        if self.gps is not None:
            lat, lon, alt = gps_lat_lon_alt(self.gps)
            t['gps'] = {'lat': lat, 'lon': lon, 'alt_m': round(alt, 2),
                        'fix_type': int(self.gps.fix_type),
                        'satellites': int(self.gps.satellites_used),
                        'eph_m': round(float(self.gps.eph), 2)}
        if self.vstatus is not None:
            t['armed'] = self.vstatus.arming_state == VehicleStatus.ARMING_STATE_ARMED
            t['nav_state'] = int(self.vstatus.nav_state)
        t['spoof_alarm'] = bool(self._alarm)
        self.mqtt.publish(self.t_telemetry, json.dumps(t), qos=0)

    def destroy_node(self):
        try:
            self.mqtt.publish(self.t_status, 'offline', qos=1, retain=True)
            self.mqtt.loop_stop()
            self.mqtt.disconnect()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MqttTelemetryBridge()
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
