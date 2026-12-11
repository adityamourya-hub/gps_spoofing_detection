"""mission: fly a repeatable box pattern over MAVLink (MAVSDK) so the detector sees real
manoeuvres (accelerations, turns, climbs) instead of a drone hovering in place.

Why MAVLink here and uXRCE-DDS for the detector?
    * MAVLink is PX4's command/telemetry protocol for ground stations (QGroundControl, MAVSDK):
      arm, take off, go-to, RTL. Stable, rate-limited, works over radio links.
    * uXRCE-DDS exposes PX4's internal uORB topics (raw IMU at ~200 Hz, attitude, GPS)
      directly as ROS 2 topics. That is what a detector needs: high-rate raw sensors.

    pip install mavsdk
    # PX4 SITL must be running: make px4_sitl gz_x500
    ros2 run drone_spoof_detection mission --side 40 --alt 15 --laps 2
"""
import argparse
import asyncio
import math

from mavsdk import System

from drone_spoof_detection.geo import offset_latlon


async def wait_until_near(drone, lat, lon, tol_m=2.0, timeout_s=120):
    async def _wait():
        async for pos in drone.telemetry.position():
            dn = math.radians(pos.latitude_deg - lat) * 6378137.0
            de = math.radians(pos.longitude_deg - lon) * 6378137.0 * math.cos(math.radians(lat))
            if math.hypot(dn, de) < tol_m:
                return
    await asyncio.wait_for(_wait(), timeout=timeout_s)


async def run(address: str, side: float, alt: float, laps: int, speed: float):
    drone = System()
    print(f'connecting to {address} ...')
    await drone.connect(system_address=address)

    async for state in drone.core.connection_state():
        if state.is_connected:
            print('connected')
            break

    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print('global position and home OK')
            break

    async for home in drone.telemetry.home():
        break

    await drone.action.set_maximum_speed(speed)
    await drone.action.set_takeoff_altitude(alt)
    print('arming')
    await drone.action.arm()
    print('taking off')
    await drone.action.takeoff()
    await asyncio.sleep(12)

    target_alt = home.absolute_altitude_m + alt
    corners = [(side, 0.0), (side, side), (0.0, side), (0.0, 0.0)]
    for lap in range(laps):
        for i, (n, e) in enumerate(corners):
            lat, lon = offset_latlon(home.latitude_deg, home.longitude_deg, n, e)
            yaw = math.degrees(math.atan2(e - (corners[i - 1][1]), n - (corners[i - 1][0])))
            print(f'lap {lap + 1}/{laps} -> corner {i + 1} ({n:.0f} N, {e:.0f} E)')
            await drone.action.goto_location(lat, lon, target_alt, yaw)
            await wait_until_near(drone, lat, lon)

    print('returning to launch')
    await drone.action.return_to_launch()
    async for in_air in drone.telemetry.in_air():
        if not in_air:
            print('landed')
            break


def main():
    ap = argparse.ArgumentParser(description='Fly a box pattern in PX4 SITL via MAVSDK')
    # MAVSDK >= 2: 'udpin://0.0.0.0:14540'. Older MAVSDK-Python: 'udp://:14540'
    ap.add_argument('--address', default='udpin://0.0.0.0:14540')
    ap.add_argument('--side', type=float, default=40.0, help='box side in metres')
    ap.add_argument('--alt', type=float, default=15.0, help='altitude above home in metres')
    ap.add_argument('--laps', type=int, default=2)
    ap.add_argument('--speed', type=float, default=6.0, help='max horizontal speed m/s')
    a, _ = ap.parse_known_args()        # ignore --ros-args if launched via ros2 run
    asyncio.run(run(a.address, a.side, a.alt, a.laps, a.speed))


if __name__ == '__main__':
    main()
