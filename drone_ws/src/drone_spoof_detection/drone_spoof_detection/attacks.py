"""Attack profiles shared by the SITL injector node and the unit tests (ROS-free).

All profiles act along one horizontal direction and start at t = 0 (seconds into the attack).
"""


def attack_offset(profile: str, t: float, p: dict):
    """Return (offset_m, offset_speed_ms) along the attack direction, t seconds into the attack.

    none  no change
    jump  instant offset of p['jump_m']                     (naive spoofer / re-acquisition)
    ramp  offset grows at p['ramp_speed_ms']                (meaconing / slow walk-off)
    drag  offset = 0.5 * p['drag_accel_ms2'] * t^2          (classic "drag-off" capture)
    """
    if t < 0 or profile == 'none':
        return 0.0, 0.0
    if profile == 'jump':
        return p['jump_m'], 0.0
    if profile == 'ramp':
        return p['ramp_speed_ms'] * t, p['ramp_speed_ms']
    if profile == 'drag':
        a = p['drag_accel_ms2']
        return 0.5 * a * t * t, a * t
    raise ValueError(f'unknown attack profile {profile!r}')
