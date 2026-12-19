import math
import time
from pymavlink import mavutil

C = mavutil.mavlink
NAN = float("nan")


def euler_to_q(roll, pitch, yaw):
    """弧度的歐拉角（ZYX 順序）轉成 [w, x, y, z]"""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy]


def set_angle(master, pitch_deg, yaw_deg, flags=0, device=0):
    q = euler_to_q(0.0, math.radians(pitch_deg), math.radians(yaw_deg))
    master.mav.gimbal_manager_set_attitude_send(
        master.target_system, master.target_component, flags, device,
        q, NAN, NAN, NAN)


def set_rate(master, pitch_rate_dps, yaw_rate_dps, flags=0, device=0):
    master.mav.gimbal_manager_set_attitude_send(
        master.target_system, master.target_component, flags, device,
        [NAN, NAN, NAN, NAN],
        NAN, math.radians(pitch_rate_dps), math.radians(yaw_rate_dps))


def sweep(master, seconds=6.0, hz=20):
    """偏航在 ±45 度之間來回掃，俯仰固定 −30 度（沒有實測）"""
    t0 = time.time()
    while time.time() - t0 < seconds:
        t = time.time() - t0
        set_angle(master, -30.0, 45.0 * math.sin(2 * math.pi * t / seconds))
        time.sleep(1.0 / hz)
