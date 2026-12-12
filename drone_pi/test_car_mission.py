"""Closed-loop self-check of car_mission.Mission with MockVehicle and a synthetic car:  python test_car_mission.py"""

import math

from car_mission import Config, Mission, plausible
from drone_vision import CameraModel
from mav_vehicle import MockVehicle

DT = 1 / 15
cam = CameraModel(1280, 720, 66.0)


def see(v, car_ne):
    """World car position -> pixel centre in the down camera (image top = nose), or None if out of view."""
    n, e, h, yaw = v.pose()
    dn, de = car_ne[0] - n, car_ne[1] - e
    fwd, right = dn * math.cos(yaw) + de * math.sin(yaw), -dn * math.sin(yaw) + de * math.cos(yaw)
    x, y = cam.cx + right / h * cam.fx, cam.cy - fwd / h * cam.fy
    return (x, y) if 0 <= x < cam.w and 0 <= y < cam.h else None


def fly(seconds, v, m, car_at, t0=0.0, check=None):
    t = t0
    while t < t0 + seconds:
        v.step(DT)
        t += DT
        car = car_at(t)
        info = m.update(t, see(v, car) if car is not None and v.height > 0.3 else None)
        if check:
            check(t, info, car)
    return t


def circle(t, start=10.0, r=1.5, speed=0.5):
    w = speed / r
    a = max(0.0, t - start) * w
    return r * math.sin(a), r * (1 - math.cos(a))


# 1. take off, find the car, follow it round a 3 m circle at 0.5 m/s
v, cfg = MockVehicle(log=lambda *_: None), Config()
m = Mission(v, cam, cfg, log=lambda *_: None)
m.request("start")
worst, top = [0.0], [0.0]


def follow_check(t, info, car):
    top[0] = max(top[0], math.hypot(info["vx"], info["vy"]))
    if t > 25:
        assert info["state"] == "FOLLOW", info
        worst[0] = max(worst[0], math.hypot(car[0] - v.north, car[1] - v.east))


t = fly(60, v, m, circle, check=follow_check)
assert abs(v.height - cfg.alt) < 0.1, v.height
assert worst[0] < 0.3, f"follow error {worst[0]:.2f} m"
assert top[0] <= cfg.v_max + 1e-9, top[0]
print(f"follow: worst error {worst[0]:.2f} m, top speed {top[0]:.2f} m/s")
kinds = {e[1] for e in m.events}
assert {"state", "car"} <= kinds, m.events
assert m.info["plan"] and "Following" in m.info["plan"][0], m.info["plan"]

# 2. car leaves the picture -> LOST and hover, then LAND after lost_land_s
t = fly(1.0, v, m, lambda _: (v.north + 5, v.east), t0=t)
assert m.state == "LOST" and m.cmd[:2] == (0.0, 0.0), (m.state, m.cmd)
t = fly(cfg.lost_land_s + 1, v, m, lambda _: None, t0=t)
assert m.state in ("LAND", "IDLE"), m.state
t = fly(10, v, m, lambda _: None, t0=t)
assert m.state == "IDLE" and not v.armed, (m.state, v.armed)

# 3. pilot takes over (LOITER) -> PILOT; back to GUIDED -> SEARCH; too low -> climb, no sideways motion
v = MockVehicle(log=lambda *_: None)
m = Mission(v, cam, cfg, log=lambda *_: None)
m.request("start")
t = fly(15, v, m, lambda _: (0.3, 0.2))
assert m.state == "FOLLOW", m.state
v.set_mode("LOITER")
t = fly(0.5, v, m, lambda _: (0.3, 0.2), t0=t)
assert m.state == "PILOT", m.state
v.set_mode("GUIDED")
v.height = 0.8
v.step(DT)
info = m.update(t + DT, see(v, (0.6, 0.6)))
assert info["vx"] == info["vy"] == 0.0 and info["vz"] < 0, info

# 4. tilt: nose pitched down 0.1 rad, the camera looks behind; a car seen 0.1 rad "ahead" is right below
v.pitch, v.roll = -0.1, 0.0
fwd, right = m.ground_offset(cam.cx, cam.cy - math.tan(0.1) * cam.fy, 1.5)
assert abs(fwd) < 1e-9 and abs(right) < 1e-9, (fwd, right)

# 5. box sanity: the whole-frame false boxes seen on the Pi are dropped, a real toy-car box is kept
assert not plausible([320, 0, 1280, 720], 1280, 720)          # 75% of the frame
assert not plausible([0, 0, 970, 720], 1280, 720)             # touches 3 edges
assert plausible([600, 300, 700, 480], 1280, 720)             # car from 1.5 m
assert plausible([0, 300, 100, 480], 1280, 720)               # car at the left edge, still valid
print("ok")
