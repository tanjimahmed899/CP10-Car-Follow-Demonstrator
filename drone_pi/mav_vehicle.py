"""
Link to the flight controller (ArduPilot Copter) for balloon_mission.py, plus a mock for tests.

    Vehicle(connect)      pymavlink: SITL ("udpin:0.0.0.0:14551") or the Pixhawk ("/dev/ttyAMA0,921600")
    MockVehicle()         simple kinematic copter, no autopilot needed (logic tests on any PC)

Both offer the same interface:
    .mode .armed .rangefinder .alt .link_ok      latest state
    .pose()                                      (north m, east m, height m, yaw rad)
    .set_mode(name) .arm() .takeoff(alt) .land()
    .velocity_body(vx, vy, vz, yaw_rate)         body frame: x forward, y right, z DOWN (m/s), yaw rate rad/s
    .close()

velocity_body uses SET_POSITION_TARGET_LOCAL_NED in MAV_FRAME_BODY_OFFSET_NED, which ArduPilot Copter
accepts in GUIDED mode. If commands stop for GUID_TIMEOUT seconds (3 s default) the copter stops by itself.
"""

import math
import threading
import time
from collections import deque

MAV_FRAME_BODY_OFFSET_NED = 9
# use vx, vy, vz and yaw rate; ignore position, acceleration and absolute yaw
VEL_YAWRATE_MASK = 0b0000_0101_1100_0111
DOWNWARD = 25          # MAV_SENSOR_ROTATION_PITCH_270


class Vehicle:
    def __init__(self, connect, log=print, timeout=60):
        from pymavlink import mavutil

        self.mavutil = mavutil
        self.log = log
        dev, baud = connect, 115200
        if "," in connect and not connect.startswith(("udp", "tcp")):
            dev, baud = connect.split(",", 1)
            baud = int(baud)
        log(f"connecting to {dev} ...")
        # system id 1 + component 191 = an onboard computer of vehicle 1
        self.m = mavutil.mavlink_connection(dev, baud=baud, source_system=1, source_component=191,
                                            autoreconnect=True)
        self.send_lock = threading.Lock()
        self.mode, self.armed = "UNKNOWN", False
        self.rangefinder, self.rel_alt = None, 0.0
        self.north = self.east = self.down = 0.0
        self.yaw = self.roll = self.pitch = 0.0
        self.ekf_ok = False
        self.t_heartbeat = self.t_rng = 0.0
        self.texts = deque(maxlen=20)
        self.n_texts = 0                     # total received, so readers can tell which texts are new
        self.boot_t0 = time.monotonic()

        t_end = time.time() + timeout
        while time.time() < t_end:
            hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
            if hb and hb.type != mavutil.mavlink.MAV_TYPE_GCS and hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                self.m.target_system, self.m.target_component = hb.get_srcSystem(), hb.get_srcComponent()
                break
        else:
            raise SystemExit(f"no autopilot heartbeat on {connect} within {timeout} s")
        log(f"autopilot: system {self.m.target_system}, component {self.m.target_component}")

        # the mode switch: which RC channel and which mode each PWM slot selects, so the switch position can be
        # read even when the Pixhawk refuses the mode (GUIDED indoors without GPS)
        self.mode_ch, self.mode_pwm = 5, None
        self.slot_modes = {}
        names = mavutil.mode_mapping_acm
        for p in ["FLTMODE_CH"] + [f"FLTMODE{i}" for i in range(1, 7)]:
            v = self._read_param(p)
            if v is None:
                continue
            if p == "FLTMODE_CH":
                self.mode_ch = int(v)
            else:
                self.slot_modes[int(p[-1])] = names.get(int(v), str(int(v)))
        log(f"mode switch on channel {self.mode_ch}: {self.slot_modes}")

        self._running = True
        self._threads = [threading.Thread(target=f, daemon=True) for f in (self._rx, self._heartbeat)]
        for th in self._threads:
            th.start()
        for msg_id, hz in ((30, 20), (32, 20), (33, 10), (132, 10), (193, 2), (65, 5)):
            # ATTITUDE, LOCAL_POSITION_NED, GLOBAL_POSITION_INT, DISTANCE_SENSOR, EKF_STATUS_REPORT, RC_CHANNELS
            self._command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)

    def _read_param(self, name, timeout=2):
        """One parameter, before the receive thread runs (it would swallow the reply)."""
        self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component, name.encode(), -1)
        t_end = time.time() + timeout
        while time.time() < t_end:
            p = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if p and p.param_id == name:
                return p.param_value
        return None

    # ---------------- receive ----------------
    def _rx(self):
        ml = self.mavutil.mavlink
        while self._running:
            msg = self.m.recv_match(blocking=True, timeout=1)
            if msg is None:
                continue
            t = msg.get_type()
            if msg.get_srcSystem() != self.m.target_system:
                continue
            if t == "HEARTBEAT" and msg.get_srcComponent() == self.m.target_component:
                self.mode = self.mavutil.mode_string_v10(msg)
                self.armed = bool(msg.base_mode & ml.MAV_MODE_FLAG_SAFETY_ARMED)
                self.t_heartbeat = time.time()
            elif t == "DISTANCE_SENSOR" and msg.orientation == DOWNWARD:
                d = msg.current_distance / 100
                valid = msg.min_distance <= msg.current_distance <= msg.max_distance
                self.rangefinder = d if valid else None
                self.t_rng = time.time()
            elif t == "RANGEFINDER" and time.time() - self.t_rng > 1:   # ArduPilot's own message, as a fallback
                self.rangefinder = msg.distance
            elif t == "LOCAL_POSITION_NED":
                self.north, self.east, self.down = msg.x, msg.y, msg.z
            elif t == "ATTITUDE":
                self.yaw, self.roll, self.pitch = msg.yaw, msg.roll, msg.pitch
            elif t == "GLOBAL_POSITION_INT":
                self.rel_alt = msg.relative_alt / 1000
            elif t == "EKF_STATUS_REPORT":
                need = ml.EKF_ATTITUDE | ml.EKF_VELOCITY_HORIZ | ml.EKF_POS_HORIZ_REL
                self.ekf_ok = (msg.flags & need) == need
            elif t == "STATUSTEXT":
                self.texts.append(msg.text)
                self.n_texts += 1
                self.log(f"[FC] {msg.text}")
            elif t == "RC_CHANNELS":
                pwm = getattr(msg, f"chan{self.mode_ch}_raw", 0)
                self.mode_pwm = pwm if 800 < pwm < 2200 else None     # 0 / 65535 = no RC signal

    def _heartbeat(self):
        ml = self.mavutil.mavlink
        while self._running:
            with self.send_lock:
                self.m.mav.heartbeat_send(ml.MAV_TYPE_ONBOARD_CONTROLLER, ml.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(1)

    # ---------------- state ----------------
    @property
    def alt(self):
        """Height above ground: lidar when it has a reading, else the autopilot's relative altitude."""
        if self.rangefinder is not None and time.time() - self.t_rng < 1:
            return self.rangefinder
        return self.rel_alt

    @property
    def link_ok(self):
        return time.time() - self.t_heartbeat < 3

    @property
    def switch_mode(self):
        """The mode the RC mode switch is asking for (ArduPilot's slot limits), or None without RC signal."""
        pwm = self.mode_pwm
        if pwm is None or not self.slot_modes:
            return None
        slot = 1 if pwm <= 1230 else 2 if pwm <= 1360 else 3 if pwm <= 1490 else 4 if pwm <= 1620 else \
            5 if pwm <= 1749 else 6
        return self.slot_modes.get(slot)

    def pose(self):
        return self.north, self.east, self.alt, self.yaw

    # ---------------- commands ----------------
    def _command(self, cmd, *params):
        p = list(params) + [0] * (7 - len(params))
        with self.send_lock:
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component, cmd, 0, *p)

    def set_mode(self, name):
        mapping = self.m.mode_mapping() or {}
        if name not in mapping:
            self.log(f"unknown mode {name}")
            return False
        with self.send_lock:
            self.m.set_mode(mapping[name])
        return True

    def arm(self):
        self._command(self.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)

    def takeoff(self, alt):
        self._command(self.mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)

    def land(self):
        self.set_mode("LAND")

    def velocity_body(self, vx, vy, vz, yaw_rate):
        t_ms = int((time.monotonic() - self.boot_t0) * 1000)
        with self.send_lock:
            self.m.mav.set_position_target_local_ned_send(
                t_ms, self.m.target_system, self.m.target_component, MAV_FRAME_BODY_OFFSET_NED,
                VEL_YAWRATE_MASK, 0, 0, 0, vx, vy, vz, 0, 0, 0, 0, yaw_rate)

    def close(self):
        self._running = False
        for th in self._threads:
            th.join(timeout=2)      # let them finish before the socket goes, or Python crashes on exit
        self.m.close()


class MockVehicle:
    """A copter that does what it is told, with a little lag. Time advances only through step(dt), so tests
    run faster than real time. Stops by itself if velocity commands stop for 3 s, like GUID_TIMEOUT."""

    def __init__(self, log=print, climb_rate=0.3, lag_s=0.4):
        self.log = log
        self.mode, self.armed = "STABILIZE", False
        self.north = self.east = self.height = self.yaw = 0.0
        self.vn = self.ve = self.vz = self.yaw_rate = 0.0       # current
        self.cmd = (0.0, 0.0, 0.0, 0.0)                         # commanded body vx, vy, vz(down), yaw rate
        self.t = self.t_cmd = 0.0
        self.takeoff_alt = None
        self.climb_rate, self.lag_s = climb_rate, lag_s
        self.link_ok = True
        self.ekf_ok = True

    @property
    def switch_mode(self):
        return self.mode                  # the mock's switch is its mode

    @property
    def rangefinder(self):
        return self.height

    @property
    def alt(self):
        return self.height

    def pose(self):
        return self.north, self.east, self.height, self.yaw

    def set_mode(self, name):
        self.mode = name
        if name != "GUIDED":
            self.takeoff_alt = None
        return True

    def arm(self):
        if self.mode in ("GUIDED", "LOITER"):      # the pilot arms in LOITER in the field
            self.armed = True

    def takeoff(self, alt):
        if self.armed and self.mode == "GUIDED":
            self.takeoff_alt = alt

    def land(self):
        self.set_mode("LAND")

    def velocity_body(self, vx, vy, vz, yaw_rate):
        if self.mode == "GUIDED" and self.armed:
            self.cmd, self.t_cmd = (vx, vy, vz, yaw_rate), self.t
            self.takeoff_alt = None

    def step(self, dt):
        self.t += dt
        vx, vy, vz, yr = self.cmd
        if self.t - self.t_cmd > 3 or self.mode != "GUIDED":
            vx = vy = vz = yr = 0.0                     # GUID_TIMEOUT, or not in GUIDED
        if self.mode == "LAND":
            vz = 0.5
        if self.takeoff_alt is not None:
            vz = -self.climb_rate if self.height < self.takeoff_alt - 0.02 else 0.0
        if not self.armed:
            vx = vy = vz = yr = 0.0
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        k = min(1.0, dt / self.lag_s)
        self.vn += k * ((vx * cy - vy * sy) - self.vn)
        self.ve += k * ((vx * sy + vy * cy) - self.ve)
        self.vz += k * (vz - self.vz)
        self.yaw_rate += k * (yr - self.yaw_rate)
        if self.height <= 0 and self.vz > 0:
            self.vz = 0.0
        self.north += self.vn * dt
        self.east += self.ve * dt
        self.height = max(0.0, self.height - self.vz * dt)
        self.yaw = (self.yaw + self.yaw_rate * dt + math.pi) % (2 * math.pi) - math.pi
        if self.mode == "LAND" and self.height <= 0.01:
            self.armed = False

    def close(self):
        pass
