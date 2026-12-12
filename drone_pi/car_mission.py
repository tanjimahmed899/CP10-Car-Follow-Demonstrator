"""
Car-following mission: hover 4-6 ft over a moving (toy) car with a DOWN-facing camera and stay above it.
ArduPilot GUIDED mode, outdoors with GPS. Same stages and links as balloon_mission.py:

    stage                     --source        --connect
    logic test (any PC)       (test_car_mission.py, synthetic car)
    SITL + USB webcam         webcam          udpin:0.0.0.0:14551
    on the drone (Pi 5)       picam           /dev/ttyAMA0,921600

Camera: fixed, looking straight down, top of the picture = the drone's nose.
Model: 1-class "car" NCNN model from ObjectTracker/train_car.py (folder car_ncnn_model next to this file).

States:
    TAKEOFF   climb to --alt (1.2-1.8 m, default 1.5 m). Height = the autopilot's relative altitude (GPS/baro)
              unless a down lidar is fitted
    SEARCH    hover until the car is seen in 3 frames in a row
    FOLLOW    slide forward/back/sideways (no yaw) to keep the car under the drone. The car's pixel offset becomes
              metres on the ground from the height and the drone's tilt; the car's own speed is fed forward
    LOST      car gone 0.4 s: hover; FOLLOW again when it is back; LAND after --lost-land-s (20 s)
    PILOT     the flight mode left GUIDED (RC switch, failsafe): no commands; back to GUIDED -> SEARCH
    LAND      phone LAND button / key l / q
Safety: outside the 1.0-2.2 m band the drone stops moving sideways and climbs/descends first; speed is capped;
if this program dies, ArduPilot's GUID_TIMEOUT (3 s) stops the drone.

Field mode (--rc-start, used by the service): the pilot arms in LOITER and flips to GUIDED; the program never arms
or picks a mode itself (only LAND). Keys (window): t take off + start, l land, q land + quit.

    python car_mission.py --source webcam --connect udpin:0.0.0.0:14551
    python car_mission.py --source picam --connect /dev/ttyAMA0,921600 --dry-run --web 8000      # hand-carry test
    python car_mission.py --source picam --connect /dev/ttyAMA0,921600 --rc-start --headless --web 8000 \\
        --log-dir ~/flights --record auto                                                       # real flight
"""

import argparse
import csv
import math
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import cv2

HERE = Path(__file__).resolve().parent


@dataclass
class Config:
    alt: float = 1.5                  # m (4 ft = 1.22, 6 ft = 1.83)
    alt_tol: float = 0.08
    alt_floor: float = 1.0            # below: stop sideways motion and climb
    alt_ceil: float = 2.2             # above: stop sideways motion and descend
    k_alt: float = 0.8
    vz_max: float = 0.3
    kp: float = 0.8                   # (m/s) per m of offset
    k_ff: float = 0.9                 # share of the car's estimated speed fed forward
    ff_smooth: float = 0.3            # low-pass weight of each new car-speed sample
    dead_band: float = 0.10           # m
    v_max: float = 1.2                # m/s, horizontal
    acquire_frames: int = 3
    lost_s: float = 0.4
    lost_land_s: float = 20.0
    takeoff_timeout: float = 90.0


FLYING = ("SEARCH", "FOLLOW", "LOST")


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Mission:
    def __init__(self, vehicle, cam, cfg=Config(), log=print, dry_run=False, rc_start=False):
        self.v, self.cam, self.cfg, self.log = vehicle, cam, cfg, log
        self.dry, self.rc = dry_run, rc_start
        self.state, self.t, self.t_state = "IDLE", 0.0, 0.0
        self.guided_seen = self.takeoff_sent = self.wait_switch = False
        self.streak, self.t_car = 0, -1e9
        self.prev = None                      # (t, err_fwd, err_right, pose) of the last car sighting
        self.car_v = (0.0, 0.0)               # car speed over the ground, body frame, m/s
        self.cmd = (0.0, 0.0, 0.0)
        self.events, self.info = [], {}       # events: [t, kind, text], kind = state|car|vehicle|warn|fc
        self.car_in_view, self.last_note = False, ""
        self.last_mode = self.last_armed = None
        self.fc_seen = {}                     # FC text -> last time logged (PreArm texts repeat every 30 s)

    def event(self, kind, text):
        if kind == "fc":
            if self.t - self.fc_seen.get(text, -1e9) < 60:
                return
            self.fc_seen[text] = self.t
        self.events.append([round(self.t, 1), kind, text])
        del self.events[:-200]

    def request(self, what):
        if what == "start" and self.state == "IDLE" and not self.rc:
            if not self.dry:
                self.v.set_mode("GUIDED")
                self.v.arm()
            self._go("TAKEOFF", "start requested")
        elif what == "land" and self.state not in ("IDLE", "LAND"):
            if not self.dry:
                self.v.land()
            self.wait_switch = True
            self._go("LAND", "land requested")

    def _go(self, state, why=""):
        if state != self.state:
            self.log(f"[{self.t:6.1f}s] {self.state} -> {state}" + (f" ({why})" if why else ""))
            self.event("state", f"{self.state} → {state}" + (f": {why}" if why else ""))
            self.state, self.t_state = state, self.t
            if state == "TAKEOFF":
                self.takeoff_sent = False

    def ground_offset(self, px, py, alt):
        """Car's pixel centre -> (metres ahead, metres right) of the point under the drone.
        The camera is fixed to the frame, so the drone's tilt tilts the view: pitch nose-up looks ahead,
        roll right looks left."""
        c, v = self.cam, self.v
        a_fwd = math.atan(-(py - c.cy) / c.fy) + getattr(v, "pitch", 0.0)
        a_right = math.atan((px - c.cx) / c.fx) - getattr(v, "roll", 0.0)
        return alt * math.tan(a_fwd), alt * math.tan(a_right)

    def update(self, t, car):
        """One control step. car = (x, y) pixel centre of the car, or None. Sends the command, returns info."""
        self.t = t
        cfg, v = self.cfg, self.v
        alt = cfg.alt if self.dry else v.alt
        mode = (getattr(v, "switch_mode", None) or v.mode) if self.dry else v.mode
        if mode == "GUIDED":
            self.guided_seen = True
        else:
            self.wait_switch = False
        note = ""
        armed = bool(getattr(v, "armed", False))
        if mode != self.last_mode:
            if self.last_mode is not None:
                self.event("vehicle", f"flight mode {self.last_mode} → {mode}")
            self.last_mode = mode
        if armed != self.last_armed:
            if self.last_armed is not None:
                self.event("vehicle", "armed" if armed else "disarmed")
            self.last_armed = armed

        # pilot / failsafe / disarm
        if (not self.dry or self.rc) and self.state in FLYING + ("TAKEOFF",) and self.guided_seen and mode != "GUIDED":
            self._go("PILOT", f"mode is {mode}")
        if not self.dry and self.state in FLYING + ("PILOT", "LAND") and not v.armed:
            self._go("IDLE", "disarmed")
        if mode == "GUIDED" and (v.armed or self.dry) and not self.wait_switch:
            if self.rc and self.state == "IDLE":
                self._go("TAKEOFF" if alt < 0.3 and not self.dry else "SEARCH", "pilot switched to GUIDED")
            elif self.state == "PILOT":
                self._go("SEARCH", "pilot switched back to GUIDED")

        # car sighting -> offset and the car's own speed
        err = None
        if car is not None:
            err = self.ground_offset(car[0], car[1], alt)
            self.streak += 1
            pose = v.pose()
            if self.prev and 0 < t - self.prev[0] < 0.3:
                dt = t - self.prev[0]
                p0 = self.prev[3]
                cy_, sy_ = math.cos(pose[3]), math.sin(pose[3])
                dn, de = pose[0] - p0[0], pose[1] - p0[1]
                own_f, own_r = (dn * cy_ + de * sy_) / dt, (-dn * sy_ + de * cy_) / dt   # drone speed, body frame
                sample = ((err[0] - self.prev[1]) / dt + own_f, (err[1] - self.prev[2]) / dt + own_r)
                a = cfg.ff_smooth
                self.car_v = tuple((1 - a) * o + a * s for o, s in zip(self.car_v, sample))
            else:
                self.car_v = (0.0, 0.0)
            self.prev = (t, err[0], err[1], pose)
            self.t_car = t
            if not self.car_in_view:
                self.car_in_view = True
                self.event("car", f"car in view, {math.hypot(*err):.2f} m from the centre")
        else:
            self.streak = 0
            if self.car_in_view and t - self.t_car > cfg.lost_s:
                self.car_in_view = False
                self.event("car", "car out of view")

        vx = vy = vz = 0.0
        s = self.state
        if s == "TAKEOFF":
            if self.dry:
                self._go("SEARCH", "dry run: assume airborne")
            else:
                if v.armed and v.mode == "GUIDED" and not self.takeoff_sent:
                    v.takeoff(cfg.alt)
                    self.takeoff_sent = True
                if alt >= cfg.alt - cfg.alt_tol:
                    self._go("SEARCH", f"at {alt:.2f} m")
                elif t - self.t_state > cfg.takeoff_timeout:
                    self.request("land")
                    note = "take-off timed out"
        elif s in FLYING:
            if abs(alt - cfg.alt) > cfg.alt_tol:
                vz = clamp(cfg.k_alt * (alt - cfg.alt), -cfg.vz_max, cfg.vz_max)     # z is down
            if s == "SEARCH" and self.streak >= cfg.acquire_frames:
                self._go("FOLLOW", "car found")
            elif s == "LOST":
                if self.streak >= cfg.acquire_frames:
                    self._go("FOLLOW", "car back in view")
                elif t - self.t_car > cfg.lost_land_s:
                    self.request("land")
                    note = f"car lost for {cfg.lost_land_s:.0f} s"
            elif s == "FOLLOW" and t - self.t_car > cfg.lost_s:
                self._go("LOST", "car out of view")
                self.car_v = (0.0, 0.0)

            if self.state == "FOLLOW":
                if err is not None:
                    dist = math.hypot(*err)
                    shrink = max(0.0, dist - cfg.dead_band) / dist if dist > 1e-6 else 0.0
                    vx = cfg.kp * err[0] * shrink + cfg.k_ff * self.car_v[0]
                    vy = cfg.kp * err[1] * shrink + cfg.k_ff * self.car_v[1]
                    sp = math.hypot(vx, vy)
                    if sp > cfg.v_max:
                        vx, vy = vx * cfg.v_max / sp, vy * cfg.v_max / sp
                else:
                    vx, vy = self.cmd[0], self.cmd[1]      # a missed frame or two: keep going the same way
            if alt < cfg.alt_floor:
                vx = vy = 0.0
                vz = -cfg.vz_max
                note = f"too low ({alt:.2f} m): climbing first"
            elif alt > cfg.alt_ceil:
                vx = vy = 0.0
                vz = cfg.vz_max
                note = f"too high ({alt:.2f} m): descending first"
            if self.state in FLYING and not self.dry:
                v.velocity_body(vx, vy, vz, 0.0)
        self.cmd = (vx, vy, vz)
        if note and note != self.last_note:
            self.event("warn", note)
        self.last_note = note

        self.info = {
            "t": round(t, 2), "state": self.state, "mode": mode, "armed": armed,
            "alt": round(alt, 2), "vx": round(vx, 2), "vy": round(vy, 2), "vz": round(vz, 2),
            "err_fwd": None if err is None else round(err[0], 2),
            "err_right": None if err is None else round(err[1], 2),
            "car_speed": round(math.hypot(*self.car_v), 2), "note": note, "events": self.events[-80:],
            "car_seen": car is not None, "dry_run": self.dry, "target_alt": cfg.alt, "v_max": cfg.v_max,
        }
        self.info["thinking"] = ("DRY RUN, nothing is sent. " if self.dry else "") + self._explain()
        self.info["plan"] = self.guided_plan(car is not None, alt, armed)
        return self.info

    def guided_plan(self, car_seen, alt, armed):
        """-> [lines]: what the drone will do in GUIDED from where it is now (shown on the page)."""
        cfg, s = self.cfg, self.state
        car = "The car is in view now, so it starts following at once." if car_seen else \
              "No car in view yet: it hovers until the car is seen in 3 frames in a row."
        lost = (f"If the car leaves the picture for {cfg.lost_s:.1f} s it hovers in place, "
                f"and lands after {cfg.lost_land_s:.0f} s without the car.")
        limits = (f"Limits: height {cfg.alt_floor:.1f}–{cfg.alt_ceil:.1f} m, speed ≤ {cfg.v_max:.1f} m/s, never turns. "
                  "Flip to LOITER at any time to take over.")
        dry = ["DRY RUN: it only decides, nothing is sent to the Pixhawk."] if self.dry else []
        if s == "IDLE":
            how = ("Flip the mode switch to GUIDED (already armed)" if armed else
                   "Arm in LOITER, then flip the mode switch to GUIDED") if self.rc else "Press t (or start)"
            on_ground = alt < 0.3 or not armed        # disarmed = on the ground, whatever the barometer drifted to
            first = (f"{how}: it takes off and climbs to {cfg.alt:.2f} m." if on_ground else
                     f"{how}: it is already {alt:.2f} m up, so it holds {cfg.alt:.2f} m and searches.")
            return dry + [first, car, lost, limits]
        if s == "PILOT":
            return dry + [f"Pilot has control. Back to GUIDED: it holds position, settles at {cfg.alt:.2f} m "
                          f"(now {alt:.2f} m) and searches.", car, lost, limits]
        if s == "TAKEOFF":
            return dry + [f"Climbing to {cfg.alt:.2f} m (now {alt:.2f} m). Then:", car, lost, limits]
        if s == "SEARCH":
            return dry + [f"Hovering at {cfg.alt:.2f} m, looking straight down for the car.", car, lost, limits]
        if s == "FOLLOW":
            return dry + ["Following: sliding forward/back/sideways to keep the car under the drone, "
                          "matching its speed.", lost, limits]
        if s == "LOST":
            left = max(0.0, cfg.lost_land_s - (self.t - self.t_car))
            return dry + [f"Car lost {self.t - self.t_car:.0f} s ago. Hovering; it follows again as soon as the car "
                          f"is back, otherwise it lands in {left:.0f} s.", limits]
        return dry + ["Landing. When it is down and disarmed the mission ends; arm in LOITER and flip to GUIDED "
                      "to start again."]

    def _explain(self):
        i = self.info
        if i["note"]:
            return i["note"]
        if i["state"] == "FOLLOW" and i["err_fwd"] is not None:
            return (f"car {abs(i['err_fwd']):.2f} m {'ahead' if i['err_fwd'] >= 0 else 'behind'}, "
                    f"{abs(i['err_right']):.2f} m {'right' if i['err_right'] >= 0 else 'left'}, moving "
                    f"{i['car_speed']:.1f} m/s; flying {i['vx']:+.2f} fwd {i['vy']:+.2f} right m/s")
        return {"IDLE": "waiting on the ground" + (" for the pilot to select GUIDED" if self.rc else ""),
                "TAKEOFF": f"climbing to {self.cfg.alt:.2f} m", "SEARCH": "hovering, looking for the car",
                "LOST": "car out of view: hovering", "PILOT": "pilot has control", "LAND": "landing",
                "FOLLOW": "following (missed a frame)"}[i["state"]]


# ---------------------------------------------------------------------------------------------------------------
def plausible(box, w, h, max_frac=0.25, margin=3):
    """From 4-6 ft a toy car fills a small part of the picture. A box over a quarter of the frame, or touching
    3+ edges, is the model guessing on something blurry or close to the lens, not a car."""
    x1, y1, x2, y2 = box
    edges = (x1 <= margin) + (y1 <= margin) + (x2 >= w - margin) + (y2 >= h - margin)
    return (x2 - x1) * (y2 - y1) <= max_frac * w * h and edges < 3


def pick_car(res, last_tid):
    """-> (x, y, box, track id, conf) of the car to follow: the one followed so far, else the surest."""
    b = res.boxes
    if b is None or len(b) == 0:
        return None
    h, w = res.orig_shape
    ids = b.id.int().tolist() if b.id is not None else [None] * len(b)
    cars = [c for c in zip(b.xyxy.tolist(), b.conf.tolist(), ids) if plausible(c[0], w, h)]
    if not cars:
        return None
    box, conf, tid = next((c for c in cars if last_tid is not None and c[2] == last_tid),
                          max(cars, key=lambda c: c[1]))
    return (box[0] + box[2]) / 2, (box[1] + box[3]) / 2, box, tid, conf


STATE_COLORS = {"IDLE": (160, 160, 160), "TAKEOFF": (0, 200, 255), "SEARCH": (255, 200, 0),
                "FOLLOW": (0, 220, 0), "LOST": (0, 140, 255), "PILOT": (255, 0, 255), "LAND": (0, 0, 255)}


def draw_overlay(frame, car, info):
    h, w = frame.shape[:2]
    cv2.drawMarker(frame, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 40, 2)
    if car:
        x1, y1, x2, y2 = map(int, car[2])
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 220, 0), 3)
        cv2.putText(frame, f"car #{car[3]} {car[4]:.2f}", (x1, max(y1 - 8, 18)), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 220, 0), 2)
    vx, vy = info["vx"], info["vy"]                        # command arrow: up = forward
    cv2.arrowedLine(frame, (w // 2, h // 2), (int(w / 2 + vy * 150), int(h / 2 - vx * 150)), (0, 255, 255), 3)
    col = STATE_COLORS.get(info["state"], (255, 255, 255))
    cv2.putText(frame, f"{info['state']}  {info['mode']}  alt {info['alt']:.2f} m", (12, 34),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, col, 2)
    cv2.putText(frame, info["thinking"][:110], (12, h - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    return frame


def run(args, log=print):
    from ultralytics import YOLO

    from balloon_mission import CAMERA_WATCHDOG, start_camera_watchdog
    from drone_vision import CameraModel, open_source
    from mav_vehicle import MockVehicle, Vehicle

    mock = args.connect == "mock"
    vehicle = MockVehicle(log=log) if mock else Vehicle(args.connect, log=log)
    src = open_source(args.source, args.width, args.height)
    W, H = src.size
    cam = CameraModel.load(W, H, args.hfov, args.calib_file)
    model = YOLO(args.model, task="detect")
    if args.source == "picam":
        start_camera_watchdog(log)
    cfg = Config(alt=args.alt, v_max=args.v_max, lost_land_s=args.lost_land_s)
    mission = Mission(vehicle, cam, cfg, log=log, dry_run=args.dry_run, rc_start=args.rc_start)
    log(f"camera {W}x{H}, hfov {cam.hfov_deg():.1f} deg; ground in view at {cfg.alt:.2f} m: "
        f"{2 * cfg.alt * W / 2 / cam.fx:.2f} x {2 * cfg.alt * H / 2 / cam.fy:.2f} m")

    if args.log_dir:
        Path(args.log_dir).mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        args.log = args.log or str(Path(args.log_dir) / f"car_{stamp}.csv")
        if args.record == "auto":
            args.record = str(Path(args.log_dir) / f"car_{stamp}.mp4")

    web, net = None, [None]
    if args.web:
        from web_status import WebStatus

        def on_action(name):
            if name == "land":
                mission.request("land")
                return 200, {"msg": f"LAND requested (state {mission.state})"}
            return 409, {"msg": "calibrate is not used by the car mission"}

        def on_network(body):
            if vehicle.armed:
                return 409, {"msg": "disarm first: Wi-Fi can only change on the ground"}
            from wifi_control import request_switch

            def net_log(text):                  # each switching step also goes to the page's event log
                log(text)
                mission.event("net", text)
            code, msg = request_switch(body.get("mode"), net_log)
            if code == 200:
                mission.event("net", msg)
            return code, {"msg": msg}

        from car_page import PAGE
        web = WebStatus(args.web, on_action, None, on_network, page=PAGE)

        def watch_network():                    # nmcli takes ~0.1 s: keep it out of the control loop
            from wifi_control import AP_CON, FALLBACK_S, network_state, nmcli
            t_none = None
            while True:
                try:
                    st = net[0] = network_state()
                    # no network at all (e.g. powered up in the field after switching to normal Wi-Fi at home):
                    # start the drone Wi-Fi so the page can always be reached
                    t_none = (t_none or time.monotonic()) if st["mode"] == "none" else None
                    if t_none and st["ap_profile"] and time.monotonic() - t_none > FALLBACK_S:
                        code, out = nmcli("con", "up", AP_CON, timeout=40)
                        mission.event("net", f"no Wi-Fi for {FALLBACK_S} s: drone Wi-Fi " +
                                      ("started at 10.42.0.1" if code == 0 else f"failed: {out}"))
                        t_none = None
                except Exception as e:          # never let the page's Wi-Fi box stop the mission
                    net[0] = {"mode": "unknown", "error": str(e)}
                time.sleep(5)
        threading.Thread(target=watch_network, daemon=True).start()
        log(f"status page on port {args.web}")

    log_f = open(args.log, "w", newline="", buffering=1) if args.log else None
    writer, video, last_tid = None, None, None
    t0 = t_prev = time.monotonic()
    fps, n_texts = 0.0, getattr(vehicle, "n_texts", 0)
    view_m = [round(2 * cfg.alt * (W / 2) / cam.fx, 2), round(2 * cfg.alt * (H / 2) / cam.fy, 2)]
    try:
        while True:
            ok, frame = src.read()
            if not ok:
                break
            CAMERA_WATCHDOG["last"] = time.monotonic()
            now = time.monotonic()
            if mock:
                vehicle.step(now - t_prev)
            fps = 0.9 * fps + 0.1 / max(now - t_prev, 1e-6)
            t_prev = now
            res = model.track(frame, persist=True, tracker="bytetrack.yaml", imgsz=args.imgsz, conf=args.conf,
                              verbose=False)[0]
            car = pick_car(res, last_tid)
            last_tid = car[3] if car else last_tid
            n = getattr(vehicle, "n_texts", 0)            # Pixhawk STATUSTEXT messages -> event log
            for text in list(getattr(vehicle, "texts", []))[-(n - n_texts):] if n > n_texts else []:
                mission.event("fc", text)
            n_texts = n
            info = mission.update(now - t0, car[:2] if car else None)

            row = {k: info[k] for k in ("t", "state", "mode", "alt", "vx", "vy", "vz", "err_fwd", "err_right",
                                        "car_speed", "note")}
            if log_f:
                if writer is None:
                    writer = csv.DictWriter(log_f, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow(row)
            overlay = draw_overlay(frame, car, info)
            if web:
                web.publish(overlay, {**info, "fps": round(fps, 1), "view_m": view_m,
                                      "link_ok": bool(getattr(vehicle, "link_ok", True)),
                                      "conf": None if car is None else round(car[4], 2), "network": net[0]})
            if args.record:
                if video is None:
                    video = cv2.VideoWriter(args.record, cv2.VideoWriter_fourcc(*"mp4v"), 15, (W, H))
                video.write(overlay)
            if not args.headless:
                cv2.imshow("car mission", overlay)
                k = cv2.waitKey(1) & 0xFF
                if k == ord("t"):
                    mission.request("start")
                elif k == ord("l"):
                    mission.request("land")
                elif k == ord("q"):
                    mission.request("land")
                    break
            if args.duration and now - t0 > args.duration:
                break
    except KeyboardInterrupt:
        pass
    finally:
        src.close()
        if video is not None:
            video.release()
        if log_f:
            log_f.close()
        if web:
            web.close()
        vehicle.close()


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", default="webcam", help="webcam | webcam:N | picam | video:FILE")
    ap.add_argument("--connect", default="mock",
                    help="mock | udpin:0.0.0.0:14551 (SITL) | /dev/ttyAMA0,921600 (Pixhawk on the Pi)")
    ap.add_argument("--model", default=str(HERE / "car_ncnn_model"), help="NCNN model folder (train_car.py)")
    ap.add_argument("--conf", type=float, default=0.4)
    ap.add_argument("--imgsz", type=int, default=416)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--hfov", type=float, default=66.0, help="camera horizontal FOV in degrees (Pi Camera 3: 66)")
    ap.add_argument("--calib-file", default=str(HERE / "camera_calib.json"))
    ap.add_argument("--alt", type=float, default=1.5, help="flight height in m, 1.2-1.8 (4-6 ft)")
    ap.add_argument("--v-max", type=float, default=1.2, help="top horizontal speed, m/s")
    ap.add_argument("--lost-land-s", type=float, default=20.0, help="land after the car is lost this long")
    ap.add_argument("--dry-run", action="store_true", help="decide but never command the vehicle")
    ap.add_argument("--rc-start", action="store_true", help="field mode: start/resume when the pilot selects GUIDED")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--web", type=int, metavar="PORT")
    ap.add_argument("--log", help="CSV of every control step")
    ap.add_argument("--log-dir", help="car_<date_time>.csv (and .mp4 with --record auto) here")
    ap.add_argument("--record", metavar="VIDEO.mp4", help="'auto' = timestamped file in --log-dir")
    ap.add_argument("--duration", type=float, default=0)
    args = ap.parse_args(argv)
    if not 1.2 <= args.alt <= 1.85:
        ap.error("--alt must be 1.2-1.85 m (4-6 ft)")
    return args


def main():
    import signal

    def stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)
    run(parse_args())


if __name__ == "__main__":
    main()
