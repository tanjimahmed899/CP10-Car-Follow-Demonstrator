"""
Balloon-following mission for the hexacopter (ArduPilot GUIDED mode). The same program runs in every stage:

    stage                     --source                 --connect
    logic test (any PC)       virtual:drift            mock
    SITL, closed loop         virtual:person_behind    udpin:0.0.0.0:14551
    SITL + real USB webcam    webcam                   udpin:0.0.0.0:14551
    on the drone (Pi 5)       picam                    /dev/ttyAMA0,921600

Mission:
    TAKEOFF      GUIDED, arm, climb slowly (0.3 m/s) to 1.52 m (5 ft) measured by the down-facing lidar
    SCAN         yaw on the spot at 20 deg/s until a balloon has been seen for 3 frames
    ACQUIRE      turn to face it
    FOLLOW       keep it centred (yaw) and stay --follow-dist (2 m) from it. Distance comes from its size on
                 screen (known diameter). Screen coverage >= 80% (or the box touching 2+ edges) = far too close:
                 back off at once
    LOST         balloon gone for 0.5 s: hover; back to SCAN after 2 s
    HOLD_PERSON  balloon gone while a person is ahead: stop and hold until the balloon is back or the person
                 has left for 3 s
    HOLD         operator hold (key h)
    PILOT        the flight mode left GUIDED (RC switch, failsafe): the mission stops commanding; key r resumes
    LAND         key l / q

People are a safety layer over every state: with a person ahead (middle half of the view, < 4 m) the drone
never flies forward to within 3 m of them; closer than 1.5 m it does not move forward at all. A balloon in
front of a person is still followed, within those limits.

Keys (window): t take off + start, s scan, h hold, r resume after PILOT, l land, q land + quit.

Field mode (--rc-start, used on the drone): no keys. The pilot arms in LOITER and flips the mode switch to
GUIDED: the mission takes off (or, if already flying, starts scanning). LOITER = pilot has control (PILOT);
back to GUIDED = mission resumes. The program never arms or picks a flight mode itself; it can only LAND
(phone page button). --web 8000 serves that page: live view, state, LAND, camera calibration.

Examples:
    python balloon_mission.py --source virtual:drift --connect mock --auto-start
    python balloon_mission.py --source virtual:lost_person --connect udpin:0.0.0.0:14551
    python balloon_mission.py --source webcam --connect udpin:0.0.0.0:14551 --hfov 70
    python balloon_mission.py --source webcam --calibrate 1.0          # measure the webcam's focal length
    python balloon_mission.py --source picam --connect /dev/ttyAMA0,921600 --dry-run   # on the drone, no commands
    python balloon_mission.py --source picam --connect /dev/ttyAMA0,921600 --rc-start --headless --web 8000 \\
        --log-dir ~/flights --record auto                                                # on the drone, for real
"""

import argparse
import csv
import json
import math
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import cv2

HERE = Path(__file__).resolve().parent
SCENARIO_AIRBORNE_S = 7.2      # virtual scenarios are timed as if take-off ended here (see run())


@dataclass
class Config:
    alt: float = 1.83                 # m, 6 ft (web page: 6 or 10 ft)
    alt_tol: float = 0.10
    scan_rate: float = 20.0           # deg/s
    balloon_d: float = 0.30           # m
    follow_dist: float = 1.0          # m from a free balloon
    held_dist: float = 1.5            # m from a balloon a person is holding (also the closest to that person)
    held_stop: float = 1.0            # m, no forward motion at all toward the person holding the balloon
    held_memory_s: float = 10.0       # once seen held, keep treating it as held this long (the holder often
                                      # steps out of the narrow view at these short distances)
    dead_band: float = 0.2            # m around follow_dist with no forward/back motion
    k_dist: float = 0.6               # (m/s) per m of distance error
    v_fwd_max: float = 0.8
    v_back_max: float = 0.4
    too_close_cov: float = 0.80       # screen coverage that means "far too close"
    k_yaw: float = 1.2                # (rad/s) per rad of bearing error
    yaw_rate_max: float = 40.0        # deg/s
    k_alt: float = 0.8
    vz_max: float = 0.3
    follow_alt: bool = False          # also follow the balloon up/down (fixed camera), within alt_min..alt_max
    alt_min: float = 1.2
    alt_max: float = 3.0
    acquire_frames: int = 3
    centred_deg: float = 5.0
    lost_s: float = 0.5
    lost_wait_s: float = 2.0
    person_gone_s: float = 3.0
    corridor: float = 0.5             # middle fraction of the view where a person counts as "ahead"
    person_ahead: float = 12.0        # m, a person in the corridor nearer than this is "ahead"
    person_memory_s: float = 0.6      # use the smallest person distance seen in this window (noisy boxes)
    person_keep: float = 3.0          # m, never fly forward closer than this to any other person ahead
    person_stop: float = 1.5          # m, no forward motion at all
    takeoff_timeout: float = 90.0


FLYING = ("SCAN", "ACQUIRE", "FOLLOW", "LOST", "HOLD_PERSON", "HOLD")


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def side(bearing_deg):
    """'12° right' / 'straight ahead' / '30° left'."""
    if abs(bearing_deg) < 2:
        return "straight ahead"
    return f"{abs(bearing_deg):.0f}° {'right' if bearing_deg > 0 else 'left'}"


class Mission:
    def __init__(self, vehicle, cam, cfg=Config(), log=print, dry_run=False, rc_start=False):
        self.v, self.cam, self.cfg, self.log, self.dry = vehicle, cam, cfg, log, dry_run
        self.rc = rc_start      # the pilot arms and flips the mode switch; the mission never arms or picks GUIDED
        self.state, self.t_state = "IDLE", 0.0
        self.t = 0.0
        self.target_id = None
        self.balloon_streak = 0
        self.t_balloon = -1e9
        self.t_person_ahead = -1e9
        self.scan_turned, self.last_yaw = 0.0, None
        self.t_centred = None
        self.t_action = -1e9
        self.takeoff_sent = False
        self.guided_seen = False
        self.cmd = (0.0, 0.0, 0.0)          # vx, vz, yaw_rate (rad/s)
        self.person_hist = []               # (t, nearest person ahead) over person_memory_s
        self.info = {}
        # for the page's live commentary
        self.events = deque(maxlen=40)      # (t, text), newest last
        self.last_mode = self.last_armed = None
        self.had_balloon = self.had_person = False
        self.n_texts_seen = 0
        self.fc_text_t = {}                 # flight-controller message -> time last shown
        self.wait_switch = False            # after a dry-run LAND: ignore GUIDED until the switch has left it
        self.mode_used = None               # the mode the decisions follow (dry run: the switch position)
        self.t_held, self.held, self.holder, self.holder_tid = -1e9, False, None, None
        self.target_dist = cfg.follow_dist

    # ---------------------------------------------------------------------------------------------
    def request(self, what):
        """Operator: start | scan | hold | resume | land."""
        if self.rc and what in ("start", "resume"):
            self.log(f"'{what}' ignored: with --rc-start the pilot starts the mission by switching to GUIDED")
            return
        if what == "start" and self.state in ("IDLE", "PILOT"):
            self._go("TAKEOFF")
        elif what in ("scan", "hold") and self.state in FLYING:
            self._go(what.upper())
        elif what == "resume" and self.state == "PILOT":
            if not self.dry:
                self.v.set_mode("GUIDED")
            self._go("SCAN")
        elif what == "land" and self.state not in ("IDLE", "LAND"):
            self._go("LAND")

    def _go(self, state, why=""):
        if state == self.state:
            return
        self.log(f"{self.t:7.1f}s  {self.state} -> {state}" + (f"  ({why})" if why else ""))
        self._event(f"{self.state} → {state}" + (f": {why}" if why else ""))
        self.state, self.t_state = state, self.t
        if state == "TAKEOFF":
            self.takeoff_sent, self.guided_seen = False, False
        elif state == "SCAN":
            self.scan_turned, self.last_yaw = 0.0, None
        elif state == "ACQUIRE":
            self.t_centred = None
        elif state == "LAND" and not self.dry:
            self.v.land()

    # ---------------------------------------------------------------------------------------------
    def _people(self, dets, alt):
        """Distance of the nearest person ahead (or None), and every person's (det, distance)."""
        c, cfg = self.cam, self.cfg
        out, nearest = [], None
        for d in dets:
            if d.name != "person":
                continue
            dist = c.person_distance(d.box, alt if alt else cfg.alt)
            out.append((d, dist))
            if abs(d.cx - c.cx) < cfg.corridor * c.w / 2 and dist < cfg.person_ahead:
                nearest = dist if nearest is None else min(nearest, dist)
        return nearest, out

    def _is_ahead(self, d, dist):
        return abs(d.cx - self.cam.cx) < self.cfg.corridor * self.cam.w / 2 and dist < self.cfg.person_ahead

    def _holder(self, b, dist, people):
        """The person holding the balloon: their box touches or nearly touches the balloon's in the picture, and
        they are at about the same depth (balloon held in front, at arm's length)."""
        for d, pd in people:
            gap = max(d.box[0] - b.box[2], b.box[0] - d.box[2], 0)
            if gap < b.w and abs(pd - dist) < 1.5:
                return d
        return None

    def _target(self, dets):
        balloons = [d for d in dets if d.name == "balloon"]
        if not balloons:
            return None
        same = [d for d in balloons if d.track_id is not None and d.track_id == self.target_id]
        b = same[0] if same else max(balloons, key=lambda d: d.w * d.h)    # else the nearest (biggest)
        self.target_id = b.track_id
        return b

    def update(self, t, dets):
        """One control step: decide, send the command, return info for display and logging."""
        self.t = t
        cfg, c, v = self.cfg, self.cam, self.v
        alt = v.alt if not self.dry else cfg.alt
        nearest_person, people = self._people(dets, alt)
        if nearest_person is not None:
            self.t_person_ahead = t
            self.person_hist.append((t, nearest_person))
        # be conservative with jittery boxes: the closest estimate of the last moment counts
        self.person_hist = [(tp, d) for tp, d in self.person_hist if t - tp <= cfg.person_memory_s]
        if nearest_person is not None:
            nearest_person = min(d for _, d in self.person_hist)
        b = self._target(dets)
        self.balloon_streak = self.balloon_streak + 1 if b else 0
        if b:
            self.t_balloon = t
        dist = c.round_object_distance(b.box, cfg.balloon_d) if b else None
        cov = c.coverage(b.box) if b else None
        bearing = c.bearing(b.cx) if b else None
        holder = self._holder(b, dist, people) if b else None
        if holder is not None:
            self.t_held, self.holder_tid = t, holder.track_id
        held = t - self.t_held < cfg.held_memory_s
        target = cfg.held_dist if held else cfg.follow_dist
        self.held, self.target_dist, self.holder = held, target, holder
        vx = vz = yaw_rate = 0.0
        note = ""

        # the pilot (RC mode switch) or a failsafe took over: stop commanding.
        # A dry run with --rc-start follows the switch *position* instead of the Pixhawk's mode: indoors without GPS
        # the Pixhawk refuses GUIDED, but the switch can still be rehearsed on the bench. Real flights use the mode.
        mode = (getattr(v, "switch_mode", None) or v.mode) if self.dry else v.mode
        self.mode_used = mode
        in_flight = self.state in FLYING or (self.state == "TAKEOFF" and self.guided_seen)
        if (not self.dry or self.rc) and in_flight and mode != "GUIDED":
            self._go("PILOT", f"{'switch' if self.dry else 'mode'} is {mode}")
        if not self.dry and self.state in FLYING + ("PILOT",) and not v.armed:
            self._go("IDLE", "disarmed")
        # RC switch: GUIDED (with the drone armed by the pilot) starts or resumes the mission. In a dry run nothing
        # is sent, so GUIDED alone is enough: disarmed, props off, indoors without GPS
        if mode != "GUIDED":
            self.wait_switch = False
        if self.rc and mode == "GUIDED" and (v.armed or self.dry) and not self.wait_switch:
            if self.state == "IDLE":
                self._go("TAKEOFF" if alt < 0.3 else "SCAN", "pilot switched to GUIDED")
            elif self.state == "PILOT":
                self._go("SCAN", "pilot switched back to GUIDED")

        s = self.state
        if s == "TAKEOFF":
            if self.dry:
                self._go("SCAN", "dry run: assume airborne")
            elif self.rc and (v.mode != "GUIDED" or not v.armed):
                self._go("IDLE", "pilot left GUIDED or disarmed before take-off")
            elif v.mode != "GUIDED":
                if t - self.t_action > 1:
                    v.set_mode("GUIDED")
                    self.t_action = t
            elif not v.armed:
                self.guided_seen = True
                if t - self.t_action > 2:
                    v.arm()
                    self.t_action = t
            elif not self.takeoff_sent:
                self.guided_seen = True
                v.takeoff(cfg.alt)
                self.takeoff_sent = True
                note = "climbing"
            elif alt >= cfg.alt - cfg.alt_tol:
                self._go("SCAN", f"at {alt:.2f} m")
            if self.state == "TAKEOFF" and t - self.t_state > cfg.takeoff_timeout:
                self._go("LAND" if v.armed else "IDLE", "take-off timeout")

        elif s == "SCAN":
            yaw_rate = math.radians(cfg.scan_rate)
            yaw_now = v.pose()[3] if not self.dry else None
            if yaw_now is not None and self.last_yaw is not None:
                self.scan_turned += abs((yaw_now - self.last_yaw + math.pi) % (2 * math.pi) - math.pi)
            elif self.dry and self.last_yaw is not None:
                self.scan_turned += yaw_rate * (t - self.last_yaw)
            self.last_yaw = yaw_now if not self.dry else t
            note = f"turned {math.degrees(self.scan_turned):.0f} deg"
            if self.balloon_streak >= cfg.acquire_frames:
                self._go("ACQUIRE", f"balloon at {dist:.1f} m")

        elif s == "ACQUIRE":
            if b:
                yaw_rate = clamp(cfg.k_yaw * bearing, -math.radians(cfg.yaw_rate_max), math.radians(cfg.yaw_rate_max))
                if abs(math.degrees(bearing)) < cfg.centred_deg:
                    self.t_centred = self.t_centred if self.t_centred is not None else t
                    if t - self.t_centred > 0.5:
                        self._go("FOLLOW")
                else:
                    self.t_centred = None
            elif t - self.t_balloon > cfg.lost_s:
                self._lost(nearest_person)

        elif s == "FOLLOW":
            if b:
                vx, yaw_rate, too_close = self._follow_cmd(b, dist, cov, bearing, target)
                if too_close:
                    note = "TOO CLOSE: back off"
                # a fixed camera can't look up: optionally climb/descend to keep the balloon level
                if cfg.follow_alt and not self.dry:
                    below = dist * (b.cy - c.cy) / c.fy           # m the balloon is below the camera axis
                    target_alt = clamp(alt - below, cfg.alt_min, cfg.alt_max)
                    vz = clamp(cfg.k_alt * (alt - target_alt), -cfg.vz_max, cfg.vz_max)
            elif t - self.t_balloon > cfg.lost_s:
                self._lost(nearest_person)

        elif s == "LOST":
            note = "hovering"
            if nearest_person is not None:
                self._go("HOLD_PERSON", f"person {nearest_person:.1f} m ahead")
            elif self.balloon_streak >= cfg.acquire_frames:
                self._go("ACQUIRE", "balloon back")
            elif t - self.t_state > cfg.lost_wait_s:
                self._go("SCAN", "balloon not back")

        elif s == "HOLD_PERSON":
            note = "person ahead: holding"
            if self.balloon_streak >= cfg.acquire_frames:
                self._go("ACQUIRE", "balloon back")
            elif t - self.t_person_ahead > cfg.person_gone_s:
                self._go("SCAN", "person gone")

        elif s == "LAND":
            if self.dry or not v.armed:
                self.wait_switch = self.dry      # dry run: the switch must leave GUIDED before it starts again
                self._go("IDLE", "dry run: LAND not sent" if self.dry else "landed")

        # ---- safety layer: people ahead ----
        wanted_vx = vx
        vx = self._person_cap(vx, nearest_person, people, holder)
        if vx < wanted_vx:
            note = (note + "; " if note else "") + f"person {nearest_person:.1f} m: forward limited"

        # ---- height hold (lidar) ----
        if self.state in FLYING and not (cfg.follow_alt and self.state == "FOLLOW" and b):
            vz = clamp(cfg.k_alt * (alt - cfg.alt), -cfg.vz_max, cfg.vz_max)   # z is down: too high -> +vz

        if self.state in ("HOLD_PERSON", "HOLD", "LOST"):
            vx = yaw_rate = 0.0

        self.cmd = (vx, vz, yaw_rate)
        if self.state in FLYING and not self.dry:
            v.velocity_body(vx, 0.0, vz, yaw_rate)

        self._watch_events(b, dist, bearing, nearest_person)
        self.info = {
            "t": t, "state": self.state, "mode": getattr(v, "mode", "?"), "armed": getattr(v, "armed", False),
            "alt": alt, "vx": vx, "vz": vz, "yaw_rate_deg": math.degrees(yaw_rate),
            "balloon_dist": dist, "coverage": cov, "bearing_deg": math.degrees(bearing) if b is not None else None,
            "target": b, "person_ahead": nearest_person, "people": people, "note": note,
            "thinking": ("DRY RUN, nothing is sent to the Pixhawk. " if self.dry else "")
                        + self._explain(b, dist, cov, bearing, nearest_person, people, alt, vx, yaw_rate, wanted_vx),
        }
        return self.info

    # ---------------------------------------------------------------------------------------------
    def _follow_cmd(self, b, dist, cov, bearing, target):
        """Forward speed and yaw rate that keep the balloon centred at target m -> (vx, yaw_rate, too_close)."""
        cfg = self.cfg
        yaw_rate = clamp(cfg.k_yaw * bearing, -math.radians(cfg.yaw_rate_max), math.radians(cfg.yaw_rate_max))
        err = dist - target
        if cov >= cfg.too_close_cov or self.cam.edges_touched(b.box) >= 2:
            return -cfg.v_back_max, yaw_rate, True
        vx = 0.0
        if abs(err) > cfg.dead_band:
            vx = clamp(cfg.k_dist * (err - math.copysign(cfg.dead_band, err)), -cfg.v_back_max, cfg.v_fwd_max)
        return vx, yaw_rate, False

    def _person_cap(self, vx, nearest_person, people, holder):
        """Safety layer: no forward motion closer than person_keep (3 m) to a person ahead, none within person_stop.
        The person holding the balloon may be approached to held_dist (none within held_stop); everyone else keeps
        the full margin. Without a recognised holder every person ahead gets the full margin."""
        cfg = self.cfg
        if nearest_person is None or vx <= 0:
            return vx

        def cap(dist, keep, stop):
            return 0.0 if dist < stop else max(0.0, 0.5 * (dist - keep))
        if holder is None and not self.held:
            return min(vx, cap(nearest_person, cfg.person_keep, cfg.person_stop))   # memory-min, conservative
        for d, pd in people:
            if self._is_ahead(d, pd):
                is_holder = d is holder or (d.track_id is not None and d.track_id == self.holder_tid)
                vx = min(vx, cap(pd, cfg.held_dist, cfg.held_stop) if is_holder
                         else cap(pd, cfg.person_keep, cfg.person_stop))
        return vx

    def _event(self, text):
        self.events.append((round(self.t, 1), text))

    def _watch_events(self, b, dist, bearing, nearest_person):
        """Things worth a line in the page's event log: mode/arming, balloon and person seen or lost, FC messages."""
        v = self.v
        mode, armed = getattr(v, "mode", "?"), getattr(v, "armed", False)
        if mode != self.last_mode:
            if self.last_mode is not None:
                self._event(f"Flight mode {self.last_mode} → {mode}")
            self.last_mode = mode
        if armed != self.last_armed:
            if self.last_armed is not None:
                self._event("Armed" if armed else "Disarmed")
            self.last_armed = armed
        # appear at once, disappear only after a moment: single-frame dropouts would flood the log
        if b and not self.had_balloon:
            self._event(f"Balloon in view: {dist:.1f} m, {side(math.degrees(bearing))}")
            self.had_balloon = True
        elif not b and self.had_balloon and self.t - self.t_balloon > self.cfg.lost_s:
            self._event("Balloon out of view")
            self.had_balloon = False
        if nearest_person is not None and not self.had_person:
            self._event(f"Person ahead at {nearest_person:.1f} m")
            self.had_person = True
        elif nearest_person is None and self.had_person and self.t - self.t_person_ahead > 1.0:
            self._event("No person ahead any more")
            self.had_person = False
        texts = getattr(v, "texts", None)
        n = getattr(v, "n_texts", 0)
        if texts is not None and n > self.n_texts_seen:
            for text in list(texts)[-min(n - self.n_texts_seen, len(texts)):]:
                if self.t - self.fc_text_t.get(text, -1e9) > 60:     # PreArm warnings repeat every 30 s
                    self._event(f"Flight controller: {text}")
                    self.fc_text_t[text] = self.t
            self.n_texts_seen = n

    def _explain(self, b, dist, cov, bearing, person, people, alt, vx, yaw_rate, wanted_vx):
        """One plain-English line: what the mission sees, what it is doing and why (or, when the pilot flies,
        what it would do)."""
        cfg, s = self.cfg, self.state
        sees = f"balloon {dist:.1f} m, {side(math.degrees(bearing))}" if b else "no balloon in view"
        if person is not None:
            sees += f"; person {person:.1f} m ahead"
        elif people:
            sees += f"; {len(people)} person(s) to the side"

        def moving(vx_, yr):
            parts = []
            if abs(vx_) >= 0.02:
                parts.append(f"{'forward' if vx_ > 0 else 'back'} {abs(vx_):.2f} m/s")
            if abs(math.degrees(yr)) >= 1:
                parts.append(f"turn {'right' if yr > 0 else 'left'} {abs(math.degrees(yr)):.0f}°/s")
            return " and ".join(parts) or "hold still"

        def limited():
            if person is None or vx >= wanted_vx:
                return ""
            if self.holder is not None:
                return (f" Forward speed cut to {vx:.2f} m/s: staying {cfg.held_dist:.1f} m from the person holding "
                        f"the balloon and {cfg.person_keep:.0f} m from anyone else ahead.")
            return (f" Person {person:.1f} m ahead: " +
                    (f"no forward motion (closer than {cfg.person_stop:.1f} m)." if person < cfg.person_stop
                     else f"forward speed cut to {vx:.2f} m/s to stay {cfg.person_keep:.0f} m away."))

        if s == "IDLE":
            start = (f"Switch is in {self.mode_used}: put it in GUIDED to start (no arming needed in a dry run)."
                     if self.rc and self.dry else
                     "Pilot: arm, then switch to GUIDED to start." if self.rc else "Press t to start.")
            return f"Waiting on the ground ({self.last_mode}, {'armed' if self.last_armed else 'disarmed'}). {start} Sees: {sees}."
        if s == "TAKEOFF":
            return f"Taking off to {cfg.alt:.2f} m: now {alt:.2f} m, climbing slowly. Sees: {sees}."
        if s == "SCAN":
            if b:
                return (f"Scanning: balloon candidate at {dist:.1f} m, confirming "
                        f"({min(self.balloon_streak, cfg.acquire_frames)}/{cfg.acquire_frames} frames).")
            return (f"Scanning for a balloon: turned {math.degrees(self.scan_turned):.0f}° so far, turning right "
                    f"{cfg.scan_rate:.0f}°/s at {alt:.2f} m." + (f" Person {person:.1f} m ahead noted." if person else ""))
        if s == "ACQUIRE":
            if not b:
                return "Balloon just left the view: waiting 0.5 s before deciding."
            if abs(math.degrees(bearing)) < cfg.centred_deg:
                return f"Balloon centred at {dist:.1f} m: confirming for 0.5 s, then following."
            return f"Balloon found {dist:.1f} m away, {side(math.degrees(bearing))}: {moving(0, yaw_rate)} to face it."
        if s == "FOLLOW":
            if not b:
                return "Balloon not seen for a moment: keeping the last command for up to 0.5 s."
            target = self.target_dist
            whose = f"held by a person, keeping {target:.1f} m" if self.held else f"free balloon, keeping {target:.1f} m"
            err = dist - target
            if cov >= cfg.too_close_cov or self.cam.edges_touched(b.box) >= 2:
                why = f"balloon far too close ({100 * cov:.0f}% of the view): backing off."
            elif abs(err) <= cfg.dead_band:
                why = f"balloon at {dist:.1f} m, on target (±{cfg.dead_band:.1f}): holding distance."
            else:
                why = f"balloon at {dist:.1f} m, {abs(err):.1f} m too {'far' if err > 0 else 'close'}."
            return f"Following ({whose}): {why} Command: {moving(vx, yaw_rate)}.{limited()}"
        if s == "LOST":
            left = max(0.0, cfg.lost_wait_s - (self.t - self.t_state))
            return f"Balloon lost {self.t - self.t_balloon:.1f} s ago, nobody ahead: hovering, rescanning in {left:.1f} s."
        if s == "HOLD_PERSON":
            if person is not None:
                return (f"Balloon lost while a person is {person:.1f} m ahead: stopped and holding position "
                        f"until the balloon is back.")
            gone = self.t - self.t_person_ahead
            return f"Holding: person no longer seen for {gone:.1f} s; rescanning after {cfg.person_gone_s:.0f} s."
        if s == "HOLD":
            return f"Operator hold: hovering at {alt:.2f} m. Sees: {sees}."
        if s == "LAND":
            return f"Landing: {alt:.2f} m above the ground."
        if s == "PILOT":
            if b:
                w_vx, w_yr, _ = self._follow_cmd(b, dist, cov, bearing, self.target_dist)
                would = moving(self._person_cap(w_vx, person, people, self.holder), w_yr)
            else:
                would = "scan for a balloon"
            return (f"Pilot has control ({self.mode_used}): sending no commands. Sees: {sees}. "
                    f"In GUIDED it would {would}.")
        return f"{s}. Sees: {sees}."

    def _lost(self, nearest_person):
        if nearest_person is not None or self.t - self.t_person_ahead < self.cfg.lost_s:
            self._go("HOLD_PERSON", "balloon lost, person ahead")
        else:
            self._go("LOST", "balloon lost")


# -------------------------------------------------------------------------------------------------
# display

STATE_COLORS = {"IDLE": (160, 160, 160), "TAKEOFF": (0, 200, 255), "SCAN": (255, 200, 0), "ACQUIRE": (0, 255, 255),
                "FOLLOW": (0, 220, 0), "LOST": (0, 140, 255), "HOLD_PERSON": (0, 0, 255), "HOLD": (0, 0, 255),
                "PILOT": (255, 0, 255), "LAND": (200, 200, 200)}


def draw_overlay(frame, dets, info, cam, cfg):
    from drone_vision import draw_dets

    H, W = frame.shape[:2]
    draw_dets(frame, dets)
    # person corridor
    half = cfg.corridor * W / 2
    for x in (int(cam.cx - half), int(cam.cx + half)):
        for y in range(0, H, 24):
            cv2.line(frame, (x, y), (x, y + 10), (0, 220, 255), 1)
    cv2.drawMarker(frame, (int(cam.cx), int(cam.cy)), (255, 255, 255), cv2.MARKER_CROSS, 24, 1)
    b = info.get("target")
    if b is not None:
        cv2.rectangle(frame, tuple(map(int, b.box[:2])), tuple(map(int, b.box[2:])), (255, 255, 255), 3)
        cv2.line(frame, (int(cam.cx), int(cam.cy)), (int(b.cx), int(b.cy)), (255, 255, 255), 1)
    for d, dist in info.get("people", []):
        cv2.putText(frame, f"{dist:.1f} m", (int(d.box[0]), int(d.box[3]) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 255, 255), 2)

    # panel
    color = STATE_COLORS.get(info["state"], (255, 255, 255))
    cv2.rectangle(frame, (0, 0), (430, 150), (0, 0, 0), -1)
    cv2.putText(frame, info["state"], (10, 38), cv2.FONT_HERSHEY_SIMPLEX, 1.2, color, 3)
    armed = "ARMED" if info["armed"] else "disarmed"
    cv2.putText(frame, f"{info['mode']}  {armed}  alt {info['alt']:.2f} m", (10, 68), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (255, 255, 255), 1)
    if info["balloon_dist"] is not None:
        cv2.putText(frame, f"balloon {info['balloon_dist']:.2f} m  cover {100 * info['coverage']:.1f}%  "
                           f"bearing {info['bearing_deg']:+.0f}", (10, 92), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    if info["person_ahead"] is not None:
        cv2.putText(frame, f"person ahead {info['person_ahead']:.1f} m", (10, 116), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 0, 255), 2)
    cv2.putText(frame, info["note"][:60], (10, 140), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

    # command arrows, bottom right: forward/back bar and yaw arrow
    ox, oy = W - 110, H - 110
    cv2.circle(frame, (ox, oy), 70, (0, 0, 0), -1)
    cv2.arrowedLine(frame, (ox, oy), (ox, int(oy - 70 * info["vx"] / cfg.v_fwd_max)), (0, 255, 0), 4, tipLength=0.3)
    yr = info["yaw_rate_deg"] / cfg.yaw_rate_max
    cv2.arrowedLine(frame, (ox, oy + 50), (int(ox + 60 * yr), oy + 50), (255, 200, 0), 3, tipLength=0.3)
    cv2.putText(frame, f"vx {info['vx']:+.2f}  yaw {info['yaw_rate_deg']:+.0f}", (ox - 70, oy - 78),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    if info["person_ahead"] is not None:
        cv2.rectangle(frame, (0, H - 40), (W - 190, H), (0, 0, 200), -1)
        cv2.putText(frame, "PERSON AHEAD", (12, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
    cv2.putText(frame, "t start  s scan  h hold  r resume  l land  q quit", (W - 520, 22), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (255, 255, 255), 1)
    return frame


# -------------------------------------------------------------------------------------------------

def run(args, log=print):
    """Main loop. Returns the list of logged rows (used by the tests)."""
    from drone_vision import CameraModel, Detector, open_source
    from mav_vehicle import MockVehicle, Vehicle

    mock = args.connect == "mock"
    vehicle = MockVehicle(log=log) if mock else Vehicle(args.connect, log=log)
    cfg = Config(alt=args.alt, balloon_d=args.balloon_diameter, follow_dist=args.follow_dist,
                 held_dist=args.held_dist, follow_alt=args.follow_alt)
    if args.web:          # field use: the page's last saved settings win over the command line
        apply_settings(cfg, load_settings(), log)

    world = src = detector = None
    if args.source.startswith("virtual"):
        from virtual_world import VirtualWorld
        cam = CameraModel(args.width, args.height, args.hfov)
        world = VirtualWorld(args.source.partition(":")[2] or "drift", cam, seed=args.seed, noise=not args.no_noise)
        world.set_origin(vehicle.pose())
    else:
        src = open_source(args.source, args.width, args.height)
        W, H = src.size
        cam = CameraModel.load(W, H, args.hfov, args.calib_file)
        detector = Detector(args.model, args.conf)
        start_camera_watchdog(log)
    log(f"camera {cam.w}x{cam.h}, hfov {cam.hfov_deg():.1f} deg, fx {cam.fx:.0f} px")

    mission = Mission(vehicle, cam, cfg, log=log, dry_run=args.dry_run, rc_start=args.rc_start)
    if args.auto_start:
        mission.request("start")

    if args.log_dir:     # one CSV (and video with --record auto) per program start, named by date and time
        Path(args.log_dir).mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        args.log = args.log or str(Path(args.log_dir) / f"{stamp}.csv")
        if args.record == "auto":
            args.record = str(Path(args.log_dir) / f"{stamp}.mp4")

    web = None
    if args.web:
        from web_status import WebStatus

        def on_action(name):
            if name == "land":
                mission.request("land")
                return 200, {"msg": f"LAND requested (state {mission.state})"}
            b = mission.info.get("target")
            if b is None:
                return 409, {"msg": "no balloon in view: hold it 1.0 m away, centred, and try again"}
            cam.fx = cam.fy = args.calibrate_dist * max(b.w, b.h) / args.balloon_diameter
            cam.save_calibration(args.calib_file)
            return 200, {"msg": f"saved: fx {cam.fx:.0f} px = {cam.hfov_deg():.1f} deg field of view"}

        def on_config(body):
            if vehicle.armed:
                return 409, {"msg": "disarm first: settings can only change on the ground"}
            ok, msg = apply_settings(cfg, body, log)
            if not ok:
                return 400, {"msg": msg}
            save_settings(cfg)
            mission._event(f"Settings: {settings_text(cfg)}")
            return 200, {"msg": f"saved: {settings_text(cfg)}"}

        def on_network(body):
            if vehicle.armed:
                return 409, {"msg": "disarm first: Wi-Fi can only change on the ground"}
            from wifi_control import request_switch
            code, msg = request_switch(body.get("mode"), log)
            if code == 200:
                mission._event("Wi-Fi: " + msg.split(":")[0])
            return code, {"msg": msg}

        web = WebStatus(args.web, on_action, on_config, on_network)
        log(f"status page on port {args.web}")

    rows = []
    log_f = open(args.log, "w", newline="", buffering=1) if args.log else None   # line-buffered: survives a crash
    writer = None
    dt = 1 / args.rate
    t0 = time.monotonic()
    t_sim = 0.0
    quitting = None
    # Scenario clock: frozen until the drone is airborne, then running as if take-off had ended at
    # SCENARIO_AIRBORNE_S (when the mock gets there). SITL can take a minute to arm (GPS/EKF), and the
    # scenario's timed events must not happen while the drone is still on the ground.
    t_air, wt = None, 0.0
    video, trail, step = None, [], 0
    net_cache = [-1e9, None]
    try:
        while True:
            t = t_sim if mock else time.monotonic() - t0
            if world:
                if t_air is None and mission.state not in ("IDLE", "TAKEOFF"):
                    t_air = t
                wt = 0.0 if t_air is None else t - t_air + SCENARIO_AIRBORNE_S
                frame, dets, truth = world.step(wt, vehicle.pose(), render=not args.headless or bool(args.record) or bool(args.web))
            else:
                ok, frame = src.read()
                if not ok:
                    break
                CAMERA_WATCHDOG["last"] = time.monotonic()
                dets, truth = detector(frame), {}
            info = mission.update(t, dets)

            row = {k: info[k] for k in ("t", "state", "mode", "alt", "vx", "vz", "yaw_rate_deg", "balloon_dist",
                                        "coverage", "person_ahead")}
            row["scenario_t"] = wt if world else None
            row["note"] = info["note"]
            row["thinking"] = info["thinking"]
            row["true_balloon"] = truth.get("balloon")
            row["true_person"] = min(truth["people"]) if truth.get("people") else None
            if mock:      # kept for the tests only: a service on the drone runs for hours, the CSV has it all
                rows.append(row)
            if log_f:
                if writer is None:
                    writer = csv.DictWriter(log_f, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow({k: (f"{v:.3f}" if isinstance(v, float) else v) for k, v in row.items()})

            view = None
            if not args.headless or args.record or web:
                view = draw_overlay(frame, dets, info, cam, cfg)
                if world:   # camera view + bird's-eye map, side by side
                    if not trail or step % 3 == 0:
                        trail.append(world.drone_xy(vehicle.pose())[:2])
                    tb, tp = truth.get("balloon"), truth.get("people")
                    lines = [f"t {wt:5.1f} s   {info['state']}",
                             ("balloon %.2f m (true)" % tb) if tb is not None else "balloon: none",
                             ("nearest person %.2f m" % min(tp)) if tp else ""]
                    view = cv2.hconcat([view, world.top_view(wt, vehicle.pose(), trail, size=view.shape[0],
                                                             info=lines)])
            if web:
                status = {k: info[k] for k in ("state", "mode", "armed", "alt", "balloon_dist", "coverage",
                                                "person_ahead", "note", "thinking")}
                status["events"] = list(mission.events)[-15:]
                status["settings"] = {k: getattr(cfg, k) for k in SETTING_CHOICES}
                status["choices"] = SETTING_CHOICES
                status["locked"] = bool(vehicle.armed)
                if time.monotonic() - net_cache[0] > 3:      # nmcli takes ~50 ms; the page polls every 0.7 s
                    from wifi_control import network_state
                    net_cache[:] = [time.monotonic(), network_state()]
                status["network"] = net_cache[1]
                web.publish(view, status)
            if args.record and view is not None and info["state"] != "IDLE":   # no hours of ground footage
                if video is None:
                    video = cv2.VideoWriter(args.record, cv2.VideoWriter_fourcc(*"mp4v"),
                                            args.rate if world else 15, (view.shape[1], view.shape[0]))
                video.write(view)
            step += 1
            if not args.headless:
                cv2.imshow("balloon mission", view)
                key = cv2.waitKey(1) & 0xFF
                act = {ord("t"): "start", ord("s"): "scan", ord("h"): "hold", ord("r"): "resume",
                       ord("l"): "land"}.get(key)
                if act:
                    mission.request(act)
                if key == ord("q"):
                    mission.request("land")
                    quitting = t
            if quitting is not None and (mission.state == "IDLE" or t - quitting > 30):
                break
            if args.duration and (wt if world else t) >= args.duration:
                break

            if mock:
                vehicle.step(dt)
                t_sim += dt
                if not args.headless:
                    time.sleep(max(0.0, dt - 0.002) / args.speed)
            elif world:
                time.sleep(max(0.0, t0 + t + dt - time.monotonic()))     # virtual + SITL: real time
    except KeyboardInterrupt:
        pass
    finally:
        if src:
            src.close()
        if log_f:
            log_f.close()
        if video is not None:
            video.release()
            log(f"video: {to_h264(args.record, log)}")
        if web:
            web.close()
        if not args.headless:
            cv2.destroyAllWindows()
        vehicle.close()
    return rows


# What the page may set (only while disarmed). Heights: 6 ft and 10 ft.
SETTING_CHOICES = {"alt": [1.83, 3.05], "follow_dist": [1.0, 1.5, 2.0, 2.5], "held_dist": [1.5, 2.0, 2.5]}
SETTINGS_FILE = HERE / "mission_settings.json"


def settings_text(cfg):
    return (f"height {cfg.alt / 0.3048:.0f} ft ({cfg.alt:.2f} m), free balloon {cfg.follow_dist:.1f} m, "
            f"held balloon {cfg.held_dist:.1f} m")


def apply_settings(cfg, values, log=print):
    """Set height / distances from a dict, accepting only the listed choices. -> (ok, message)."""
    try:
        new = {k: float(values[k]) for k in SETTING_CHOICES if k in values}
    except (TypeError, ValueError):
        return False, "settings must be numbers"
    for k, v in new.items():
        if not any(abs(v - c) < 1e-6 for c in SETTING_CHOICES[k]):
            return False, f"{k} must be one of {SETTING_CHOICES[k]}"
    for k, v in new.items():
        setattr(cfg, k, v)
    if new:
        log(f"settings: {settings_text(cfg)}")
    return True, "ok"


def load_settings():
    try:
        return json.loads(SETTINGS_FILE.read_text())
    except (OSError, ValueError):
        return {}


def save_settings(cfg):
    SETTINGS_FILE.write_text(json.dumps({k: getattr(cfg, k) for k in SETTING_CHOICES}))


CAMERA_WATCHDOG = {"last": None}


def start_camera_watchdog(log, limit_s=5.0):
    """A camera that stops delivering frames (loose CSI cable, 'Camera frontend has timed out') blocks the read
    forever and freezes the mission. Exit instead; the systemd service restarts the program in a few seconds, and
    ArduPilot's GUID_TIMEOUT stops the drone meanwhile."""
    import os
    import threading

    CAMERA_WATCHDOG["last"] = time.monotonic() + 20          # first frames may take a while
    def watch():
        while True:
            time.sleep(1)
            if time.monotonic() - CAMERA_WATCHDOG["last"] > limit_s:
                log(f"camera: no frame for {limit_s:.0f} s (cable or sensor problem): exiting so the service restarts")
                os._exit(3)
    threading.Thread(target=watch, daemon=True).start()


def to_h264(path, log=print):
    """Re-encode OpenCV's MPEG-4 file as H.264 (plays everywhere: Windows, phones, browsers, PowerPoint) when
    ffmpeg is available (pip install imageio-ffmpeg). Returns the playable file's path."""
    try:
        import imageio_ffmpeg
        ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        import shutil
        ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        log("(install imageio-ffmpeg for an H.264 file; this one is MPEG-4 and plays in VLC)")
        return path
    import os
    import subprocess
    tmp = str(Path(path).with_suffix(".h264.mp4"))
    r = subprocess.run([ffmpeg, "-y", "-loglevel", "error", "-i", path, "-c:v", "libx264", "-pix_fmt", "yuv420p",
                        "-crf", "23", "-movflags", "+faststart", tmp], capture_output=True, text=True)
    if r.returncode != 0:
        log(f"H.264 conversion failed, keeping MPEG-4: {r.stderr.strip()[:200]}")
        return path
    os.replace(tmp, path)
    return path


def calibrate(args):
    """Hold the balloon --calibrate metres from the camera, centred; press c to save the focal length."""
    from drone_vision import CameraModel, Detector, draw_dets, open_source

    src = open_source(args.source, args.width, args.height)
    W, H = src.size
    cam = CameraModel(W, H, args.hfov)
    detector = Detector(args.model, args.conf)
    print(f"Hold the {args.balloon_diameter * 100:.0f} cm balloon {args.calibrate} m from the camera, centred. "
          f"c = save, q = quit")
    while True:
        ok, frame = src.read()
        if not ok:
            break
        balloons = [d for d in detector(frame) if d.name == "balloon"]
        draw_dets(frame, balloons)
        if balloons:
            b = max(balloons, key=lambda d: d.w * d.h)
            fx = args.calibrate * max(b.w, b.h) / args.balloon_diameter
            hfov = math.degrees(2 * math.atan(W / 2 / fx))
            cv2.putText(frame, f"fx {fx:.0f} px  ->  hfov {hfov:.1f} deg   (c = save)", (10, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
        cv2.imshow("calibrate", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("c") and balloons:
            CameraModel(W, H, fx=fx).save_calibration(args.calib_file)
            print(f"saved fx = {fx:.0f} px ({hfov:.1f} deg) to {args.calib_file}")
        elif key == ord("q"):
            break
    src.close()
    cv2.destroyAllWindows()


def default_model():
    for p in (HERE / "best_ncnn_model", HERE / "model" / "best_ncnn_model",
              HERE.parent / "production_runs" / "yolo11n_A_rgb_416_pi5" / "weights" / "best_ncnn_model"):
        if p.is_dir():
            return str(p)
    return str(HERE / "best_ncnn_model")


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", default="virtual:drift",
                    help="webcam | webcam:N | picam | video:FILE | virtual:SCENARIO (default virtual:drift)")
    ap.add_argument("--connect", default="mock",
                    help="mock | udpin:0.0.0.0:14551 (SITL) | /dev/ttyAMA0,921600 (Pixhawk on the Pi)")
    ap.add_argument("--model", default=default_model(), help="NCNN model folder")
    ap.add_argument("--conf", type=float, default=0.43)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--hfov", type=float, default=66.0, help="camera horizontal FOV in degrees (Pi Camera 3: 66)")
    ap.add_argument("--calib-file", default=str(HERE / "camera_calib.json"),
                    help="focal length saved by --calibrate (used for webcam/picam/video if present)")
    ap.add_argument("--calibrate", type=float, metavar="METRES", help="measure the focal length with the balloon "
                                                                      "held this far away")
    ap.add_argument("--alt", type=float, default=1.83, help="flight height in m (default 1.83 = 6 ft)")
    ap.add_argument("--follow-dist", type=float, default=1.0, help="distance to a free balloon in m")
    ap.add_argument("--held-dist", type=float, default=1.5,
                    help="distance to a balloon a person is holding, in m (also the closest to that person)")
    ap.add_argument("--balloon-diameter", type=float, default=0.30)
    ap.add_argument("--follow-alt", action="store_true", help="also climb/descend to keep the balloon level")
    ap.add_argument("--dry-run", action="store_true", help="decide but never command the vehicle")
    ap.add_argument("--auto-start", action="store_true", help="take off at once (no key press)")
    ap.add_argument("--headless", action="store_true", help="no window")
    ap.add_argument("--duration", type=float, default=0,
                    help="stop after this many seconds (0 = run until q); with a virtual source: scenario seconds")
    ap.add_argument("--rate", type=float, default=15, help="control rate in Hz for virtual/mock")
    ap.add_argument("--speed", type=float, default=1.0, help="mock only: play faster than real time")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--no-noise", action="store_true", help="virtual world: perfect detections")
    ap.add_argument("--log", help="write every control step to this CSV")
    ap.add_argument("--record", metavar="VIDEO.mp4", help="save what the window shows (virtual: camera view + "
                                                          "top-down map) to a video; works with --headless too; "
                                                          "'auto' = a timestamped file in --log-dir")
    ap.add_argument("--log-dir", help="write <date_time>.csv (and .mp4 with --record auto) here")
    ap.add_argument("--rc-start", action="store_true",
                    help="field mode: the pilot arms and switches to GUIDED to start the mission, LOITER to take "
                         "over; the program never arms or changes mode by itself")
    ap.add_argument("--web", type=int, metavar="PORT", help="status page with live view, LAND and calibrate buttons")
    ap.add_argument("--calibrate-dist", type=float, default=1.0,
                    help="balloon distance in m for the page's calibrate button (default 1.0)")
    return ap.parse_args(argv)


def main():
    import signal

    def stop(*_):
        raise KeyboardInterrupt      # systemd stop: same clean exit as Ctrl+C (logs and video closed properly)
    signal.signal(signal.SIGTERM, stop)
    args = parse_args()
    if args.calibrate:
        calibrate(args)
    else:
        run(args)


if __name__ == "__main__":
    main()
