"""
Shared perception for the balloon drone, used by balloon_mission.py and PiSetup/cam_stream.py.

    Det             one detection: voted class name, raw class name, conf, box (frame pixels), track id
    Detector        YOLO (NCNN) + ByteTrack + class voting, the same steps as pi_detect.py
    CameraModel     pinhole geometry: focal length from the FOV, distance / bearing / screen coverage of a box
    WebcamSource    USB camera (OpenCV; DirectShow on Windows, V4L2 on Linux)
    PiCamSource     Raspberry Pi camera (picamera2)
    VideoSource     a video file, played at its own frame rate
    draw_dets       boxes + labels on a frame
"""

import json
import math
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from pi_detect import COLORS, ClassVoter, LatestFrame, letterbox, open_camera

NAMES = ["balloon", "bird", "person"]          # model class order
NAME_COLORS = {NAMES[i]: c for i, c in COLORS.items()}

PI_CAM3_HFOV = 66.0                            # Camera Module 3 standard lens; the Wide model is 102


@dataclass
class Det:
    name: str          # class after tracking + voting: what to act on
    raw: str           # what the model said this frame
    conf: float
    box: tuple         # x1, y1, x2, y2 in frame pixels
    track_id: int = None

    @property
    def cx(self):
        return (self.box[0] + self.box[2]) / 2

    @property
    def cy(self):
        return (self.box[1] + self.box[3]) / 2

    @property
    def w(self):
        return self.box[2] - self.box[0]

    @property
    def h(self):
        return self.box[3] - self.box[1]


class TrackClassifier:
    """One class per track: ClassVoter's vote, plus the safety rule that a track the model calls "person" with
    conf >= override_conf for override_frames frames in a row is a person whatever the vote says.

    Per frame: call classify() for every tracked detection, then end_frame(). side_px is the box's smaller
    side in model-input pixels.
    """

    def __init__(self, n_classes, person_id, override_conf=0.6, override_frames=3, vote_decay=0.9, vote_full_px=48):
        self.voter = ClassVoter(n_classes, vote_decay, vote_full_px)
        self.person_id = person_id
        self.override_conf, self.override_frames = override_conf, override_frames
        self.streak, self.seen, self.n = {}, set(), 0

    def classify(self, tid, raw, conf, side_px):
        self.seen.add(tid)
        c = self.voter.update(tid, raw, conf, side_px, self.n)
        strong = raw == self.person_id and conf >= self.override_conf
        self.streak[tid] = self.streak.get(tid, 0) + 1 if strong else 0
        return self.person_id if self.streak[tid] >= self.override_frames else c

    def end_frame(self):
        for tid in [t for t in self.streak if t not in self.seen]:
            del self.streak[tid]
        self.voter.prune(self.n)
        self.seen.clear()
        self.n += 1


class Detector:
    """YOLO + ByteTrack + class voting on full frames. Returns a list of Det."""

    def __init__(self, model_dir, conf=0.43, person_override_conf=0.6, person_override_frames=3,
                 vote_decay=0.9, vote_full_px=48):
        from ultralytics import YOLO
        from ultralytics.utils import YAML

        meta = YAML.load(Path(model_dir) / "metadata.yaml")
        self.imgsz = meta["imgsz"][0] if isinstance(meta["imgsz"], list) else meta["imgsz"]
        self.model = YOLO(str(model_dir), task="detect")
        self.names = self.model.names
        person_id = next((i for i, v in self.names.items() if v == "person"), None)
        self.classes = TrackClassifier(len(self.names), person_id, person_override_conf, person_override_frames,
                                       vote_decay, vote_full_px)
        self.conf = conf

    def __call__(self, frame):
        x, (r, px, py, _, _) = letterbox(frame, self.imgsz)
        res = self.model.track(x, persist=True, tracker="bytetrack.yaml", imgsz=self.imgsz, conf=self.conf,
                               agnostic_nms=True, verbose=False)[0]
        boxes = res.boxes
        ids = boxes.id.int().tolist() if boxes.id is not None else [None] * len(boxes)
        dets = []
        for (x1, y1, x2, y2), raw, s, tid in zip(boxes.xyxy.tolist(), boxes.cls.int().tolist(),
                                                 boxes.conf.tolist(), ids):
            c = raw if tid is None else self.classes.classify(tid, raw, s, min(x2 - x1, y2 - y1))
            box = ((x1 - px) / r, (y1 - py) / r, (x2 - px) / r, (y2 - py) / r)   # undo letterbox
            dets.append(Det(self.names[c], self.names[raw], s, box, tid))
        self.classes.end_frame()
        return dets


def draw_dets(frame, dets, thick=None):
    H, W = frame.shape[:2]
    thick = thick or max(2, W // 640)
    scale = max(0.5, W / 2000)
    for d in dets:
        color = NAME_COLORS.get(d.name, (0, 255, 0))
        x1, y1, x2, y2 = map(int, d.box)
        label = d.name + ("" if d.track_id is None else f" #{d.track_id}") + f" {d.conf:.2f}"
        if d.raw != d.name:
            label += f" (raw {d.raw})"
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, thick)
        cv2.putText(frame, label, (x1, max(y1 - 6, 16)), cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick)
    return frame


class CameraModel:
    """Pinhole camera, level and facing forward. fx from the horizontal FOV, or from a calibration."""

    def __init__(self, width, height, hfov_deg=PI_CAM3_HFOV, fx=None):
        self.w, self.h = width, height
        self.fx = fx if fx else (width / 2) / math.tan(math.radians(hfov_deg) / 2)
        self.fy = self.fx                       # square pixels
        self.cx, self.cy = width / 2, height / 2

    @classmethod
    def load(cls, width, height, hfov_deg, calib_file):
        """A saved calibration (fx at its resolution) wins over the FOV; fx scales with the image width."""
        try:
            c = json.loads(Path(calib_file).read_text())
            return cls(width, height, fx=c["fx"] * width / c["width"])
        except (OSError, ValueError, KeyError):
            return cls(width, height, hfov_deg)

    def save_calibration(self, calib_file):
        Path(calib_file).write_text(json.dumps({"fx": self.fx, "width": self.w, "height": self.h}))

    def hfov_deg(self):
        return math.degrees(2 * math.atan(self.w / 2 / self.fx))

    def bearing(self, x):
        """Angle of image column x from the optical axis, radians, positive = right."""
        return math.atan((x - self.cx) / self.fx)

    def coverage(self, box):
        x1, y1, x2, y2 = self.clip(box)
        return max(0.0, x2 - x1) * max(0.0, y2 - y1) / (self.w * self.h)

    def clip(self, box):
        x1, y1, x2, y2 = box
        return max(0, x1), max(0, y1), min(self.w, x2), min(self.h, y2)

    def edges_touched(self, box, margin=3):
        x1, y1, x2, y2 = box
        return sum((x1 <= margin, y1 <= margin, x2 >= self.w - margin, y2 >= self.h - margin))

    def round_object_distance(self, box, diameter_m):
        """Distance to a round object (balloon) of known diameter, from the box width (a balloon is a little
        taller than wide, and its knot/string can stretch the box down). If the frame cuts the box at the
        side, the height is the better measure, so the larger visible side is used."""
        x1, y1, x2, y2 = self.clip(box)
        cut_side = box[0] < 3 or box[2] > self.w - 3
        side = max(x2 - x1, y2 - y1) if cut_side else x2 - x1
        return self.fx * diameter_m / side if side > 1 else float("inf")

    def person_distance(self, box, cam_height_m, person_height_m=1.7, shoulder_m=0.45):
        """Conservative (smallest) of the distance estimates that the visible part of a person allows:
        full height if head and feet are in frame, ground contact if the feet are, shoulder width otherwise."""
        x1, y1, x2, y2 = box
        est = []
        top_in, bottom_in = y1 > 3, y2 < self.h - 3
        if top_in and bottom_in and y2 - y1 > 1:
            est.append(self.fy * person_height_m / (y2 - y1))
        if bottom_in and y2 > self.cy + 1 and cam_height_m > 0.2:
            est.append(cam_height_m * self.fy / (y2 - self.cy))        # feet on flat ground
        cx1, _, cx2, _ = self.clip(box)
        if cx2 - cx1 > 1 and x1 > 3 and x2 < self.w - 3:
            est.append(self.fx * shoulder_m / (cx2 - cx1))
        if not est:
            return 0.5      # cut on every side: right in front of the camera
        return min(est)


class WebcamSource:
    def __init__(self, index=0, width=1280, height=720, fps=30):
        self.cap, _ = open_camera(str(index), width, height, fps)
        if not self.cap.isOpened():
            raise SystemExit(f"cannot open camera {index}")
        self.reader = LatestFrame(self.cap)
        self.size = (int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))

    def read(self):
        ok, frame = self.reader.read()
        return ok and frame is not None, (frame.copy() if frame is not None else None)

    def close(self):
        self.reader.stop()
        self.cap.release()


class VideoSource:
    def __init__(self, path, loop=True, realtime=True):
        self.cap = cv2.VideoCapture(str(path))
        if not self.cap.isOpened():
            raise SystemExit(f"cannot open video {path}")
        self.loop, self.realtime = loop, realtime
        self.dt = 1 / (self.cap.get(cv2.CAP_PROP_FPS) or 30)
        self.size = (int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        self.t_next = time.perf_counter()

    def read(self):
        if self.realtime:
            wait = self.t_next - time.perf_counter()
            if wait > 0:
                time.sleep(wait)
            self.t_next = max(self.t_next + self.dt, time.perf_counter() - self.dt)
        ok, frame = self.cap.read()
        if not ok and self.loop:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self.cap.read()
        return ok, frame

    def close(self):
        self.cap.release()


class PiCamSource:
    def __init__(self, width=1280, height=720, fps=30, rotate180=False):
        from libcamera import Transform
        from picamera2 import Picamera2

        self.cam = Picamera2()
        self.cam.configure(self.cam.create_video_configuration(
            main={"size": (width, height), "format": "RGB888"},       # B,G,R byte order, as OpenCV expects
            controls={"FrameRate": fps},
            transform=Transform(hflip=1, vflip=1) if rotate180 else Transform()))
        self.cam.start()
        try:
            from libcamera import controls
            self.cam.set_controls({"AfMode": controls.AfModeEnum.Continuous})
        except Exception:
            pass
        self.size = (width, height)

    def read(self):
        return True, self.cam.capture_array("main")

    def close(self):
        self.cam.stop()


def open_source(spec, width=1280, height=720, fps=30):
    """'webcam' / 'webcam:1' / 'picam' / 'video:FILE' -> a source with read(), close() and size."""
    kind, _, arg = spec.partition(":")
    if kind == "webcam":
        return WebcamSource(int(arg or 0), width, height, fps)
    if kind == "picam":
        return PiCamSource(width, height, fps)
    if kind == "video":
        return VideoSource(arg)
    raise SystemExit(f"unknown source {spec!r}")
