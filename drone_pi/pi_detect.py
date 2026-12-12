"""
Real-time balloon / bird / person detection on a Raspberry Pi 5 with a USB webcam (Logitech C920s).

Pipeline (identical to training, see prepare_experiments.py):
    webcam frame (1280x720) -> letterbox to the model size -> [grayscale] -> [CLAHE] -> NCNN model on CPU

The preprocessing mode and input size are read from the model's metadata.yaml, so the same script
runs the A (RGB) model or a B/C (1-channel) model; pass --clahe for a C model.

Tracking (on by default, --no-track turns it off):
    ByteTrack gives every object an ID that survives across frames. Each track's class is a vote over
    its recent frames (ClassVoter), so a balloon that is briefly called "person" up close, or "bird" as a
    small dot in the sky, keeps showing as balloon. Small boxes count less in the vote: at a few pixels
    the class is mostly a guess. Safety: a track the model calls "person" confidently for a few frames
    in a row is treated as a person straight away, whatever the vote says.

Setup on the Pi (Raspberry Pi OS 64-bit, Python 3.11+):
    python -m venv ~/yolo && source ~/yolo/bin/activate
    pip install ultralytics ncnn lap
    unzip yolo11n_A_rgb_416_pi5.zip                    # from colab_train_pi5.ipynb

Usage:
    python pi_detect.py --model best_ncnn_model --conf 0.43 --show       # webcam window (desktop session)
    python pi_detect.py --model best_ncnn_model --conf 0.43              # headless, prints FPS + detections
    python pi_detect.py --model best_ncnn_model --save out.mp4 --log detections.csv
    python pi_detect.py --model best_ncnn_model --source test_video.mp4 --show   # test on a video file
    Press q in the window (or Ctrl+C) to stop.
"""

import argparse
import csv
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

PAD = 114
COLORS = {0: (0, 0, 255), 1: (255, 128, 0), 2: (0, 200, 0)}  # BGR: balloon red, bird blue, person green


def on_person(people, frame_w, frame_h):
    """Called on every frame with at least one confident person.

    people: list of (conf, (x1, y1, x2, y2), track_id) in frame pixels, largest first; track_id is None
    with --no-track. The box's share of the frame height
    is a rough "how close" signal: a person filling most of the frame is near the drone.

    This is where the flight-controller command goes (e.g. a MAVLink BRAKE/LOITER/HOLD mode change or a
    velocity-zero setpoint via pymavlink or MAVSDK). It is left empty on purpose: wire it to your autopilot and
    test it with props off.
    """
    pass


class ClassVoter:
    """Keeps one class per track: a decayed, size-weighted vote over the track's detections.

    Each detection adds conf * size_weight to its class, size_weight = min(box side / full_px, 1) but at least
    0.2 (model-input pixels), so a confident close view outweighs many tiny, ambiguous ones. Older votes fade by
    `decay` per frame, scaled by the same weight: a big, clear detection changes the class in under a second,
    while a stream of tiny ones (a far balloon called "bird") takes several seconds to overturn it.
    """

    def __init__(self, n_classes, decay=0.9, full_px=48, forget=90):
        self.n, self.decay, self.full_px, self.forget = n_classes, decay, full_px, forget
        self.scores, self.last = {}, {}

    def update(self, tid, cls, conf, side_px, frame_idx):
        w = min(max(side_px / self.full_px, 0.2), 1.0)
        s = self.scores.get(tid)
        if s is None:
            s = np.zeros(self.n)
        else:
            s = s * self.decay ** ((frame_idx - self.last[tid]) * w)
        s[cls] += conf * w
        self.scores[tid], self.last[tid] = s, frame_idx
        return int(s.argmax())

    def prune(self, frame_idx):
        for tid in [t for t, f in self.last.items() if frame_idx - f > self.forget]:
            del self.scores[tid], self.last[tid]


class LatestFrame:
    """Reads the camera in a background thread and keeps only the newest frame, so latency never builds up
    when detection is slower than the camera."""

    def __init__(self, cap):
        self.cap = cap
        self.frame = None
        self.ok = True
        self.lock = threading.Lock()
        self.new = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.ok:
            ok, frame = self.cap.read()
            with self.lock:
                self.ok, self.frame = ok, frame
            self.new.set()

    def read(self):
        self.new.wait(timeout=2)
        self.new.clear()
        with self.lock:
            return self.ok, self.frame

    def stop(self):
        self.ok = False


def open_camera(source, width, height, fps):
    if source.isdigit():
        # V4L2 on the Pi / Linux; DirectShow on Windows (for desk tests), which also honours the MJPG request
        cap = cv2.VideoCapture(int(source), cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_V4L2)
        # The C920s only reaches 30 FPS at 720p with MJPG; the default YUYV mode drops to ~10 FPS
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_FPS, fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap, True
    return cv2.VideoCapture(source), False


def letterbox(img, size):
    h, w = img.shape[:2]
    r = size / max(h, w)
    nw, nh = round(w * r), round(h * r)
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_AREA if r < 1 else cv2.INTER_LINEAR)
    px, py = (size - nw) // 2, (size - nh) // 2
    out = np.full((size, size) + img.shape[2:], PAD, dtype=np.uint8)
    out[py:py + nh, px:px + nw] = resized
    return out, (r, px, py, nw, nh)


def make_preprocess(size, channels, clahe):
    enhancer = cv2.createCLAHE(clipLimit=clahe[0], tileGridSize=(clahe[1], clahe[1])) if clahe else None

    def preprocess(frame):
        boxed, geom = letterbox(frame, size)
        if channels == 3:
            return boxed, geom
        gray = cv2.cvtColor(boxed, cv2.COLOR_BGR2GRAY)
        if enhancer is not None:
            _, px, py, nw, nh = geom
            gray[py:py + nh, px:px + nw] = enhancer.apply(gray[py:py + nh, px:px + nw])
        return gray, geom

    return preprocess


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", required=True, help="NCNN model folder (contains metadata.yaml) or a .pt file")
    ap.add_argument("--source", default="0", help="camera index (default 0) or a video file")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--conf", type=float, default=0.25, help="confidence threshold")
    ap.add_argument("--clahe", action="store_true", help="apply CLAHE (only for a C / gray+CLAHE model)")
    ap.add_argument("--clahe-clip", type=float, default=2.0)
    ap.add_argument("--clahe-tile", type=int, default=8)
    ap.add_argument("--show", action="store_true", help="show a preview window")
    ap.add_argument("--save", help="write the annotated video to this .mp4")
    ap.add_argument("--log", help="append every detection to this .csv")
    ap.add_argument("--max-frames", type=int, default=0, help="stop after N frames (0 = run until stopped)")
    ap.add_argument("--report-every", type=float, default=2.0, help="seconds between console reports")
    ap.add_argument("--person-alert-conf", type=float, default=0.4,
                    help="confidence at which a person triggers the alert / on_person() (default 0.4)")
    ap.add_argument("--no-track", action="store_true", help="plain per-frame detection, no track IDs or class voting")
    ap.add_argument("--tracker", default="bytetrack.yaml", help="Ultralytics tracker config (bytetrack.yaml / botsort.yaml)")
    ap.add_argument("--vote-decay", type=float, default=0.9, help="per-frame fade of a track's class votes")
    ap.add_argument("--vote-full-px", type=float, default=48,
                    help="box side (model pixels) at which a detection gets a full vote; smaller ones count less")
    ap.add_argument("--person-override-conf", type=float, default=0.6,
                    help="a track called person at this conf ...")
    ap.add_argument("--person-override-frames", type=int, default=3,
                    help="... for this many frames in a row is a person, whatever the vote says")
    args = ap.parse_args()
    # imported here, so other scripts can reuse this file's helpers without Ultralytics installed
    from ultralytics import YOLO
    from ultralytics.utils import YAML  # Ultralytics' own loader; PyYAML is not always installed with it

    # Model + its training-time input settings
    model_path = Path(args.model)
    meta_file = model_path / "metadata.yaml"
    meta = YAML.load(meta_file) if meta_file.is_file() else {}
    imgsz = meta.get("imgsz", [416])[0] if isinstance(meta.get("imgsz"), list) else meta.get("imgsz", 416)
    channels = int(meta.get("channels", 3))
    model = YOLO(str(model_path), task="detect")
    names = model.names
    if args.clahe and channels == 3:
        raise SystemExit("--clahe is for a 1-channel (C) model; this model is RGB")
    mode = "RGB" if channels == 3 else ("gray + CLAHE" if args.clahe else "gray")
    preprocess = make_preprocess(imgsz, channels, (args.clahe_clip, args.clahe_tile) if args.clahe else None)
    print(f"model {model_path} | input {imgsz}x{imgsz} {mode} | classes {names}")
    person_id = next((i for i, v in names.items() if v == "person"), None)
    if person_id is None:
        print("note: this model has no 'person' class, so the person alert is off")

    cap, is_camera = open_camera(args.source, args.width, args.height, args.fps)
    if not cap.isOpened():
        raise SystemExit(f"cannot open source {args.source}")
    W, H = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    src_fps = cap.get(cv2.CAP_PROP_FPS) or args.fps
    print(f"source {args.source}: {W}x{H} @ {src_fps:.0f} FPS")
    reader = LatestFrame(cap) if is_camera else None

    writer = cv2.VideoWriter(args.save, cv2.VideoWriter_fourcc(*"mp4v"), src_fps, (W, H)) if args.save else None
    log_f = open(args.log, "a", newline="") if args.log else None
    log = csv.writer(log_f) if log_f else None
    if log_f and log_f.tell() == 0:
        log.writerow(["time", "frame", "track_id", "class", "raw_class", "conf", "x1", "y1", "x2", "y2"])
    track = not args.no_track
    voter = ClassVoter(len(names), args.vote_decay, args.vote_full_px)
    person_streak = {}   # track id -> consecutive frames the model said person with conf >= override conf
    print("tracking + class voting on" if track else "tracking off (--no-track)")

    # warm-up so the first report isn't skewed by model loading
    dummy = np.full((H, W, 3), PAD, dtype=np.uint8)
    for _ in range(3):
        model.predict(preprocess(dummy)[0], imgsz=imgsz, conf=args.conf, verbose=False)

    n = 0
    person_active, t_person_print = False, 0.0
    t_report = time.perf_counter()
    window = {"frames": 0, "pre": 0.0, "model": 0.0, "found": {v: 0 for v in names.values()}}
    try:
        while True:
            ok, frame = reader.read() if reader else cap.read()
            if not ok or frame is None:
                break
            frame = frame.copy() if reader else frame

            t0 = time.perf_counter()
            x, (r, px, py, _, _) = preprocess(frame)
            t1 = time.perf_counter()
            if track:
                # agnostic NMS: one object never gets two overlapping boxes of different classes
                res = model.track(x, persist=True, tracker=args.tracker, imgsz=imgsz, conf=args.conf,
                                  agnostic_nms=True, verbose=False)[0]
            else:
                res = model.predict(x, imgsz=imgsz, conf=args.conf, verbose=False)[0]
            t2 = time.perf_counter()

            now = time.time()
            people = []
            boxes = res.boxes
            ids = boxes.id.int().tolist() if track and boxes.id is not None else [None] * len(boxes)
            seen = set()
            for (x1, y1, x2, y2), raw, s, tid in zip(boxes.xyxy.tolist(), boxes.cls.int().tolist(),
                                                     boxes.conf.tolist(), ids):
                c = raw
                if tid is not None:
                    seen.add(tid)
                    c = voter.update(tid, raw, s, min(x2 - x1, y2 - y1), n)
                    strong = raw == person_id and s >= args.person_override_conf
                    person_streak[tid] = person_streak.get(tid, 0) + 1 if strong else 0
                    if person_streak[tid] >= args.person_override_frames:
                        c = person_id   # safety first: a steady, confident person is never voted away
                # undo letterbox: model coords -> original frame coords
                x1, x2 = (x1 - px) / r, (x2 - px) / r
                y1, y2 = (y1 - py) / r, (y2 - py) / r
                window["found"][names[c]] += 1
                if c == person_id and (s >= args.person_alert_conf or raw != person_id):
                    people.append((s, (x1, y1, x2, y2), tid))
                if log:
                    log.writerow([f"{now:.3f}", n, "" if tid is None else tid, names[c], names[raw], f"{s:.3f}",
                                  int(x1), int(y1), int(x2), int(y2)])
                if args.show or writer:
                    color = COLORS.get(c, (0, 255, 0))
                    label = names[c] + ("" if tid is None else f" #{tid}") + f" {s:.2f}"
                    if raw != c:
                        label += f" (raw {names[raw]})"
                    cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
                    cv2.putText(frame, label, (int(x1), max(int(y1) - 6, 16)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
            if track:
                for tid in [t for t in person_streak if t not in seen]:
                    del person_streak[tid]
                voter.prune(n)

            if people:
                people.sort(key=lambda p: -(p[1][2] - p[1][0]) * (p[1][3] - p[1][1]))
                on_person(people, W, H)
                conf0, (bx1, by1, bx2, by2), _ = people[0]
                # print when a person appears, then at most once a second while one stays in view
                if not person_active or now - t_person_print >= 1.0:
                    print(f"PERSON DETECTED x{len(people)} | nearest conf {conf0:.2f} "
                          f"box ({int(bx1)},{int(by1)})-({int(bx2)},{int(by2)}) "
                          f"height {100 * (by2 - by1) / H:.0f}% of frame", flush=True)
                    t_person_print = now
                if args.show or writer:
                    cv2.rectangle(frame, (0, H - 50), (W, H), (0, 0, 200), -1)
                    cv2.putText(frame, f"PERSON x{len(people)} - STOP", (12, H - 14),
                                cv2.FONT_HERSHEY_SIMPLEX, 1.1, (255, 255, 255), 3)
            elif person_active:
                print("person cleared", flush=True)
            person_active = bool(people)

            window["frames"] += 1
            window["pre"] += t1 - t0
            window["model"] += t2 - t1
            n += 1

            if args.show or writer:
                fps_now = 1 / max(t2 - t0, 1e-6)
                cv2.putText(frame, f"{fps_now:.1f} FPS", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
                if writer:
                    writer.write(frame)
                if args.show:
                    cv2.imshow("balloon / bird / person", frame)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break

            if time.perf_counter() - t_report >= args.report_every:
                elapsed = time.perf_counter() - t_report
                f = window["frames"]
                print(f"{f / elapsed:5.1f} FPS | preprocess {1000 * window['pre'] / f:5.1f} ms | "
                      f"model {1000 * window['model'] / f:5.1f} ms | detections { {k: v for k, v in window['found'].items() if v} }")
                t_report = time.perf_counter()
                window = {"frames": 0, "pre": 0.0, "model": 0.0, "found": {v: 0 for v in names.values()}}

            if args.max_frames and n >= args.max_frames:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if reader:
            reader.stop()
        cap.release()
        if writer:
            writer.release()
        if log_f:
            log_f.close()
        if args.show:
            cv2.destroyAllWindows()
        print(f"processed {n} frames")


if __name__ == "__main__":
    main()
