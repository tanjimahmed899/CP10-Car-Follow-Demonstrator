"""
Run the car model with ByteTrack on a recorded video and write an annotated copy (every frame, source frame rate).

    python detect_video.py TestVideo/Test1.MP4                 # -> TestVideo/Test1_detected.mp4
    python detect_video.py IN.mp4 --out OUT.mp4 --width 1280

Green box = car the mission would follow. Grey box = rejected by the mission's box filter (plausible()).
"""

import argparse
import time
from collections import defaultdict, deque
from pathlib import Path

import cv2
from ultralytics import YOLO

HERE = Path(__file__).resolve().parent


def plausible(box, w, h, max_frac=0.25, margin=3):
    # same rule as Deployment/2_raspberry_pi/car_mission.py (not imported: that pulls in pymavlink)
    x1, y1, x2, y2 = box
    edges = (x1 <= margin) + (y1 <= margin) + (x2 >= w - margin) + (y2 >= h - margin)
    return (x2 - x1) * (y2 - y1) <= max_frac * w * h and edges < 3


def to_h264(path):
    """OpenCV can only write mp4v, which phones, browsers and many players refuse. Re-encode to H.264 if
    ffmpeg is available (pip install imageio-ffmpeg, or ffmpeg on PATH)."""
    import shutil
    import subprocess
    try:
        import imageio_ffmpeg
        ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        print("note: mp4v video; for wide support: pip install imageio-ffmpeg and run again")
        return
    tmp = path.with_name(path.stem + "_h264.mp4")
    subprocess.run([ffmpeg, "-y", "-loglevel", "error", "-i", str(path), "-c:v", "libx264", "-pix_fmt", "yuv420p",
                    "-crf", "23", "-movflags", "+faststart", str(tmp)], check=True)
    tmp.replace(path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("video")
    ap.add_argument("--out")
    ap.add_argument("--model", default=str(HERE / "car_ncnn_model"))
    ap.add_argument("--conf", type=float, default=0.4)          # car_mission.py default
    ap.add_argument("--imgsz", type=int, default=416)
    ap.add_argument("--width", type=int, default=1280, help="output width (the mission camera is 1280x720)")
    args = ap.parse_args()
    src = Path(args.video)
    out = Path(args.out) if args.out else src.with_name(src.stem + "_detected.mp4")

    model = YOLO(args.model, task="detect")
    cap = cv2.VideoCapture(str(src))
    fps_src, n = cap.get(cv2.CAP_PROP_FPS) or 30, int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    writer, trails = None, defaultdict(lambda: deque(maxlen=40))
    found = rejected = 0
    ids, t0, i = set(), time.perf_counter(), 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        i += 1
        frame = cv2.resize(frame, (args.width, round(frame.shape[0] * args.width / frame.shape[1])))
        h, w = frame.shape[:2]
        t = time.perf_counter()
        b = model.track(frame, persist=True, tracker="bytetrack.yaml", imgsz=args.imgsz, conf=args.conf,
                        verbose=False)[0].boxes
        infer_ms = (time.perf_counter() - t) * 1000
        good = False
        for k, (box, s) in enumerate(zip(b.xyxy.tolist(), b.conf.tolist())):
            tid = int(b.id[k]) if b.id is not None else None
            x1, y1, x2, y2 = map(int, box)
            if not plausible(box, w, h):
                rejected += 1
                cv2.rectangle(frame, (x1, y1), (x2, y2), (150, 150, 150), 2)
                cv2.putText(frame, f"rejected {s:.2f}", (x1, max(y1 - 6, 16)), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                            (150, 150, 150), 2)
                continue
            good = True
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 220, 0), 2)
            cv2.putText(frame, f"car #{tid} {s:.2f}" if tid else f"car {s:.2f}", (x1, max(y1 - 6, 16)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 220, 0), 2)
            if tid:
                ids.add(tid)
                trails[tid].append(((x1 + x2) // 2, (y1 + y2) // 2))
                pts = trails[tid]
                for j in range(1, len(pts)):
                    cv2.line(frame, pts[j - 1], pts[j], (0, 200, 255), 2, cv2.LINE_AA)
        found += good
        cv2.drawMarker(frame, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 30, 2)   # where the drone is
        cv2.putText(frame, f"frame {i}/{n}  car in {100 * found / i:.0f}% of frames  model {infer_ms:.0f} ms",
                    (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        if writer is None:
            writer = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), fps_src, (w, h))
        writer.write(frame)
        if i % 300 == 0:
            print(f"{i}/{n} frames, {i / (time.perf_counter() - t0):.1f} FPS", flush=True)
    cap.release()
    if writer:
        writer.release()
        to_h264(out)
    print(f"done: {out}\nframes {i}, car found in {found} ({100 * found / max(i, 1):.1f}%), "
          f"rejected boxes {rejected}, track IDs {sorted(ids)}")


if __name__ == "__main__":
    main()
