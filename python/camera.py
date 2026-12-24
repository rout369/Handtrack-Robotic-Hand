"""HandTrack - live hand detection and landmark extraction (Milestones 01 and 05).

Run from anywhere; all paths are relative to the HandTrack/ project folder:
    python python/camera.py                          # live view
    python python/camera.py --record data/fist.jsonl # press r to start/stop recording
    python python/camera.py --stdout                 # also stream JSON Lines to stdout
    python python/camera.py --stdout --no-window     # headless; stop with Ctrl+C
    python python/camera.py --hands 1                # track one hand only (can be faster)

Keys in the camera window:  q = quit   r = start/stop recording (needs --record)

With --stdout, everything meant for people goes to stderr, because stdout carries
the data for the C++ analyzer.
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

# Quieter console: MediaPipe / TensorFlow print many INFO lines at startup.
# (Must be set before mediapipe is imported.)
os.environ.setdefault("TF_CPP_MIN_LOG_LEVEL", "2")
os.environ.setdefault("GLOG_minloglevel", "2")

import cv2
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision

from protocol import FpsMeter, Stats, make_record, round_pts, write_line

ROOT = Path(__file__).resolve().parent.parent
MODEL_PATH = str(ROOT / "models" / "hand_landmarker.task")
WARMUP_FRAMES = 30  # the first frames are slow (model start-up); keep them out of the statistics

# Pairs of landmark indices that form the hand skeleton
CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),          # thumb
    (0, 5), (5, 6), (6, 7), (7, 8),          # index
    (5, 9), (9, 10), (10, 11), (11, 12),     # middle
    (9, 13), (13, 14), (14, 15), (15, 16),   # ring
    (13, 17), (17, 18), (18, 19), (19, 20),  # little
    (0, 17),                                 # palm edge
]

# BGR colors: (skeleton lines, joint dots) per hand label
HAND_COLORS = {
    "Left": ((0, 255, 0), (0, 0, 255)),        # green lines, red dots
    "Right": ((255, 160, 0), (0, 255, 255)),   # blue lines, yellow dots
}
DEFAULT_COLORS = ((200, 200, 200), (0, 0, 255))


def build_detector(num_hands=2):
    if not os.path.exists(MODEL_PATH):
        raise FileNotFoundError(
            f"{MODEL_PATH} not found. Download hand_landmarker.task into models/."
        )
    options = vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=MODEL_PATH),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=num_hands,
        min_hand_detection_confidence=0.5,
        min_hand_presence_confidence=0.5,
        min_tracking_confidence=0.5,
    )
    return vision.HandLandmarker.create_from_options(options)


def draw_hand(frame, landmarks, label):
    line_color, dot_color = HAND_COLORS.get(label, DEFAULT_COLORS)
    h, w = frame.shape[:2]
    pts = [(int(lm.x * w), int(lm.y * h)) for lm in landmarks]
    for a, b in CONNECTIONS:
        cv2.line(frame, pts[a], pts[b], line_color, 2)
    for p in pts:
        cv2.circle(frame, p, 4, dot_color, -1)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--record", help="path of a .jsonl file to record into (relative to the project folder)")
    parser.add_argument("--cam", type=int, default=0)
    parser.add_argument("--hands", type=int, choices=[1, 2], default=2,
                        help="maximum number of hands to track (1 may be faster)")
    parser.add_argument("--stdout", action="store_true",
                        help="stream one JSON line per frame to stdout (for the C++ analyzer)")
    parser.add_argument("--no-window", action="store_true",
                        help="do not open the camera window (stop with Ctrl+C)")
    args = parser.parse_args()
    show_window = not args.no_window

    detector = build_detector(args.hands)
    cap = cv2.VideoCapture(args.cam, cv2.CAP_DSHOW)  # CAP_DSHOW: faster on Windows
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not cap.isOpened():
        raise RuntimeError("Could not open camera")

    out_stream = sys.stdout.buffer if args.stdout else None  # binary: no \r\n translation
    if args.stdout:
        print("camera.py: streaming JSON Lines to stdout", file=sys.stderr)
    stats = Stats()
    fps_meter = FpsMeter(window=30)
    fps = 0.0
    prev_capture = None

    out_file = None
    recording = False
    frame_id = 0
    start = time.perf_counter()

    try:
        while True:
            ok, frame = cap.read()
            t_capture_ns = time.time_ns()     # wall-clock time the frame arrived
            t_capture = time.perf_counter()
            if not ok:
                break
            measured = frame_id >= WARMUP_FRAMES
            if prev_capture is not None and measured:
                stats.add("frame interval", (t_capture - prev_capture) * 1000)
            prev_capture = t_capture

            frame = cv2.flip(frame, 1)  # mirror view (MediaPipe's Left/Right labels assume this)
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)

            t0 = time.perf_counter()
            timestamp_ms = int((t0 - start) * 1000)
            result = detector.detect_for_video(mp_image, timestamp_ms)
            infer_ms = (time.perf_counter() - t0) * 1000

            hands_out = []
            for lms, wlms, handed in zip(result.hand_landmarks,
                                         result.hand_world_landmarks,
                                         result.handedness):
                label = handed[0].category_name
                if show_window:
                    draw_hand(frame, lms, label)
                    wrist = lms[0]
                    cv2.putText(frame, label,
                                (int(wrist.x * frame.shape[1]),
                                 int(wrist.y * frame.shape[0]) + 25),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                                HAND_COLORS.get(label, DEFAULT_COLORS)[0], 2)
                hands_out.append({
                    "label": label,
                    "score": round(handed[0].score, 4),
                    "landmarks": round_pts(lms),
                    # Real 3D coordinates in meters (no aspect-ratio distortion)
                    "world_landmarks": round_pts(wlms),
                })

            record = make_record(frame_id, timestamp_ms, t_capture_ns, infer_ms, hands_out)

            if recording and out_file:
                out_file.write(json.dumps(record, separators=(",", ":")) + "\n")

            if out_stream is not None:
                try:
                    write_line(out_stream, record)
                except (BrokenPipeError, OSError):
                    print("camera.py: the receiving program closed; stopping.", file=sys.stderr)
                    break
                if measured:
                    stats.add("capture -> sent", (time.perf_counter() - t_capture) * 1000)
                    stats.add("MediaPipe inference", infer_ms)

            fps = fps_meter.tick()  # frames over the last 30 frames / time they took

            if show_window:
                status = f"Hands: {len(hands_out)}  FPS: {fps:.1f}  Inference: {infer_ms:.1f} ms"
                cv2.putText(frame, status, (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, (255, 255, 255), 2)
                if recording:
                    cv2.putText(frame, "REC", (10, 55), cv2.FONT_HERSHEY_SIMPLEX,
                                0.7, (0, 0, 255), 2)
                cv2.imshow("HandTrack", frame)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                if key == ord("r") and args.record:
                    if recording:
                        recording = False
                    else:
                        if out_file is None:
                            rec_path = ROOT / args.record
                            rec_path.parent.mkdir(parents=True, exist_ok=True)
                            out_file = open(rec_path, "w", encoding="utf-8")
                        recording = True
            frame_id += 1
    except KeyboardInterrupt:
        pass
    finally:
        if out_file:
            out_file.close()
        cap.release()
        detector.close()
        if show_window:
            cv2.destroyAllWindows()
        if args.stdout:
            mean_interval = stats.mean("frame interval")
            avg_fps = 1000.0 / mean_interval if mean_interval > 0 else 0.0
            print("camera.py: %d frames, camera loop %.1f FPS on average "
                  "(first %d warm-up frames excluded)" % (frame_id, avg_fps, WARMUP_FRAMES),
                  file=sys.stderr)
            print(stats.summary(), file=sys.stderr)


if __name__ == "__main__":
    main()
