"""Runs the REAL python/camera.py main loop with a fake camera and a fake MediaPipe,
so the streaming path can be tested without a webcam or the model file.
 
    python3 tests/mock_camera_run.py | ./cpp/build/stream_analyzer
    python3 tests/mock_camera_run.py --frames 300
 
The fake hand cycles between an open hand and a fist (about every 3 seconds) with
a little noise. Frames are paced at ~30 FPS like a real camera.
"""
import math
import os
import random
import sys
import tempfile
import time
import types
 
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "python"))
 
N_FRAMES = 200
if "--frames" in sys.argv:
    N_FRAMES = int(sys.argv[sys.argv.index("--frames") + 1])
 
 
# ---- a synthetic hand (same shape as the C++ tests), in metres ----
def _hand(ext):
    p = [(0.0, 0.0, 0.0)] * 21
    p = list(p)
 
    def fin(m, pi, d, t, x):
        p[m] = (x, 3, 0)
        p[pi] = (x, 5, 0)
        if ext:
            p[d], p[t] = (x, 6.5, 0), (x, 7.5, 0)
        else:
            p[d], p[t] = (x, 5, -1.5), (x, 4, -1.5)
 
    fin(5, 6, 7, 8, 1.5); fin(9, 10, 11, 12, .5); fin(13, 14, 15, 16, -.5); fin(17, 18, 19, 20, -1.5)
    p[1], p[2] = (1, 1, 0), (2, 1.5, 0)
    p[3] = (3.5, 2.5, 0) if ext else (1, 2, 0)
    p[4] = (4.5, 3, 0) if ext else (0, 2, 0)
    return [tuple(c * 0.02 for c in q) for q in p]
 
 
OPEN, FIST = _hand(True), _hand(False)
P = types.SimpleNamespace
 
 
def fake_pose(i):
    phase = (i % 180) / 180.0                      # 0..1 over 6 seconds
    t = 0.5 - 0.5 * math.cos(2 * math.pi * phase)  # 0 -> 1 -> 0 smoothly
    return [tuple(a * (1 - t) + b * t + random.gauss(0, 0.001) for a, b in zip(o, f))
            for o, f in zip(OPEN, FIST)]
 
 
# ---- fake cv2 ----
class FakeFrame:
    shape = (480, 640, 3)
 
 
class FakeCap:
    def __init__(self, *a, **k):
        self.i = 0
 
    def set(self, *a):
        pass
 
    def isOpened(self):
        return True
 
    def read(self):
        if self.i >= N_FRAMES:
            return False, None
        time.sleep(1 / 30)
        self.i += 1
        return True, FakeFrame()
 
    def release(self):
        pass
 
 
cv2 = types.ModuleType("cv2")
cv2.VideoCapture = FakeCap
cv2.CAP_DSHOW = cv2.CAP_PROP_FRAME_WIDTH = cv2.CAP_PROP_FRAME_HEIGHT = 0
cv2.COLOR_BGR2RGB = cv2.FONT_HERSHEY_SIMPLEX = 0
cv2.flip = lambda f, c: f
cv2.cvtColor = lambda f, c: f
for name in ("line", "circle", "putText", "imshow", "destroyAllWindows"):
    setattr(cv2, name, lambda *a, **k: None)
cv2.waitKey = lambda ms: -1
sys.modules["cv2"] = cv2
 
 
# ---- fake mediapipe ----
class FakeDetector:
    frame = 0
 
    def detect_for_video(self, image, ts):
        w = fake_pose(FakeDetector.frame)
        FakeDetector.frame += 1
        world = [P(x=a, y=b, z=c) for a, b, c in w]
        image_lms = [P(x=0.5 + a * 4, y=0.7 - b * 4, z=c) for a, b, c in w]
        return P(hand_landmarks=[image_lms], hand_world_landmarks=[world],
                 handedness=[[P(category_name="Left", score=0.98)]])
 
    def close(self):
        pass
 
 
mp = types.ModuleType("mediapipe")
mp.Image = lambda image_format=None, data=None: data
mp.ImageFormat = P(SRGB=0)
tasks = types.ModuleType("mediapipe.tasks")
mp_python = types.ModuleType("mediapipe.tasks.python")
mp_python.BaseOptions = lambda **k: None
vision = types.ModuleType("mediapipe.tasks.python.vision")
vision.HandLandmarkerOptions = lambda **k: None
vision.RunningMode = P(VIDEO=0)
vision.HandLandmarker = P(create_from_options=lambda opts: FakeDetector())
tasks.python = mp_python
mp.tasks = tasks
mp_python.vision = vision
sys.modules.update({"mediapipe": mp, "mediapipe.tasks": tasks,
                    "mediapipe.tasks.python": mp_python,
                    "mediapipe.tasks.python.vision": vision})
 
import camera  # noqa: E402  (the real camera.py, now using the fakes)
 
with tempfile.NamedTemporaryFile(suffix=".task") as fake_model:
    camera.MODEL_PATH = fake_model.name          # build_detector only checks that it exists
    sys.argv = ["camera.py", "--stdout", "--no-window"]
    camera.main()
 