import os
import time
import urllib.request

import cv2
import mediapipe as mp
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

# Download the body tracking model the first time you run it
MODEL = "pose_landmarker_lite.task"
if not os.path.exists(MODEL):
    print("Downloading model...")
    urllib.request.urlretrieve(
        "https://storage.googleapis.com/mediapipe-models/pose_landmarker/"
        "pose_landmarker_lite/float16/latest/pose_landmarker_lite.task", MODEL)

detector = vision.PoseLandmarker.create_from_options(vision.PoseLandmarkerOptions(
    base_options=python.BaseOptions(model_asset_path=MODEL),
    running_mode=vision.RunningMode.VIDEO))

# Which body points to connect with lines (MediaPipe numbers 33 points)
BONES = [(11, 12), (11, 13), (13, 15), (12, 14), (14, 16),   # shoulders and arms
         (11, 23), (12, 24), (23, 24),                       # torso
         (23, 25), (25, 27), (24, 26), (26, 28)]             # legs

cam = cv2.VideoCapture(0)
start = time.time()

while True:
    ret, frame = cam.read()
    if not ret:
        break
    frame = cv2.flip(frame, 1)
    original = frame.copy()
    h, w, _ = frame.shape

    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
    result = detector.detect_for_video(image, int((time.time() - start) * 1000))

    if result.pose_landmarks:
        body = result.pose_landmarks[0]
        pts = [(int(p.x * w), int(p.y * h)) for p in body]

        for a, b in BONES:
            cv2.line(frame, pts[a], pts[b], (255, 255, 255), 3)
        for i in range(11, 29):
            cv2.circle(frame, pts[i], 6, (0, 0, 255), -1)

        # Hands up check: wrist is higher than the nose (smaller y = higher)
        nose_y = pts[0][1]
        left_up = pts[15][1] < nose_y
        right_up = pts[16][1] < nose_y
        if left_up and right_up:
            label = "Both hands up!"
        elif left_up or right_up:
            label = "One hand up"
        else:
            label = "Hands down"
        cv2.putText(frame, label, (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 3)

    cv2.imshow("Body Tracking (s = save, q = quit)", frame)

    key = cv2.waitKey(1) & 0xFF
    if key == ord('s'):
        cv2.imwrite("original.png", original)
        cv2.imwrite("modified.png", frame)
        print("Saved original.png and modified.png")
    elif key == ord('q'):
        break

cam.release()
cv2.destroyAllWindows()
cv2.waitKey(1)