import json
import os
import time
import traceback
import sys
from maix import camera, image
import maix
import cv2
import numpy as np

OUT = '/tmp/codex_maixcam_test'
os.makedirs(OUT, exist_ok=True)
results = {'maixpy': maix.__version__, 'opencv': cv2.__version__, 'tests': []}
thresholds = [[15, 85, 20, 80, 0, 70], [15, 90, -80, -15, -10, 70], [10, 80, -10, 60, -90, -20]]
qr = cv2.QRCodeDetector()

def hsv_blobs(img):
    hsv = cv2.cvtColor(image.image2cv(img), cv2.COLOR_BGR2HSV)
    ranges = [((0, 80, 50), (10, 255, 255)), ((35, 60, 40), (85, 255, 255)), ((90, 60, 40), (135, 255, 255))]
    found = []
    for idx, (lo, hi) in enumerate(ranges):
        mask = cv2.inRange(hsv, lo, hi)
        if idx == 0:
            mask |= cv2.inRange(hsv, (170, 80, 50), (179, 255, 255))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        found.append([cv2.minAreaRect(c)[0] for c in contours if cv2.contourArea(c) >= 100])
    return found

def circles(img):
    gray = cv2.cvtColor(image.image2cv(img), cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 1.2)
    c = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, 1.5, 30, param1=100, param2=30, minRadius=10, maxRadius=100)
    return 0 if c is None else len(c[0])

width = int(sys.argv[1]) if len(sys.argv) > 1 else 320
height = int(sys.argv[2]) if len(sys.argv) > 2 else 240
for width, height in [(width, height)]:
    cam = None
    try:
        cam = camera.Camera(width, height, fps=30)
        for _ in range(15):
            cam.read()
        phases = [('capture', 60, lambda im: None), ('maix_lab_blobs', 30, lambda im: len(im.find_blobs(thresholds, area_threshold=100, pixels_threshold=100))), ('opencv_hsv_blobs', 30, hsv_blobs), ('opencv_hough_circles', 10, circles), ('opencv_qr', 3, lambda im: qr.detectAndDecode(image.image2cv(im))[0]), ('maix_qr', 10, lambda im: len(im.find_qrcodes()))]
        for name, n, fn in phases:
            durations = []
            start = time.perf_counter()
            for _ in range(n):
                im = cam.read()
                t = time.perf_counter()
                last = fn(im)
                durations.append((time.perf_counter() - t) * 1000)
            elapsed = time.perf_counter() - start
            row = {'resolution': [width, height], 'phase': name, 'frames': n, 'elapsed_s': round(elapsed, 3), 'pipeline_fps': round(n / elapsed, 2), 'algorithm_ms_mean': round(float(np.mean(durations)), 2), 'algorithm_ms_p95': round(float(np.percentile(durations, 95)), 2), 'last_result': last}
            results['tests'].append(row)
            print(json.dumps(row), flush=True)
        im.save(OUT + '/capture_%dx%d.jpg' % (width, height))
    except Exception:
        results.setdefault('errors', []).append(traceback.format_exc())
        traceback.print_exc()
    finally:
        if cam is not None:
            cam.close()
            del cam
        with open(OUT + '/results_%dx%d.json' % (width, height), 'w') as f:
            json.dump(results, f, indent=2)
print('BENCHMARK_DONE', flush=True)
