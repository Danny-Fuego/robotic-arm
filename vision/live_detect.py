"""Live YOLO + D435i depth on the Jetson.

Run:
    source /mnt/nvme/venv-vision/bin/activate
    python3 vision/live_detect.py                  # all 80 COCO classes
    python3 vision/live_detect.py --classes cup bottle "cell phone"

Keys in the window: q = quit, s = save a snapshot.
Each box shows class, confidence and distance (Z, metres) from the camera,
taken as the median depth of a small patch at the box centre.
"""
import argparse
import time

import cv2
import numpy as np
import pyrealsense2 as rs
from ultralytics import YOLO

p = argparse.ArgumentParser()
p.add_argument("--model", default="yolo11n.pt")
p.add_argument("--conf", type=float, default=0.4)
p.add_argument("--classes", nargs="*", default=None, help="class names to keep")
args = p.parse_args()

model = YOLO(args.model)
names = model.names
keep = [k for k, v in names.items() if v in args.classes] if args.classes else None

# --- camera: colour + depth, depth aligned to the colour image ---
pipe, cfg = rs.pipeline(), rs.config()
cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
prof = pipe.start(cfg)
scale = prof.get_device().first_depth_sensor().get_depth_scale()   # raw units -> metres
align = rs.align(rs.stream.color)
intr = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
for _ in range(15):          # let auto-exposure settle
    pipe.wait_for_frames()


def box_depth(depth, x1, y1, x2, y2):
    """Median depth (m) of the middle fifth of the box; None if no valid pixels."""
    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
    w, h = max(2, (x2 - x1) // 10), max(2, (y2 - y1) // 10)
    patch = depth[max(cy - h, 0):cy + h, max(cx - w, 0):cx + w].astype(np.float32) * scale
    patch = patch[patch > 0]
    return (float(np.median(patch)) if patch.size else None), cx, cy


t0, n, fps, last_print = time.time(), 0, 0.0, 0.0
try:
    while True:
        frames = align.process(pipe.wait_for_frames())
        c, d = frames.get_color_frame(), frames.get_depth_frame()
        if not c or not d:
            continue
        img = np.asanyarray(c.get_data())
        depth = np.asanyarray(d.get_data())

        r = model.predict(img, device=0, conf=args.conf, classes=keep, verbose=False)[0]
        report = []
        for b in r.boxes:
            x1, y1, x2, y2 = map(int, b.xyxy[0].tolist())
            z, cx, cy = box_depth(depth, x1, y1, x2, y2)
            name = names[int(b.cls)]
            label = f"{name} {float(b.conf):.2f}"
            if z:
                X, Y, Z = rs.rs2_deproject_pixel_to_point(intr, [cx, cy], z)  # metres, camera frame
                label += f"  {Z:.2f} m"
                report.append(f"{name}: X={X:+.3f} Y={Y:+.3f} Z={Z:.3f} m")
            else:
                label += "  no depth"
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.circle(img, (cx, cy), 4, (0, 0, 255), -1)
            cv2.putText(img, label, (x1, max(y1 - 8, 15)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

        n += 1
        if time.time() - t0 >= 1:
            fps, t0, n = n / (time.time() - t0), time.time(), 0
        if report and time.time() - last_print > 1:      # print 3-D positions once a second
            print(" | ".join(report))
            last_print = time.time()

        cv2.putText(img, f"{fps:.1f} FPS", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        cv2.imshow("D435i + YOLO", img)
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        if k == ord("s"):
            cv2.imwrite(f"detect_{int(time.time())}.jpg", img)
finally:
    pipe.stop()
    cv2.destroyAllWindows()
