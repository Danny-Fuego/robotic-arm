#!/usr/bin/env python3
"""Follow an object: the base turns to keep a detected object centred in the camera.

No camera-to-arm calibration needed. The D435i rides on the shoulder link, so when
the base turns, the camera turns with it. Each frame we measure how far (in degrees)
the object sits left or right of the image centre and nudge the base toward it.

Run from the repo root, Jetson first, then servo power ON:
    source /mnt/nvme/venv-vision/bin/activate
    python3 vision/follow.py                       # follow a cup
    python3 vision/follow.py --target "cell phone"
    python3 vision/follow.py --target bottle --gain 0.4

Keys in the window: q = quit (the arm holds where it is).
Only the base moves. Shoulder, elbow and wrist hold whatever pose the arm is in,
so put the arm in a pose that sees the table first (e.g. end of demo_poses.py).
"""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np
import pyrealsense2 as rs
from ultralytics import YOLO

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, "calibration"), os.path.join(ROOT, "kinematics")]
os.chdir(ROOT)
from calibrate_ads import JOINTS, PotReader, Arm      # noqa: E402
from fk_test import cmd_from_real, real_from_cmd      # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--target", default="cup", help="COCO class to follow")
p.add_argument("--model", default="yolo11n.pt")
p.add_argument("--conf", type=float, default=0.4)
p.add_argument("--gain", type=float, default=0.3, help="fraction of the error corrected per frame")
p.add_argument("--deadband", type=float, default=3.0, help="deg; ignore smaller errors (stops jitter)")
p.add_argument("--max-step", type=float, default=2.0, help="deg; most the base moves per frame")
p.add_argument("--limit", type=float, default=80.0, help="deg; base stays within +/- this (cables!)")
args = p.parse_args()

# ---------------- arm: hold every joint where it is ----------------
arm = Arm(PotReader())
ARM = ("base", "shoulder", "elbow", "wrist")
ch = {j: JOINTS[j][0] for j in ARM}
cur = {}
for j in ARM:
    m = arm.measured_cmd(ch[j], n=10)
    rng = arm.kit.servo[ch[j]].actuation_range
    if m is None or not -5 <= m <= rng + 5:
        sys.exit(f"{j} reads {m} (expected 0-{rng}). Is the servo power on? Nothing moved.")
    cur[j] = min(max(m, 0), rng)
    arm.kit.servo[ch[j]].angle = cur[j]          # hold: same angle it's already at, so no jump
base_real = real_from_cmd("base", cur["base"])
if abs(base_real) > args.limit:
    sys.exit(f"Base is at {base_real:+.0f} deg, outside +/-{args.limit:.0f}. Turn it back toward "
             f"forward first (servo power off, by hand). Nothing moved.")
print(f"Holding pose. Base at {base_real:+.1f} deg. Following '{args.target}'.")

# ---------------- camera + detector ----------------
model = YOLO(args.model)
cls = [k for k, v in model.names.items() if v == args.target]
if not cls:
    sys.exit(f"'{args.target}' isn't a COCO class. Try cup, bottle, 'cell phone', person...")

pipe, cfg = rs.pipeline(), rs.config()
cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
prof = pipe.start(cfg)
intr = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
for _ in range(15):          # let auto-exposure settle
    pipe.wait_for_frames()

t0, n, fps = time.time(), 0, 0.0
try:
    while True:
        c = pipe.wait_for_frames().get_color_frame()
        if not c:
            continue
        img = np.asanyarray(c.get_data())
        r = model.predict(img, device=0, conf=args.conf, classes=cls, verbose=False)[0]

        status = "searching"
        if len(r.boxes):
            b = max(r.boxes, key=lambda b: float(b.conf))          # most confident one
            x1, y1, x2, y2 = map(int, b.xyxy[0].tolist())
            cx = (x1 + x2) / 2
            # horizontal angle of the object from the camera's optical axis (+ = right in image)
            err = math.degrees(math.atan2(cx - intr.ppx, intr.fx))
            if abs(err) > args.deadband:
                # object right of centre -> turn right; base + is LEFT, so subtract
                step = max(-args.max_step, min(args.max_step, args.gain * err))
                base_real = max(-args.limit, min(args.limit, base_real - step))
                cur["base"] = cmd_from_real("base", base_real)
                arm.kit.servo[ch["base"]].angle = cur["base"]
                status = f"turning {'right' if step > 0 else 'left'}  err {err:+.1f} deg"
            else:
                status = f"centred  err {err:+.1f} deg"
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(img, f"{args.target} {float(b.conf):.2f}", (x1, max(y1 - 8, 15)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
        if abs(base_real) >= args.limit - 0.01:
            status += "  (at limit)"

        n += 1
        if time.time() - t0 >= 1:
            fps, t0, n = n / (time.time() - t0), time.time(), 0
        cv2.line(img, (int(intr.ppx), 0), (int(intr.ppx), img.shape[0]), (255, 255, 0), 1)
        cv2.putText(img, f"{fps:.1f} FPS  base {base_real:+.1f} deg  {status}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 2)
        cv2.imshow("follow", img)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
finally:
    pipe.stop()
    cv2.destroyAllWindows()
    print(f"Stopped. Base holding at {base_real:+.1f} deg. "
          f"Turn the servo supply OFF before shutting down the Jetson.")
