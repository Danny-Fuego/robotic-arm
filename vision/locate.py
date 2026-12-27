"""Where is the target, in the ARM's coordinates?  (pick plan steps 4-6)

Nothing moves. It reads the base + shoulder angles from the pots, finds the
target with YOLO, and prints its position in the arm's frame (same frame as FK/IK:
mm, origin under the base axis at the base-plate level, x forward, y left, z up).

Run (servo power ON so the pots read, arm holding still):
    source /mnt/nvme/venv-vision/bin/activate
    python3 vision/locate.py                  # target = mouse
    python3 vision/locate.py --target cup

Check it with a ruler: x = how far in front of the base axis, y = how far left
(negative = right), z = height above the base plate (tabletop is about -10).
Keys: q = quit.
"""
import argparse, math, os, sys, time
from collections import deque

import cv2
import numpy as np
import pyrealsense2 as rs
from ultralytics import YOLO

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, "calibration"), os.path.join(ROOT, "kinematics")]
os.chdir(ROOT)
from calibrate_ads import PotReader, JOINTS, load_fits           # noqa: E402
from fk_test import CAL, real_from_cmd, h                         # noqa: E402
from ik import solve, within_limits                               # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--target", default="mouse")
p.add_argument("--model", default="yolo11n.pt")
p.add_argument("--conf", type=float, default=0.4)
p.add_argument("--frames", type=int, default=10, help="frames in the rolling median")
args = p.parse_args()

CAM = CAL["camera"]
FWD, UP, SIDE = CAM["origin_forward_mm"], CAM["up_mm"], CAM["origin_sideways_mm"]
PITCH = math.radians(CAM.get("pitch_vs_upper_arm_deg", 0.0))

# --- joint angles from the pots (actual, not commanded) ---
pots, fits = PotReader(), load_fits()


def joint_real(j):
    off, sc = fits[j]
    v, _ = pots.read(JOINTS[j][1], n=10)
    return real_from_cmd(j, (v - off) / sc)


def cam_to_arm(Xc, Yc, Zc, base_deg, shoulder_deg):
    """RealSense point (m; x right, y down, z forward) -> arm frame (mm)."""
    s = math.radians(shoulder_deg) - PITCH          # camera tilts down as the shoulder leans forward
    u = np.array([math.cos(s), 0.0, math.sin(s)])   # along the upper arm ("camera up")
    f = np.array([math.sin(s), 0.0, -math.cos(s)])  # camera looking direction
    left = np.array([0.0, 1.0, 0.0])
    lens = np.array([0.0, 0.0, h]) + FWD * f + UP * u + SIDE * left
    P = lens + 1000 * (Zc * f - Yc * u - Xc * left)  # base still facing forward here
    b = math.radians(base_deg)                       # then turn the whole thing by the base yaw
    return np.array([P[0] * math.cos(b) - P[1] * math.sin(b),
                     P[0] * math.sin(b) + P[1] * math.cos(b), P[2]])


def reachable(x, y, z):
    """Steepest gripper pitch (deg, -90 = straight down) that puts the fingertips 50 mm
    above (x, y, z) within the joint limits; None if no pitch works."""
    for pitch in range(-90, 1, 5):
        if any(within_limits(a) for a in solve(x, y, z + 50, pitch)):
            return pitch
    return None


# --- camera + model (same setup as live_detect.py) ---
model = YOLO(args.model)
tid = [k for k, v in model.names.items() if v == args.target]
if not tid:
    sys.exit(f"'{args.target}' is not a YOLO class")
pipe, cfg = rs.pipeline(), rs.config()
cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
prof = pipe.start(cfg)
scale = prof.get_device().first_depth_sensor().get_depth_scale()
align = rs.align(rs.stream.color)
intr = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
for _ in range(15):
    pipe.wait_for_frames()

hist = deque(maxlen=args.frames)      # (cx, cy, z) of the locked target, last N frames
last = 0.0
try:
    while True:
        fr = align.process(pipe.wait_for_frames())
        c, d = fr.get_color_frame(), fr.get_depth_frame()
        if not c or not d:
            continue
        img, depth = np.asanyarray(c.get_data()), np.asanyarray(d.get_data())
        r = model.predict(img, device=0, conf=args.conf, classes=tid, verbose=False)[0]
        if len(r.boxes):                                   # target lock: best box of that class only
            b = r.boxes[int(r.boxes.conf.argmax())]
            x1, y1, x2, y2 = map(int, b.xyxy[0].tolist())
            cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
            w, hh = max(2, (x2 - x1) // 5), max(2, (y2 - y1) // 5)   # middle 40% of the box
            patch = depth[max(cy - hh, 0):cy + hh, max(cx - w, 0):cx + w].astype(np.float32) * scale
            patch = patch[patch > 0]
            if patch.size:
                hist.append((cx, cy, float(np.median(patch))))
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.circle(img, (cx, cy), 4, (0, 0, 255), -1)
        else:
            hist.clear()

        if len(hist) == hist.maxlen and time.time() - last > 1:
            cx, cy, z = np.median(np.array(hist), axis=0)      # median over time too
            Xc, Yc, Zc = rs.rs2_deproject_pixel_to_point(intr, [float(cx), float(cy)], float(z))
            base, sh = joint_real("base"), joint_real("shoulder")
            x, y, zz = cam_to_arm(Xc, Yc, Zc, base, sh)
            pt = reachable(x, y, zz)
            ok = f"reachable (gripper pitch {pt})" if pt is not None else "OUT OF REACH"
            print(f"{args.target}: x={x:6.0f}  y={y:+6.0f}  z={zz:6.0f} mm   "
                  f"(cam {Zc:.3f} m | base {base:+.1f}, shoulder {sh:.1f} deg)  {ok}")
            last = time.time()

        cv2.imshow("locate", img)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
finally:
    pipe.stop()
    cv2.destroyAllWindows()
