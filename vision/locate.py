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
p.add_argument("--depth-res", default="424x240",
               help="depth resolution; lower = sees closer (424x240 min ~0.11 m, 640x480 ~0.17 m)")
p.add_argument("--color", default=None, choices=["green", "blue", "pink", "pinkgreen", "yellow", "orange"],
               help="find the object by COLOUR instead of YOLO (e.g. the tennis ball)")
p.add_argument("--laser", type=float, default=60,
               help="IR projector power (camera default 150, max 360). Lower it if close objects read garbage")
args, _ = p.parse_known_args()

CAM = CAL["camera"]
FWD, UP, SIDE = CAM["origin_forward_mm"], CAM["up_mm"], CAM["origin_sideways_mm"]
PITCH = math.radians(CAM.get("pitch_vs_upper_arm_deg", 0.0))

# --- joint angles from the pots (actual, not commanded) ---
pots, fits = PotReader(), load_fits()


def joint_real(j):
    off, sc = fits[j]
    v, _ = pots.read(JOINTS[j][1], n=10)
    cmd = (v - off) / sc
    lim = 270 if j == "base" else 180
    if not -10 <= cmd <= lim + 10:          # pots read garbage when the servo supply is off
        sys.exit(f"!! {j} pot reads {v:.2f} V (cmd {cmd:.0f}): is the SERVO power supply on?")
    return real_from_cmd(j, cmd)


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


TABLE_Z_MM = -10    # tabletop is ~10 mm below the base plate


def grab_z(top_z):
    """Fingertips go to the object's mid-height (halfway between the table and the top seen).
    (Dec 27: going lower than this forced a shallower gripper angle, so the fingers ended up
    in front of the ball. Reverted.)"""
    return max(5.0, (top_z + TABLE_Z_MM) / 2)


def steepest(x, y, z):
    """Steepest gripper pitch (deg, -90 = straight down) that reaches (x, y, z); None if none."""
    for pitch in range(-90, 1, 5):
        if any(within_limits(a) for a in solve(x, y, z, pitch)):
            return pitch
    return None


def reachable(x, y, z):
    """Gripper pitch for the GRAB (steepest that reaches the object's mid-height), provided the
    hover 50 mm above the top is reachable too (at its own pitch). None if either isn't.
    The hover and the grab may use different pitches; the descent blends between them."""
    if steepest(x, y, z + 50) is None:
        return None
    return steepest(x, y, grab_z(z))


# --- camera + model (same setup as live_detect.py) ---
class Locator:
    HSV = {"green": [((35, 60, 50), (85, 255, 255))],                 # OpenCV hue 0-180
           "blue": [((90, 50, 60), (130, 255, 255))],
           "pink": [((140, 60, 70), (180, 255, 255)), ((0, 60, 70), (8, 255, 255))],
           "yellow": [((20, 90, 90), (35, 255, 255))],
           "pinkgreen": [((35, 80, 50), (85, 255, 255)), ((140, 60, 70), (180, 255, 255)),
                         ((0, 60, 70), (8, 255, 255))],
           "orange": [((8, 120, 90), (20, 255, 255))]}

    def __init__(self, target=args.target):
        self.target = target
        if args.color:
            self.target = f"{args.color} object"
        else:
            self.model = YOLO(args.model)
            self.tid = [k for k, v in self.model.names.items() if v == target]
            if not self.tid:
                sys.exit(f"'{target}' is not a YOLO class")
        self.pipe, cfg = rs.pipeline(), rs.config()
        cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        dw, dh = map(int, args.depth_res.split("x"))
        cfg.enable_stream(rs.stream.depth, dw, dh, rs.format.z16, 30)   # aligned to colour below
        prof = self.pipe.start(cfg)
        self.depth_sensor = prof.get_device().first_depth_sensor()
        self.scale = self.depth_sensor.get_depth_scale()
        self.laser_default = None
        if args.laser is not None and self.depth_sensor.supports(rs.option.laser_power):
            self.laser_default = self.depth_sensor.get_option(rs.option.laser_power)
            self.depth_sensor.set_option(rs.option.laser_power, args.laser)
            print(f"laser power {self.laser_default:.0f} -> {args.laser:.0f}")
        self.align = rs.align(rs.stream.color)
        self.intr = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        for _ in range(15):
            self.pipe.wait_for_frames()

    def detect(self):
        """One frame -> (image, (cx, cy, z) of the best target box or None)."""
        fr = self.align.process(self.pipe.wait_for_frames())
        c, d = fr.get_color_frame(), fr.get_depth_frame()
        if not c or not d:
            return None, None
        img, depth = np.asanyarray(c.get_data()), np.asanyarray(d.get_data())
        if args.color:                                        # colour mode: biggest blob of that colour
            hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
            mask = sum(cv2.inRange(hsv, lo, hi) for lo, hi in self.HSV[args.color])
            mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cnts = [c_ for c_ in cnts if cv2.contourArea(c_) > 400]
            if not cnts:
                return img, None
            bx, by, bw, bh = cv2.boundingRect(max(cnts, key=cv2.contourArea))
            x1, y1, x2, y2, conf = bx, by, bx + bw, by + bh, 1.0
        else:
            r = self.model.predict(img, device=0, conf=args.conf, classes=self.tid, verbose=False)[0]
            if not len(r.boxes):                              # target lock: best box of that class only
                return img, None
            b = r.boxes[int(r.boxes.conf.argmax())]
            x1, y1, x2, y2 = map(int, b.xyxy[0].tolist())
            conf = float(b.conf)
        cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
        w, hh = max(2, (x2 - x1) // 5), max(2, (y2 - y1) // 5)   # middle 40% of the box
        patch = depth[max(cy - hh, 0):cy + hh, max(cx - w, 0):cx + w].astype(np.float32) * self.scale
        patch = patch[patch > 0]
        z = float(np.median(patch)) if patch.size else None
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.circle(img, (cx, cy), 4, (0, 0, 255), -1)
        cv2.putText(img, f"{self.target} {conf:.2f}  " + (f"{z:.3f} m" if z else "no depth"),
                    (x1, max(y1 - 8, 15)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
        return img, ((cx, cy, z, x2 - x1) if z else None)

    def to_arm(self, samples):
        """Median of (cx, cy, z, box_w) samples -> arm-frame position of the TOP of the object (mm).

        The depth camera measures the near SURFACE. The object's centre is one radius further
        along the camera's line of sight (radius = half the box width, from the pixel width and
        the distance). We move the point back by that radius, then report the top = centre +
        radius in z, so the grab goes to the middle of the object, not its front face."""
        cx, cy, z, wpx = np.median(np.array(samples), axis=0)
        Xc, Yc, Zc = rs.rs2_deproject_pixel_to_point(self.intr, [float(cx), float(cy)], float(z))
        r = 0.5 * float(wpx) * float(z) / self.intr.fx                 # radius, metres
        k = (math.sqrt(Xc * Xc + Yc * Yc + Zc * Zc) + r) / math.sqrt(Xc * Xc + Yc * Yc + Zc * Zc)
        base, sh = joint_real("base"), joint_real("shoulder")
        cxm, cym, czm = cam_to_arm(Xc * k, Yc * k, Zc * k, base, sh)  # centre of the object
        self.radius_mm = 1000 * r
        return np.array([cxm, cym, czm + 1000 * r]), Zc, base, sh

    def locate(self, n=15, timeout=10):
        """Arm must be still. Median position over n frames with the target in view, or None."""
        samples, t0 = [], time.time()
        while len(samples) < n and time.time() - t0 < timeout:
            _, s = self.detect()
            if s:
                samples.append(s)
        return self.to_arm(samples)[0] if len(samples) == n else None

    def close(self):
        if self.laser_default is not None:      # shared with F1Tenth: leave the camera as we found it
            self.depth_sensor.set_option(rs.option.laser_power, self.laser_default)
        self.pipe.stop()


if __name__ == "__main__":
    loc = Locator()
    hist = deque(maxlen=args.frames)      # (cx, cy, z) of the locked target, last N frames
    last, info = 0.0, ""
    try:
        while True:
            img, s = loc.detect()
            if img is None:
                continue
            if s:
                hist.append(s)
            else:
                hist.clear()
            if len(hist) == hist.maxlen and time.time() - last > 1:     # median over time too
                (x, y, zz), Zc, base, sh = loc.to_arm(hist)
                pt = reachable(x, y, zz)
                ok = f"reachable (gripper pitch {pt})" if pt is not None else "OUT OF REACH"
                print(f"{args.target}: x={x:6.0f}  y={y:+6.0f}  top z={zz:6.0f} mm  r={loc.radius_mm:.0f}  "
                      f"(cam {Zc:.3f} m | base {base:+.1f}, shoulder {sh:.1f} deg)  {ok}")
                info = f"arm frame: x={x:.0f} y={y:+.0f} z={zz:.0f} mm  {ok}"
                last = time.time()
            if not s:
                info = ""
            cv2.putText(img, info, (10, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
            cv2.imshow("locate", img)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        loc.close()
        cv2.destroyAllWindows()
