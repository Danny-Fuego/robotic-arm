"""Forward-kinematics test for the miniArm (shoulder, elbow, wrist).

Usage:  python3 fk_test.py <shoulder_deg> <elbow_bend_deg> <wrist_bend_deg>
Moves the arm to those real angles (via the calibration fits) and prints the
predicted fingertip position. Measure with a ruler to check the model.

Frame: z = height above the table, r = horizontal distance from the shoulder
pivot, both to the fingertip centerline (middle of the gripper's thickness).

Verified Dec 7 2026:
  90   0   0  -> r 0,   z 345  (matched)
  90 -90   0  -> r 171, z 174  (matched)
  45   0 -45  -> r 194, z 202  (measured z 198, ~4 mm sag/backlash)
"""
import math, time, sys
import board, busio
from adafruit_servokit import ServoKit

kit = ServoKit(channels=16, i2c=busio.I2C(board.SCL, board.SDA))
for ch in (12, 13, 14):
    kit.servo[ch].set_pulse_width_range(500, 2500)   # Hiwonder servos use 500-2500 us
    kit.servo[ch].actuation_range = 180

CH = {"shoulder": 14, "elbow": 13, "wrist": 12}

# Link lengths in mm, center to center (see calibration/joint_calibration.json)
h, L1, L2, L3 = 115, 59, 63.5, 107.5   # h = table top -> shoulder horn center

# real angle -> servo command (inverted from the calibration fits)
def cmd_from_real(joint, deg):
    if joint == "shoulder": return (120.26 - deg) / 0.9536
    if joint == "elbow":    return (21.76 - deg) / 0.9286
    if joint == "wrist":    return (deg + 147.94) / 0.9908

LIMITS = {"shoulder": (0, 160), "elbow": (0, 170), "wrist": (25, 180)}

def fk(t1, t2, t3):
    """Real joint angles (deg) -> fingertip (r, z) in mm."""
    a1, a2, a3 = map(math.radians, (t1, t1 + t2, t1 + t2 + t3))
    r = L1*math.cos(a1) + L2*math.cos(a2) + L3*math.cos(a3)
    z = h + L1*math.sin(a1) + L2*math.sin(a2) + L3*math.sin(a3)
    return r, z

def move_slow(joint, target, step=2, dt=0.03):
    lo, hi = LIMITS[joint]
    target = max(lo, min(hi, target))
    s = kit.servo[CH[joint]]
    cur = s.angle if s.angle is not None else target
    while abs(target - cur) > step:
        cur += step if target > cur else -step
        s.angle = cur; time.sleep(dt)
    s.angle = target

if __name__ == "__main__":
    t1, t2, t3 = map(float, sys.argv[1:4])
    for j, t in (("shoulder", t1), ("elbow", t2), ("wrist", t3)):
        c = cmd_from_real(j, t)
        print(f"{j}: real {t:+.1f} deg -> cmd {c:.1f}")
        move_slow(j, c)
    r, z = fk(t1, t2, t3)
    print(f"\nPREDICTED tip: r = {r:.1f} mm, z = {z:.1f} mm")
