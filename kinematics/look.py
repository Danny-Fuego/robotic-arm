"""Save / return to the LOOK pose (camera looking down at the table).

    python3 kinematics/look.py save   # save where the arm is right now as the look pose
    python3 kinematics/look.py        # glide back to the saved look pose (slow, stall-protected)
Run `save` once after jogging the arm to a good look pose (target fully in frame).
"""
import json, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, "calibration"), os.path.join(ROOT, "kinematics")]
os.chdir(ROOT)
from calibrate_ads import PotReader, Arm, JOINTS                      # noqa: E402
from fk_test import ARM_JOINTS                                        # noqa: E402

CAL_FILE = "calibration/joint_calibration.json"
arm = Arm(PotReader())
ch = {j: JOINTS[j][0] for j in ARM_JOINTS}
cur = {}
for j in ARM_JOINTS:
    m = arm.measured_cmd(ch[j], n=10)
    rng = arm.kit.servo[ch[j]].actuation_range
    if m is None or not -10 <= m <= rng + 10:
        sys.exit(f"{j} pot reads {m}: is the servo power on?")
    cur[j] = min(max(m, 0), rng)

cal = json.load(open(CAL_FILE))
if sys.argv[1:] == ["save"]:
    cal["look_pose"] = {j: round(cur[j], 1) for j in ARM_JOINTS}
    json.dump(cal, open(CAL_FILE, "w"), indent=2)
    print("saved look pose:", cal["look_pose"])
    sys.exit()

target = cal.get("look_pose")
if not target:
    sys.exit("no look pose saved yet: jog the arm there, then run `python3 kinematics/look.py save`")
for j in ARM_JOINTS:
    arm.kit.servo[ch[j]].angle = cur[j]          # hold where it is first: no jump
steps = 80                                        # ~4 s
for k in range(1, steps + 1):
    s = k / steps
    s = s * s * (3 - 2 * s)
    for j in ARM_JOINTS:
        arm.kit.servo[ch[j]].angle = cur[j] + (target[j] - cur[j]) * s
    time.sleep(0.05)
print("at the look pose:", target)
