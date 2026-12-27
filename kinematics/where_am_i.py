"""Where does the arm THINK its fingertips are?  (reach bug hunt, Dec 27)

Reads the 4 arm pots (actual angles, not commands) and runs FK on them.
Nothing moves. Run it while the arm is holding a pose (e.g. paused at the hover):
    python3 kinematics/where_am_i.py
    python3 kinematics/where_am_i.py 139.4 95.5 85.7 126.7   # also compare with these commands

Then measure the real fingertip position with a ruler (same frame as locate.py:
x forward from the base axis, y left, z above the base plate; tabletop ~ -10).
  commanded vs measured differ  -> joints didn't get there (sag / stall)
  measured FK vs ruler differ    -> the model is off (link lengths / calibration)
"""
import os, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, "calibration"), os.path.join(ROOT, "kinematics")]
os.chdir(ROOT)
from calibrate_ads import PotReader, Arm, JOINTS               # noqa: E402
from fk_test import ARM_JOINTS, fk, real_from_cmd               # noqa: E402

arm = Arm(PotReader())
meas = {j: arm.measured_cmd(JOINTS[j][0], n=20) for j in ARM_JOINTS}
want = dict(zip(ARM_JOINTS, map(float, sys.argv[1:5]))) if len(sys.argv) >= 5 else None

print(f"{'joint':9s} {'measured cmd':>12s} {'real deg':>9s}" + (f" {'commanded':>10s} {'diff':>6s}" if want else ""))
for j in ARM_JOINTS:
    line = f"{j:9s} {meas[j]:12.1f} {real_from_cmd(j, meas[j]):9.1f}"
    if want:
        line += f" {want[j]:10.1f} {meas[j] - want[j]:+6.1f}"
    print(line)

x, y, z, r = fk(*[real_from_cmd(j, meas[j]) for j in ARM_JOINTS])
print(f"\nFK from the pots : x={x:.0f}  y={y:+.0f}  z={z:.0f} mm   (reach {r:.0f})")
if want:
    x2, y2, z2, r2 = fk(*[real_from_cmd(j, want[j]) for j in ARM_JOINTS])
    print(f"FK from commands : x={x2:.0f}  y={y2:+.0f}  z={z2:.0f} mm   (reach {r2:.0f})")
print("Now measure the real fingertip (middle of the gripper's thickness) with a ruler.")
