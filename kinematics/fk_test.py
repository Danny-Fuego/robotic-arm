#!/usr/bin/env python3
"""Forward-kinematics test for the miniArm: base, shoulder, elbow, wrist.

Run from the repo root (the folder that has calibration/):
  python3 kinematics/fk_test.py <base> <shoulder> <elbow> <wrist>          # move + predict
  python3 kinematics/fk_test.py <base> <shoulder> <elbow> <wrist> --dry    # predict only, no hardware
  (3 numbers = shoulder elbow wrist, base stays forward at 0)

Real angles (same conventions as calibration/joint_calibration.json):
  base      yaw from forward, + = left (counter-clockwise seen from above)
  shoulder  upper arm from horizontal, 90 = straight up
  elbow     bend relative to the upper arm, 0 = in line, + = bent back
  wrist     bend relative to the forearm,   0 = in line, + = bent back

Frame (mm): origin directly under the base axis, at the level of the arm's base plate
  (NOT the tabletop: the plate sits on ~10 mm standoffs, so the tabletop is z = -10).
  x = forward, y = left, z = up.  Point = fingertip centerline (middle of the gripper's
  thickness, between its two layers).

Every number comes from joint_calibration.json, so recalibrating a joint
never means editing this file again.

Planar model verified Dec 7 2026 (base forward):
  90   0   0  -> r 0,   z 345  (matched)
  90 -90   0  -> r 171, z 174  (matched)
  45   0 -45  -> r 194, z 202  (measured z 198, ~4 mm sag/backlash)
"""
import json, math, os, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CAL = json.load(open(os.path.join(ROOT, "calibration", "joint_calibration.json")))
LINKS = CAL["links_mm"]
h, L1, L2, L3 = LINKS["h"], LINKS["L1"], LINKS["L2"], LINKS["L3"]
G = LINKS.get("G", 0)   # gripper middle sits G mm to the side of the wrist pivot line
ARM_JOINTS = ("base", "shoulder", "elbow", "wrist")


def cmd_from_real(joint, deg):
    """Real angle -> servo command, by inverting real = offset + scale * cmd."""
    f = CAL[joint]["real_from_cmd"]
    return (deg - f["offset"]) / f["scale"]


def real_from_cmd(joint, cmd):
    f = CAL[joint]["real_from_cmd"]
    return f["offset"] + f["scale"] * cmd


def fk(base, shoulder, elbow, wrist):
    """Real joint angles (deg) -> fingertip (x, y, z) in mm, plus r (reach from the axis)."""
    a1 = math.radians(shoulder)
    a2 = math.radians(shoulder + elbow)
    a3 = math.radians(shoulder + elbow + wrist)
    # along the gripper by L3, then sideways by G (perpendicular, in the arm's plane)
    r = L1 * math.cos(a1) + L2 * math.cos(a2) + L3 * math.cos(a3) - G * math.sin(a3)
    z = h + L1 * math.sin(a1) + L2 * math.sin(a2) + L3 * math.sin(a3) + G * math.cos(a3)
    yaw = math.radians(base)
    return r * math.cos(yaw), r * math.sin(yaw), z, r


def plan(angles):
    """Convert real angles to commands and refuse anything outside the joint's limits."""
    cmds = {}
    for j, deg in zip(ARM_JOINTS, angles):
        c = cmd_from_real(j, deg)
        lo, hi = CAL[j]["cmd_limits"]
        flag = "" if lo <= c <= hi else f"   <-- OUTSIDE limits {lo}-{hi}"
        print(f"  {j:8s} real {deg:+7.1f} deg -> cmd {c:6.1f}{flag}")
        if flag:
            sys.exit(f"\n{j} can't reach {deg} deg. Nothing moved.")
        cmds[j] = c
    return cmds


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    dry = "--dry" in sys.argv
    nums = list(map(float, args))
    if len(nums) == 3:
        nums = [0.0] + nums
    if len(nums) != 4:
        sys.exit(__doc__)

    cmds = plan(nums)
    x, y, z, r = fk(*nums)

    if not dry:
        # reuse the stall-safe, no-jump Arm from calibrate_ads.py
        sys.path[:0] = [ROOT, os.path.join(ROOT, "calibration")]
        os.chdir(ROOT)
        from calibrate_ads import JOINTS, PotReader, Arm, StallError
        arm = Arm(PotReader())
        try:
            for j in ARM_JOINTS:                  # base first, then out along the arm
                arm.move(JOINTS[j][0], cmds[j])
        except StallError as e:
            sys.exit(f"\n{e}")
        print("\n  pot check (where each joint really ended up):")
        for j in ARM_JOINTS:
            m = arm.measured_cmd(JOINTS[j][0], n=10)
            print(f"  {j:8s} cmd {cmds[j]:6.1f}  pot says {m:6.1f}  "
                  f"(real {real_from_cmd(j, m):+6.1f} deg)")

    print(f"\nPREDICTED tip: x = {x:6.1f}  y = {y:6.1f}  z = {z:6.1f} mm   (reach r = {r:.1f})")
