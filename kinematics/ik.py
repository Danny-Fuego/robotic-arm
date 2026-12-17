#!/usr/bin/env python3
"""Inverse kinematics for the miniArm: fingertip target (x, y, z) -> joint angles.

Run from the repo root:
  python3 kinematics/ik.py <x> <y> <z>                 # solve, check with FK, move
  python3 kinematics/ik.py <x> <y> <z> --pitch -90     # force the gripper angle
  python3 kinematics/ik.py <x> <y> <z> --dry           # solve and check only, no hardware
  python3 kinematics/ik.py <x> <y> <z> --open          # skip the closed-loop correction (shoulder)

Frame (same as fk_test.py, mm): origin under the base axis, at the level of the arm's
  base plate (the plate sits on ~10 mm standoffs, so the TABLETOP is at z = -10).
  x = forward, y = left, z = up.  Target = fingertip centerline (middle of the gripper's
  thickness, between its two layers).

pitch = gripper angle from horizontal, in the arm's plane:
  0 = pointing straight out, -90 = pointing straight down, +90 = straight up.
  Default "auto": tries pointing down first (-90, best for picking things off the
  table), then tilts up 5 deg at a time until a reachable pose is found.

How it solves (closed form, no iteration):
  1. base   : yaw = atan2(y, x), reach r = sqrt(x^2 + y^2)  -> 3D becomes the 2D (r, z) plane
  2. wrist  : step back L3 along the pitch and G sideways from the fingertip -> wrist pivot (rw, zw)
  3. elbow  : law of cosines on the triangle shoulder-elbow-wrist (two answers: elbow up/down)
  4. shoulder: angle to the wrist point minus the triangle's inner angle
  5. wrist  : whatever is left so the gripper ends at the pitch: wrist = pitch - shoulder - elbow
"""
import math, os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fk_test import CAL, ARM_JOINTS, fk, cmd_from_real, real_from_cmd, plan, h, L1, L2, L3, G, ROOT


def solve(x, y, z, pitch):
    """All joint-angle solutions (deg) for one pitch. Each is (base, shoulder, elbow, wrist)."""
    # 1. base
    base = math.degrees(math.atan2(y, x))
    r = math.hypot(x, y)
    # 2. wrist pivot, in the arm plane, relative to the shoulder pivot
    p = math.radians(pitch)
    rw = r - L3 * math.cos(p) + G * math.sin(p)          # undo the sideways offset G too
    zw = (z - h) - L3 * math.sin(p) - G * math.cos(p)
    # 3. elbow, law of cosines
    D = (rw**2 + zw**2 - L1**2 - L2**2) / (2 * L1 * L2)
    if abs(D) > 1.01:
        return []                               # wrist point out of reach (too far or too close)
    D = max(-1.0, min(1.0, D))                  # within ~0.3 mm of full stretch: treat as straight
    sols = []
    for sign in (-1, +1):                       # -1 = elbow folded forward ("elbow up"), tried first
        t2 = sign * math.acos(D)
        # 4. shoulder
        t1 = math.atan2(zw, rw) - math.atan2(L2 * math.sin(t2), L1 + L2 * math.cos(t2))
        t1, t2 = math.degrees(t1), math.degrees(t2)
        # 5. wrist
        t3 = pitch - t1 - t2
        sols.append((base, t1, t2, t3))
    return sols


def within_limits(angles):
    for j, deg in zip(ARM_JOINTS, angles):
        lo, hi = CAL[j]["cmd_limits"]
        if not lo <= cmd_from_real(j, deg) <= hi:
            return False
    return True


def ik(x, y, z, pitch="auto"):
    """Best reachable solution: (angles, pitch), or (None, None) if the arm can't get there."""
    pitches = [pitch] if pitch != "auto" else range(-90, 91, 5)
    for pt in pitches:
        for angles in solve(x, y, z, pt):
            if within_limits(angles):
                return angles, pt
    return None, None


# Closed loop only where it earns its keep. compare tests (Dec 16): shoulder 2.0 -> 0.55 deg (backlash);
# base, elbow, wrist already within ~0.5 deg open loop, and the wrist's noisy pot made its loop shake.
CLOSED_JOINTS = {"shoulder"}


def move(cmds, closed=True):
    """Stall-safe, no-jump moves. closed=True: each joint finishes with the pot-feedback
    loop from control/closed_loop.py on the joints in CLOSED_JOINTS (takes out the shoulder's
    gear backlash); the rest move open loop."""
    sys.path[:0] = [ROOT, os.path.join(ROOT, "calibration"), os.path.join(ROOT, "control")]
    os.chdir(ROOT)
    from calibrate_ads import JOINTS, PotReader, Arm, StallError
    arm = Arm(PotReader())
    try:
        for j in ARM_JOINTS:
            ch = JOINTS[j][0]
            if closed and j in CLOSED_JOINTS:
                from closed_loop import closed_loop_move
                r = closed_loop_move(arm, j, cmds[j], verbose=False)
                if not r["ok"]:
                    print(f"  ({j}: closed loop timed out, error {r['final_err']:+.2f} deg)")
            else:
                arm.move(ch, cmds[j])
    except StallError as e:
        sys.exit(f"\n{e}")
    print("\n  pot check (where each joint really ended up):")
    for j in ARM_JOINTS:
        m = arm.measured_cmd(JOINTS[j][0], n=10)
        print(f"  {j:8s} cmd {cmds[j]:6.1f}  pot says {m:6.1f}  (real {real_from_cmd(j, m):+6.1f} deg)")


if __name__ == "__main__":
    argv = sys.argv[1:]
    dry = "--dry" in argv
    pitch = "auto"
    if "--pitch" in argv:
        i = argv.index("--pitch")
        pitch = float(argv[i + 1])
        del argv[i:i + 2]
    nums = [float(a) for a in argv if not a.startswith("--")]
    if len(nums) != 3:
        sys.exit(__doc__)
    x, y, z = nums

    angles, used = ik(x, y, z, pitch)
    if angles is None:
        sys.exit(f"Can't reach ({x}, {y}, {z})" + ("" if pitch == "auto" else f" with pitch {pitch}") +
                 ": out of reach or outside joint limits. Nothing moved.")

    print(f"target  x {x:.1f}  y {y:.1f}  z {z:.1f} mm   gripper pitch {used:+.0f} deg\n")
    cmds = plan(angles)
    fx, fy, fz, _ = fk(*angles)
    err = math.dist((x, y, z), (fx, fy, fz))
    print(f"\nFK check: x {fx:.1f}  y {fy:.1f}  z {fz:.1f}   (error {err:.2f} mm)")

    if not dry:
        move(cmds, closed="--open" not in sys.argv)
