#!/usr/bin/env python3
"""Website demo: the arm flows through a set of IK targets on its own.

Run from the repo root:
  python3 kinematics/demo_poses.py --dry    # check every pose, move nothing
  python3 kinematics/demo_poses.py          # run the demo (~40 s)

Every pose is solved with IK from an (x, y, z) target, then ALL joints move
together (smooth, not one at a time). Each joint stays inside its calibrated
cmd_limits (the wrist's are 25-180: the gripper hits the forearm below 20).
Safety: if any joint lags its command by more than 8 deg (stall), the demo stops.
"""
import math, os, sys, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fk_test import CAL, ARM_JOINTS, fk, cmd_from_real, ROOT
from ik import solve, within_limits

WRIST_CMD = tuple(CAL["wrist"]["cmd_limits"])   # 25-180 since the new servo (Dec 24)
MOVE_S, HOLD_S = 2.0, 1.2     # seconds per move, seconds holding each pose
GRIP_CH, GRIP_OPEN, GRIP_CLOSED = 11, 150, 95   # gripper: positioning only, never squeezes

# (label, x, y, z, preferred pitch, gripper)   mm from the base axis / base plate
POSES = [
    ("home, reaching forward",    150,    0, 200,   0, None),
    ("out to the left",           120,  120, 180,   0, "open"),
    ("far left",                    0,  140, 170,   0, None),
    ("low on the left",           130,  110,  90, -40, "close"),
    ("low reach forward",         180,    0, 100, -30, "open"),
    ("sweep to the right",        130, -110,  90, -40, None),
    ("far right",                   0, -140, 170,   0, "close"),
    ("high on the right",         110, -110, 210,  20, "open"),
    ("front-right, low",          160,  -60, 120, -20, None),
    ("long reach forward",        200,    0, 150, -10, "close"),
    ("front-left diagonal",       140,   80, 140, -20, "open"),
    ("home",                      150,    0, 200,   0, "close"),
]


def solve_safe(x, y, z, pitch):
    """IK solution closest to the preferred pitch that keeps the wrist in WRIST_CMD."""
    for d in sorted(range(-60, 61, 5), key=abs):
        for ang in solve(x, y, z, pitch + d):
            if within_limits(ang) and WRIST_CMD[0] <= cmd_from_real("wrist", ang[3]) <= WRIST_CMD[1]:
                return ang, pitch + d
    return None, None


def plan_all():
    plan = []
    print(f"{'pose':26s} {'pitch':>6}   base  shoulder  elbow  wrist (cmds)")
    for label, x, y, z, p, grip in POSES:
        ang, used = solve_safe(x, y, z, p)
        if ang is None:
            print(f"{label:26s}  SKIPPED (no reachable pose with the wrist in {WRIST_CMD})")
            continue
        cmds = {j: cmd_from_real(j, a) for j, a in zip(ARM_JOINTS, ang)}
        err = math.dist(fk(*ang)[:3], (x, y, z))
        print(f"{label:26s} {used:+5.0f}   " + "  ".join(f"{cmds[j]:6.1f}" for j in ARM_JOINTS)
              + f"   (FK err {err:.2f} mm)")
        plan.append((label, cmds, grip))
    return plan


def run(plan):
    sys.path[:0] = [ROOT, os.path.join(ROOT, "calibration")]
    os.chdir(ROOT)
    from calibrate_ads import JOINTS, PotReader, Arm
    arm = Arm(PotReader())
    ch = {j: JOINTS[j][0] for j in ARM_JOINTS}

    # start where every joint IS (no jumps)
    cur = {j: arm.measured_cmd(ch[j], n=10) for j in ARM_JOINTS}
    for j in ARM_JOINTS:
        rng = arm.kit.servo[ch[j]].actuation_range
        if cur[j] is None or not 0 <= cur[j] <= rng:
            print(f"  {j}: pot reads {cur[j]} (outside 0-{rng}); is the servo power on? clamping")
            cur[j] = min(max(cur[j] if cur[j] is not None else rng / 2, 0), rng)
        arm.kit.servo[ch[j]].angle = cur[j]

    DT = 0.05                                         # 20 updates/s: steps big enough to clear the servo dead band
    steps = max(1, int(MOVE_S / DT))
    for label, target, grip in plan:
        print(f"-> {label}")
        start = dict(cur)
        for k in range(1, steps + 1):
            t0 = time.time()
            s = k / steps
            s = s * s * (3 - 2 * s)                   # ease in / ease out
            for j in ARM_JOINTS:
                cur[j] = start[j] + (target[j] - start[j]) * s
                arm.kit.servo[ch[j]].angle = cur[j]
            # stall check: ONE joint per step (round robin), so there's no big pause in the motion
            j = ARM_JOINTS[k % len(ARM_JOINTS)]
            m = arm.measured_cmd(ch[j], n=1)
            if m is not None and abs(m - cur[j]) > 8 and k > 4:   # skip the first steps (servo lag)
                arm.kit.servo[ch[j]].angle = m
                sys.exit(f"!! {j} stalled (commanded {cur[j]:.0f}, at {m:.0f}). Demo stopped.")
            time.sleep(max(0, DT - (time.time() - t0)))   # keep a steady rhythm
        if grip:
            arm.kit.servo[GRIP_CH].angle = GRIP_OPEN if grip == "open" else GRIP_CLOSED
        time.sleep(HOLD_S)
    print("demo done")


if __name__ == "__main__":
    plan = plan_all()
    secs = len(plan) * (MOVE_S + HOLD_S)
    print(f"\n{len(plan)} poses, about {secs:.0f} s")
    if "--dry" not in sys.argv:
        input("Press Enter to start (start recording first)... ")
        run(plan)
