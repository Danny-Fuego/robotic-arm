"""Pick plan step 9: find the target and pick it up.

Start with the arm still at the look pose, target in view, servo power ON.
    source /mnt/nvme/venv-vision/bin/activate
    python3 vision/grab.py                  # target = mouse
Waits for Enter before anything moves. Then:
  open gripper ~90 mm -> glide to 50 mm above -> straight down to grab height
  -> close until the fingers stop (contact) -> lift 50 mm -> hold.
Enter again: put it back down, open, return to the start pose.
Stops if any joint lags its command by >8 deg (stall).
"""
import math, os, sys, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from locate import Locator, args, reachable, grab_z, steepest                # noqa: E402
from calibrate_ads import PotReader, Arm, JOINTS                      # noqa: E402
from fk_test import CAL, ARM_JOINTS, cmd_from_real                    # noqa: E402
from ik import solve, within_limits                                   # noqa: E402

HOVER_MM, LIFT_MM, OPEN_MM, DT = 50, 50, 115, 0.05   # open wide: ~27 mm slack each side of a 60 mm mouse
G = CAL["gripper"]
W = G["width_from_cmd"]
GRIP_OPEN = W["c0"] + math.asin(OPEN_MM / W["W"]) / W["s_rad_per_deg"]
GRIP_MIN = G["cmd_closed"]                     # never below 85 (fingers jam)
GRIP_CH = JOINTS["gripper"][0]
SQUEEZE_MM = 15                                # close to (object width - this) (set with --squeeze N)
if "--squeeze" in sys.argv:
    SQUEEZE_MM = float(sys.argv[sys.argv.index("--squeeze") + 1])


def cmd_from_width(w):
    w = min(max(w, 0.0), W["W"] - 1)
    return W["c0"] + math.asin(w / W["W"]) / W["s_rad_per_deg"]


def width_from_cmd(c):
    return W["W"] * math.sin((c - W["c0"]) * W["s_rad_per_deg"])


def pose(x, y, z, pitch):
    a = None
    for p_ in [pitch, pitch + 5, pitch - 5, pitch + 10, pitch - 10]:
        a = next((a for a in solve(x, y, z, p_) if within_limits(a)), None)
        if a is not None:
            break
    if a is None:
        sys.exit(f"no IK solution at x={x:.0f} y={y:+.0f} z={z:.0f} pitch {pitch}")
    return {j: cmd_from_real(j, v) for j, v in zip(ARM_JOINTS, a)}


class Stall(Exception):
    pass


LAG_DEG, LAG_CHECKS = 10, 3      # stall = a joint lags >10 deg on 3 checks in a row (~0.6 s)


def glide(arm, ch, cur, target, secs):
    """All joints together, eased. A joint that falls a bit behind while moving is normal
    (servos lag under load); a STALL is one that stays far behind for ~0.6 s."""
    steps = max(1, int(secs / DT))
    start = dict(cur)
    lag = {j: 0 for j in ARM_JOINTS}
    for k in range(1, steps + 1):
        t0 = time.time()
        s = k / steps
        s = s * s * (3 - 2 * s)
        for j in ARM_JOINTS:
            cur[j] = start[j] + (target[j] - start[j]) * s
            arm.kit.servo[ch[j]].angle = cur[j]
        j = ARM_JOINTS[k % len(ARM_JOINTS)]
        m = arm.measured_cmd(ch[j], n=2)
        lag[j] = lag[j] + 1 if (m is not None and abs(m - cur[j]) > LAG_DEG) else 0
        if lag[j] >= LAG_CHECKS:
            msg = f"{j} stalled (commanded {cur[j]:.0f}, at {m:.0f})"
            arm.kit.servo[ch[j]].angle = m
            cur[j] = m
            raise Stall(msg)
        time.sleep(max(0, DT - (time.time() - t0)))
    time.sleep(0.3)                      # let the joints catch up before the next move


def path(arm, ch, cur, x, y, z0, z1, pitch0, secs, pitch1=None, n=6):
    """Fingertips in a straight vertical line from z0 to z1, blending the gripper pitch from
    pitch0 to pitch1 on the way (n waypoints)."""
    pitch1 = pitch0 if pitch1 is None else pitch1
    for i in range(1, n + 1):
        f = i / n
        glide(arm, ch, cur, pose(x, y, z0 + (z1 - z0) * f, round(pitch0 + (pitch1 - pitch0) * f)), secs / n)


def close_gripper(arm, obj_mm):
    """Close toward (object width - SQUEEZE_MM): the servo keeps pushing toward that, which is
    the grip force. Reports where the fingers actually stopped (the contact width)."""
    target = max(cmd_from_width(obj_mm - SQUEEZE_MM), GRIP_MIN)
    cmd = arm.measured_cmd(GRIP_CH, n=5)
    while cmd > target:
        cmd = max(cmd - 1, target)
        arm.kit.servo[GRIP_CH].angle = cmd
        time.sleep(0.04)
    time.sleep(0.5)                                    # let it press in
    m = arm.measured_cmd(GRIP_CH, n=10)
    w = width_from_cmd(m)
    print(f"  object ~{obj_mm:.0f} mm, told to close to {width_from_cmd(target):.0f} mm, "
          f"fingers stopped at {w:.0f} mm (cmd {m:.0f})")
    if m - target < 3:
        print("  fingers closed all the way: nothing (or very little) between them")
        return False
    return True


loc = Locator()
NAME = loc.target
print(f"looking for a {NAME} (keep the arm still)...")
p = loc.locate()
loc.close()
if p is None:
    sys.exit(f"No {NAME} found. Is it in view?")
x, y, z = p
AIM_X = float(sys.argv[sys.argv.index("--aim-x") + 1]) if "--aim-x" in sys.argv else 10.0
if AIM_X:                                       # push the aim further out along the reach line
    rr = math.hypot(x, y)
    x, y = x * (rr + AIM_X) / rr, y * (rr + AIM_X) / rr
pitch = reachable(x, y, z)
if pitch is None:
    sys.exit(f"{NAME} at x={x:.0f} y={y:+.0f} z={z:.0f} mm: can't get down to grab it (too far).")
top = z + HOVER_MM
DEEPER = float(sys.argv[sys.argv.index("--deeper") + 1]) if "--deeper" in sys.argv else 0.0
GRAB_Z_MM = grab_z(z) - DEEPER                 # mid-height of this object (minus --deeper mm)
P_HOVER = steepest(x, y, top)                  # hover high can't tilt as steeply ...
P_GRAB = steepest(x, y, GRAB_Z_MM)             # ... as the grab can, so blend on the way down
if P_GRAB is None:
    sys.exit(f"can't reach {DEEPER:.0f} mm deeper here; use a smaller --deeper")
P_LIFT = round(P_GRAB + (P_HOVER - P_GRAB) * LIFT_MM / max(1, top - GRAB_Z_MM))
print(f"\n{NAME} at x={x:.0f}  y={y:+.0f}  z={z:.0f} mm  (top seen by the camera)")
print(f"plan: hover at z={top:.0f}, down to z={GRAB_Z_MM:.0f}, close, lift to z={GRAB_Z_MM + LIFT_MM:.0f}; "
      f"gripper pitch {P_HOVER} at hover -> {P_GRAB} at the grab")
for label, zz, pp in [("hover", top, P_HOVER), ("grab", GRAB_Z_MM, P_GRAB)]:
    t = pose(x, y, zz, pp)
    print(f"  {label:5s} " + "   ".join(f"{j} {t[j]:.1f}" for j in ARM_JOINTS))
input("\nPress Enter to move (Ctrl+C to cancel)... ")

arm = Arm(PotReader())
ch = {j: JOINTS[j][0] for j in ARM_JOINTS}
cur = {j: arm.measured_cmd(ch[j], n=10) for j in ARM_JOINTS}
for j in ARM_JOINTS:
    rng = arm.kit.servo[ch[j]].actuation_range
    if cur[j] is None or not -10 <= cur[j] <= rng + 10:
        sys.exit(f"{j} pot reads {cur[j]}: is the servo power on?")
    cur[j] = min(max(cur[j], 0), rng)
    arm.kit.servo[ch[j]].angle = cur[j]
home = dict(cur)
STEP = "--step" in sys.argv

try:
    print("opening gripper"); arm.move(GRIP_CH, GRIP_OPEN)
    print("to hover");        glide(arm, ch, cur, pose(x, y, top, P_HOVER), 3.0)
    if STEP: input("  [step] at hover: is the gripper centred over the object? Enter to go down... ")
    print("down");            path(arm, ch, cur, x, y, top, GRAB_Z_MM, P_HOVER, 4.0, P_GRAB)
    if STEP: input("  [step] at grab height: are the fingers either side of the object? Enter to close... ")
    print("closing")
    got = close_gripper(arm, 2 * loc.radius_mm)
    print("lift");            path(arm, ch, cur, x, y, GRAB_Z_MM, GRAB_Z_MM + LIFT_MM, P_GRAB, 2.0, P_LIFT)
    print("GOT IT!" if got else "lifted, but the gripper closed on nothing")
    import select                                       # don't hold a hard squeeze forever
    print("Holding for up to 10 s (press Enter to put it down sooner)...")
    select.select([sys.stdin], [], [], 10)
    path(arm, ch, cur, x, y, GRAB_Z_MM + LIFT_MM, GRAB_Z_MM, P_LIFT, 2.0, P_GRAB)
    arm.move(GRIP_CH, GRIP_OPEN)                        # release (also ends the squeeze)
    path(arm, ch, cur, x, y, GRAB_Z_MM, top, P_GRAB, 2.0, P_HOVER)
    glide(arm, ch, cur, home, 3.0)
    print("back at the start pose")
except Stall as e:
    print(f"!! {e}. Releasing and going back to the start pose slowly...")
    arm.move(GRIP_CH, GRIP_OPEN)
    try:
        glide(arm, ch, cur, home, 5.0)
        print("back at the start pose")
    except Stall as e2:
        print(f"!! {e2} on the way back too: holding here. Move it by hand or run kinematics/look.py")
