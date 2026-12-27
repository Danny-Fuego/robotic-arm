"""Pick plan step 8: find the target, then hover the gripper 50 mm above it.

Start with the arm still at the look pose, target in view, servo power ON.
    source /mnt/nvme/venv-vision/bin/activate
    python3 vision/hover.py                 # target = mouse
It locates the target (arm still), prints the plan, and waits for Enter before
anything moves. Then: open the gripper ~90 mm, glide all 4 joints to the hover
pose together, hold. Enter again glides back to where it started.
Stops if any joint lags its command by >8 deg (stall).
"""
import math, os, sys, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from locate import Locator, args, reachable, ROOT                      # noqa: E402
from calibrate_ads import PotReader, Arm, JOINTS                      # noqa: E402
from fk_test import CAL, ARM_JOINTS, cmd_from_real, fk                # noqa: E402
from ik import solve, within_limits                                   # noqa: E402

HOVER_MM, OPEN_MM, MOVE_S, DT = 50, 90, 3.0, 0.05
G = CAL["gripper"]["width_from_cmd"]
GRIP_OPEN_CMD = G["c0"] + math.asin(OPEN_MM / G["W"]) / G["s_rad_per_deg"]


def glide(arm, ch, cur, target):
    """All joints together, eased, one stall check per step (round robin)."""
    steps = max(1, int(MOVE_S / DT))
    start = dict(cur)
    for k in range(1, steps + 1):
        t0 = time.time()
        s = k / steps
        s = s * s * (3 - 2 * s)
        for j in ARM_JOINTS:
            cur[j] = start[j] + (target[j] - start[j]) * s
            arm.kit.servo[ch[j]].angle = cur[j]
        j = ARM_JOINTS[k % len(ARM_JOINTS)]
        m = arm.measured_cmd(ch[j], n=1)
        if m is not None and abs(m - cur[j]) > 8 and k > 4:
            arm.kit.servo[ch[j]].angle = m
            sys.exit(f"!! {j} stalled (commanded {cur[j]:.0f}, at {m:.0f}). Stopped.")
        time.sleep(max(0, DT - (time.time() - t0)))


loc = Locator()
print(f"looking for a {args.target} (keep the arm still)...")
pos = loc.locate()
loc.close()
if pos is None:
    sys.exit(f"No {args.target} found. Is it in view?")
x, y, z = pos
pitch = reachable(x, y, z)
if pitch is None:
    sys.exit(f"{args.target} at x={x:.0f} y={y:+.0f} z={z:.0f} mm is out of reach.")
ang = next(a for a in solve(x, y, z + HOVER_MM, pitch) if within_limits(a))
target = {j: cmd_from_real(j, a) for j, a in zip(ARM_JOINTS, ang)}
tip = fk(*ang)[:3]

print(f"\n{args.target} at x={x:.0f}  y={y:+.0f}  z={z:.0f} mm")
print(f"hover: fingertips at x={tip[0]:.0f} y={tip[1]:+.0f} z={tip[2]:.0f} mm, gripper pitch {pitch} deg")
print("  " + "   ".join(f"{j} {target[j]:.1f}" for j in ARM_JOINTS) + f"   gripper open {GRIP_OPEN_CMD:.0f}")
input("\nPress Enter to move (Ctrl+C to cancel)... ")

arm = Arm(PotReader())
ch = {j: JOINTS[j][0] for j in ARM_JOINTS}
cur = {j: arm.measured_cmd(ch[j], n=10) for j in ARM_JOINTS}
for j in ARM_JOINTS:
    rng = arm.kit.servo[ch[j]].actuation_range
    if cur[j] is None or not -10 <= cur[j] <= rng + 10:
        sys.exit(f"{j} pot reads {cur[j]}: is the servo power on?")
    cur[j] = min(max(cur[j], 0), rng)            # a joint parked at its end can read a hair past it
    arm.kit.servo[ch[j]].angle = cur[j]          # hold where it is: no jump
home = dict(cur)

arm.move(JOINTS["gripper"][0], GRIP_OPEN_CMD)
glide(arm, ch, cur, target)
input("Hovering. Check the gap with a ruler, then press Enter to go back... ")
glide(arm, ch, cur, home)
print("back at the start pose")
