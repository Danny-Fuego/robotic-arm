#!/usr/bin/env python3
"""
closed_loop.py - outer position loop on top of each servo's own internal loop.

Why: the servo alone lands a few degrees off (gear backlash, ~3 deg on the shoulder).
The ADS reads where the joint REALLY is, so we can nudge the command until it gets there.

How one move works
  1. feedforward : ramp the command to the target (stall-safe, from calibrate_ads.Arm)
  2. measure     : pot volts -> command degrees, using the joint's fit in joint_calibration.json
  3. error       : target - measured
  4. correct     : cmd += K * error   (capped per step, and capped in total so it can't run away)
  5. done        : |error| < TOL for SETTLE_N readings in a row, or give up after TIMEOUT

Run it from the folder that has calibrate_ads.py (it reuses that file's safe Arm, pot reader and stall stop).

Examples
  python3 closed_loop.py --joint shoulder --target 60 --dry     # prints what it would do, moves nothing
  python3 closed_loop.py --joint shoulder --target 60           # real closed-loop move
  python3 closed_loop.py --joint shoulder --compare 40 80       # open loop vs closed loop, from both sides
"""
import argparse, time

from calibrate_ads import JOINTS, RANGE, PotReader, Arm, StallError

# ---- tuning knobs (start here) ----
K = 0.5            # fraction of the error corrected each step
MAX_STEP = 3.0     # deg: biggest single correction
MAX_TRIM = 10.0    # deg: command may never sit more than this far from the target
TOL = 1.0          # deg: close enough
SETTLE_N = 3       # readings in a row inside TOL to call it done
DT = 0.15          # s between corrections (lets the joint respond)
TIMEOUT = 4.0      # s


class DryKit:
    """Stands in for the PCA in --dry mode: prints commands instead of sending them."""
    class _S:
        def __init__(self, ch): self.ch = ch
        def set_pulse_width_range(self, *a): pass
        actuation_range = 180
        @property
        def angle(self): return None
        @angle.setter
        def angle(self, v): print(f"    [dry] ch{self.ch} <- {v}")
    def __init__(self): self.servo = [self._S(i) for i in range(16)]


def closed_loop_move(arm, joint, target, verbose=True):
    """Move one joint to `target` (command degrees) and correct until the pot agrees."""
    ch, _ = JOINTS[joint]
    if joint not in arm.fits:
        raise RuntimeError(f"{joint} has no volts_from_cmd fit yet - calibrate it first.")
    target = max(0, min(RANGE[joint], target))

    arm.move(ch, target)                         # 1. feedforward (ramped, stall-safe)

    cmd, inside, t0, log = target, 0, time.time(), []
    while time.time() - t0 < TIMEOUT:
        time.sleep(DT)
        m = arm.measured_cmd(ch, n=10)           # 2. measure
        err = target - m                         # 3. error
        log.append((round(time.time() - t0, 2), round(cmd, 2), round(m, 2), round(err, 2)))
        if verbose:
            print(f"  t={log[-1][0]:4.2f}s  cmd {cmd:6.2f}  at {m:6.2f}  err {err:+5.2f}")
        if abs(err) < TOL:                       # 5. done?
            inside += 1
            if inside >= SETTLE_N:
                return {"ok": True, "final_err": err, "cmd": cmd, "log": log}
            continue
        inside = 0
        step = max(-MAX_STEP, min(MAX_STEP, K * err))          # 4. correct (capped)
        cmd = max(target - MAX_TRIM, min(target + MAX_TRIM, cmd + step))
        cmd = max(0, min(RANGE[joint], cmd))
        arm.kit.servo[ch].angle = cmd
        arm.pos[ch] = cmd
    return {"ok": False, "final_err": err, "cmd": cmd, "log": log}


def open_loop_error(arm, joint, target):
    ch, _ = JOINTS[joint]
    arm.move(ch, target)
    time.sleep(1.0)
    return target - arm.measured_cmd(ch, n=20)


def compare(arm, joint, a, b):
    """Go a->b and b->a, open loop then closed loop. Backlash shows up as a sign flip."""
    print(f"\nCOMPARE {joint}: open loop vs closed loop, approaching {b} from {a} and {a} from {b}\n")
    rows = []
    for src, dst in ((a, b), (b, a)):
        arm.move(JOINTS[joint][0], src); time.sleep(1.0)
        e_open = open_loop_error(arm, joint, dst)
        arm.move(JOINTS[joint][0], src); time.sleep(1.0)
        r = closed_loop_move(arm, joint, dst, verbose=False)
        rows.append((src, dst, e_open, r["final_err"], r["ok"], len(r["log"])))
    print(f"{'from':>6} {'to':>6} {'open err':>10} {'closed err':>11}  steps")
    for src, dst, eo, ec, ok, n in rows:
        print(f"{src:6.0f} {dst:6.0f} {eo:+10.2f} {ec:+11.2f}  {n}{'' if ok else '  (timeout)'}")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--joint", required=True, choices=list(JOINTS))
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--target", type=float)
    g.add_argument("--compare", type=float, nargs=2, metavar=("A", "B"))
    p.add_argument("--dry", action="store_true", help="print commands, move nothing")
    a = p.parse_args()

    pots = PotReader()
    arm = Arm(pots)
    if a.dry:
        arm.kit = DryKit()
        print("DRY RUN - nothing will move. The pot readings are real.")
    try:
        if a.target is not None:
            r = closed_loop_move(arm, a.joint, a.target)
            print(("DONE" if r["ok"] else "TIMEOUT") + f": final error {r['final_err']:+.2f} deg, command used {r['cmd']:.2f}")
        else:
            compare(arm, a.joint, *a.compare)
    except StallError as e:
        print("\n!!", e)
    except KeyboardInterrupt:
        print("\naborted")


if __name__ == "__main__":
    main()
