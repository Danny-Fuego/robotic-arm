#!/usr/bin/env python3
"""
calibrate_ads.py - per-joint calibration on the Jetson, reading the servo pots
through two ADS1115s (0x48, 0x49) on the same I2C bus as the PCA9685.

Modes
  jog    : move one joint by hand to find its SAFE min/max (no collisions)
  sweep  : sweep a joint up and down inside its safe range, log commanded angle vs pot volts
  real   : move to an angle and type the REAL angle you measure (protractor / phone level)

Examples
  python3 calibrate_ads.py jog   --joint elbow
  python3 calibrate_ads.py sweep --joint elbow --min 30 --max 150
  python3 calibrate_ads.py real  --joint elbow
"""
import argparse, csv, os, time

import board, busio
import numpy as np
from adafruit_servokit import ServoKit
import adafruit_ads1x15.ads1115 as ADS
from adafruit_ads1x15.analog_in import AnalogIn

try:
    PINS = [ADS.P0, ADS.P1, ADS.P2, ADS.P3]
except AttributeError:                      # newer library versions
    from adafruit_ads1x15.ads1x15 import Pin
    PINS = [Pin.A0, Pin.A1, Pin.A2, Pin.A3]

# joint -> (PCA9685 channel, (ADS address, ADS input))
JOINTS = {
    "base":     (15, (0x49, 0)),
    "shoulder": (14, (0x48, 0)),
    "elbow":    (13, (0x48, 1)),
    "wrist":    (12, (0x48, 2)),
    "gripper":  (11, (0x48, 3)),
}
PULSE_MIN_US, PULSE_MAX_US = 500, 2500
# actuation range per joint (deg). Base is the LD-3015MG (270 deg); the rest are 180 deg.
RANGE = {"base": 270, "shoulder": 180, "elbow": 180, "wrist": 180, "gripper": 180}
CH_RANGE = {JOINTS[j][0]: r for j, r in RANGE.items()}
OUT_DIR = "calibration"

I2C = busio.I2C(board.SCL, board.SDA)       # one bus object shared by PCA + both ADS

# ---------------- pot reading (ADS1115) ----------------
class PotReader:
    def __init__(self, i2c=I2C):
        self.ads = {addr: ADS.ADS1115(i2c, address=addr, gain=1) for addr in (0x48, 0x49)}
        for a in self.ads.values():
            a.data_rate = 860                # fastest rate, so averaging is quick
        self.chan = {}

    def read(self, src, n=10):
        """Average n samples of src=(addr, input). Returns (mean_volts, std_volts)."""
        if src not in self.chan:
            addr, i = src
            self.chan[src] = AnalogIn(self.ads[addr], PINS[i])
        c = self.chan[src]
        vals = [c.voltage for _ in range(n)]
        return float(np.mean(vals)), float(np.std(vals))

# ---------------- servo control ----------------
class Arm:
    def __init__(self, i2c=I2C):
        self.kit = ServoKit(channels=16, i2c=i2c)
        self.pos = {}
        for ch, _ in JOINTS.values():
            self.kit.servo[ch].set_pulse_width_range(PULSE_MIN_US, PULSE_MAX_US)
            self.kit.servo[ch].actuation_range = CH_RANGE[ch]

    def move(self, ch, target, step=1, dt=0.02):
        """Ramp slowly to target so a mounted joint never jumps."""
        target = max(0, min(CH_RANGE[ch], target))
        cur = self.pos.get(ch)
        if cur is None:
            self.kit.servo[ch].angle = target
            self.pos[ch] = target
            time.sleep(0.8)
            return
        direction = 1 if target > cur else -1
        for a in range(int(cur), int(target), direction * step):
            self.kit.servo[ch].angle = a
            time.sleep(dt)
        self.kit.servo[ch].angle = target
        self.pos[ch] = target

# ---------------- modes ----------------
def jog(arm, pots, joint, start):
    ch, src = JOINTS[joint]
    angle = start
    print(f"\nJOG {joint} (PCA ch {ch}, ADS {hex(src[0])} A{src[1]}).  "
          "Commands: + / - (5 deg), ++ / -- (1 deg), number = go to angle, q = quit")
    print("Find the SAFE min and max where nothing collides. Write them down.\n")
    arm.move(ch, angle)
    while True:
        v, sd = pots.read(src)
        print(f"  cmd {angle:6.1f} deg   pot {v:.4f} V  (sd {sd*1000:.1f} mV)")
        cmd = input("> ").strip()
        if cmd == "q":
            break
        elif cmd == "+":  angle += 5
        elif cmd == "-":  angle -= 5
        elif cmd == "++": angle += 1
        elif cmd == "--": angle -= 1
        else:
            try: angle = float(cmd)
            except ValueError:
                print("  ?"); continue
        angle = max(0, min(RANGE[joint], angle))
        arm.move(ch, angle)

def sweep(arm, pots, joint, lo, hi, step, settle):
    ch, src = JOINTS[joint]
    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, f"{joint}_ads_sweep_{time.strftime('%Y%m%d_%H%M%S')}.csv")
    rows = []
    print(f"\nSWEEP {joint}: {lo} -> {hi} -> {lo} deg, step {step}. Ctrl+C to abort.")
    arm.move(ch, lo); time.sleep(1.0)
    up = list(np.arange(lo, hi + 0.01, step))
    down = up[::-1]
    for direction, seq in (("up", up), ("down", down)):
        for a in seq:
            arm.move(ch, float(a))
            time.sleep(settle)
            v, sd = pots.read(src, n=20)
            rows.append([joint, direction, float(a), v, sd])
            print(f"  {direction:4s} {a:6.1f} deg -> {v:.4f} V (sd {sd*1000:.1f} mV)")
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["joint", "direction", "cmd_deg", "volts_mean", "volts_std"])
        w.writerows(rows)
    print(f"\nSaved {path}")
    summarize(rows)

def summarize(rows):
    cmd = np.array([r[2] for r in rows]); v = np.array([r[3] for r in rows])
    m, b = np.polyfit(cmd, v, 1)
    err = (v - b) / m - cmd
    up = {r[2]: r[3] for r in rows if r[1] == "up"}
    dn = {r[2]: r[3] for r in rows if r[1] == "down"}
    common = sorted(set(up) & set(dn))
    hyst = [abs(up[a] - dn[a]) / abs(m) for a in common]
    print("\n--- summary ---")
    print(f"volts = {b:.4f} + {m:.6f} * cmd_deg")
    print(f"pot_to_cmd_deg(V) = {-b/m:.3f} + {1/m:.4f} * V")
    print(f"error vs straight line: RMS {np.sqrt(np.mean(err**2)):.2f} deg, worst {np.max(np.abs(err)):.2f} deg")
    if hyst:
        print(f"backlash (up vs down at same angle): mean {np.mean(hyst):.2f} deg, worst {np.max(hyst):.2f} deg")

def real(arm, pots, joint):
    ch, src = JOINTS[joint]
    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, f"{joint}_ads_real_angles.csv")
    new = not os.path.exists(path)
    print(f"\nREAL-ANGLE check for {joint}. Enter a commanded angle, then type the angle you MEASURE.")
    print("Do at least 2 points far apart (e.g. near your safe min and max). q = quit.\n")
    with open(path, "a", newline="") as f:
        w = csv.writer(f)
        if new: w.writerow(["joint", "cmd_deg", "volts_mean", "measured_real_deg"])
        while True:
            c = input("command angle (or q): ").strip()
            if c == "q": break
            try: a = float(c)
            except ValueError: continue
            arm.move(ch, a); time.sleep(1.0)
            v, _ = pots.read(src, n=30)
            print(f"  pot {v:.4f} V")
            m = input("  measured real angle (deg, blank = skip): ").strip()
            if m:
                w.writerow([joint, a, v, float(m)]); f.flush()
    print(f"Saved {path}")

def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["jog", "sweep", "real"])
    p.add_argument("--joint", required=True, choices=list(JOINTS))
    p.add_argument("--min", type=float, default=60)
    p.add_argument("--max", type=float, default=120)
    p.add_argument("--step", type=float, default=5)
    p.add_argument("--settle", type=float, default=0.6)
    p.add_argument("--start", type=float, default=90)
    a = p.parse_args()

    pots = PotReader()
    arm = Arm()
    try:
        if a.mode == "jog":   jog(arm, pots, a.joint, a.start)
        if a.mode == "sweep": sweep(arm, pots, a.joint, a.min, a.max, a.step, a.settle)
        if a.mode == "real":  real(arm, pots, a.joint)
    except KeyboardInterrupt:
        print("\naborted")

if __name__ == "__main__":
    main()
