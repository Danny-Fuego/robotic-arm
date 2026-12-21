"""Prints how loud each mic channel was in a 32-bit stereo recording.
Usage: python3 audio/check_mics.py quiet.wav loud.wav"""
import sys, wave
import numpy as np

for path in sys.argv[1:]:
    w = wave.open(path)
    a = np.frombuffer(w.readframes(w.getnframes()), dtype="<i4").reshape(-1, 2).astype(np.int64)[12000:]
    for i, name in enumerate(["left (Mic L)", "right (Mic R)"]):
        ch = a[:, i]
        print(f"{path}  {name}  peak {np.abs(ch).max():>11}  rms {int(np.sqrt((ch ** 2).mean())):>11}")
