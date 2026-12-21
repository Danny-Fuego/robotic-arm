"""Test: can the mics record WHILE the speaker plays, and how much of the speaker do they hear?

Run:  python3 audio/duplex_test.py
Stay quiet. It records 1 s of silence, then plays a 2 s tone while still recording.
"""
import os
import threading

import numpy as np

from audio_io import SPEECH_RATE, Mic, level_db, play, save_wav

TONE_S = 2.0
t = np.arange(int(TONE_S * SPEECH_RATE)) / SPEECH_RATE
tone = 0.5 * np.sin(2 * np.pi * 440 * t).astype(np.float32)

with Mic() as mic:
    quiet = mic.read(SPEECH_RATE)  # 1 s of room noise, speaker silent
    err = []

    def _play():
        try:
            play(tone, volume=0.8)
        except Exception as e:  # e.g. speaker device busy
            err.append(e)

    player = threading.Thread(target=_play, daemon=True)
    player.start()
    during = mic.read(int(TONE_S * SPEECH_RATE))  # recording while the tone plays
    player.join(timeout=5)

save_wav(os.path.expanduser("~/duplex.wav"), np.concatenate([quiet, during]))

if err:
    print("Speaker FAILED while recording:", err[0])
else:
    q, d = level_db(quiet), level_db(during[SPEECH_RATE // 4:])  # skip the start-up gap
    print(f"Room (speaker off):   {q:6.1f} dBFS")
    print(f"While speaker plays:  {d:6.1f} dBFS")
    print(f"Echo pickup:          {d - q:+6.1f} dB above the room")
    print("Both ran at the same time: OK" if d - q > 3 else
          "Mics barely heard the speaker (fine for echo, but check the speaker actually played)")
    print("Saved ~/duplex.wav (1 s room, then the tone as the mics heard it)")
