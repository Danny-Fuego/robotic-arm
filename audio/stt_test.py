"""Test 3: does Whisper understand you through these mics?

Setup (once):
  python3 -m venv /mnt/nvme/venv-voice --system-site-packages
  /mnt/nvme/venv-voice/bin/pip install faster-whisper
Run:
  /mnt/nvme/venv-voice/bin/python audio/stt_test.py            # base.en (default)
  /mnt/nvme/venv-voice/bin/python audio/stt_test.py tiny.en    # faster, less accurate

Each round: press Enter, say the phrase at normal volume, and it prints what it heard.
The model downloads once (~150 MB for base.en) to /mnt/nvme/models.
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from audio_io import level_db, normalize, record  # noqa: E402

from faster_whisper import WhisperModel  # noqa: E402

MODEL = sys.argv[1] if len(sys.argv) > 1 else "base.en"
SECONDS = 4
PHRASES = [
    "pick up the screwdriver",
    "move the arm to the left",
    "hand me the red block",
    "what time is it",
    "(say anything you like)",
]

print(f"Loading Whisper '{MODEL}' (first time downloads it)...")
t0 = time.time()
model = WhisperModel(MODEL, device="cpu", compute_type="int8", download_root="/mnt/nvme/models")
print(f"Loaded in {time.time() - t0:.1f} s\n")

for phrase in PHRASES:
    input(f'Press Enter, then say: "{phrase}"  ')
    audio = record(SECONDS)
    raw = level_db(audio)
    audio, _ = normalize(audio, target_peak=0.5, max_gain_db=30)
    t0 = time.time()
    segments, _ = model.transcribe(audio, language="en", beam_size=1, vad_filter=True)
    text = " ".join(s.text.strip() for s in segments)
    print(f"  heard:  {text or '(nothing)'}")
    print(f"  ({raw:.0f} dBFS raw, transcribed in {time.time() - t0:.1f} s)\n")
