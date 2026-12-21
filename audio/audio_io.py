"""Mic + speaker I/O for the Jetson I2S2 setup, in plain Python + numpy.

Hardware side (set at boot by jetson-audio.service):
  mics    -> hw:APE,1  48 kHz, stereo, 32-bit (INMP441 L + R)
  speaker -> hw:APE,0  48 kHz, stereo, 16-bit (MAX98357A)

Speech side (what Whisper / wake-word models want):
  16 kHz, mono, float32 in [-1, 1]

This file converts between the two. It pipes through arecord/aplay, so nothing extra to install.

Test:  python3 audio/audio_io.py      (records 3 s, turns it up, saves ~/mic16k.wav, plays it back)
"""
import os
import subprocess
import wave

import numpy as np

HW_RATE = 48000
SPEECH_RATE = 16000
FACTOR = HW_RATE // SPEECH_RATE  # 3
MIC_DEV = "hw:APE,1"
SPK_DEV = "hw:APE,0"


def _lowpass_taps(n=63, cutoff=0.9 * SPEECH_RATE / 2, fs=HW_RATE):
    """Windowed-sinc low-pass filter: keeps speech (< 7.2 kHz), removes what would alias when going 48k <-> 16k."""
    t = np.arange(n) - (n - 1) / 2
    h = np.sinc(2 * cutoff / fs * t) * np.hamming(n)
    return (h / h.sum()).astype(np.float32)


TAPS = _lowpass_taps()


class Mic:
    """Streams the two mics as 16 kHz mono float32 chunks.

    with Mic() as mic:
        chunk = mic.read(1600)   # 1600 samples = 0.1 s at 16 kHz
    """

    def __init__(self, device=MIC_DEV):
        self.proc = subprocess.Popen(
            ["arecord", "-q", "-D", device, "-c", "2", "-r", str(HW_RATE), "-f", "S32_LE", "-t", "raw"],
            stdout=subprocess.PIPE,
        )
        self.hist = np.zeros(len(TAPS) - 1, np.float32)  # filter memory between chunks
        self.read(SPEECH_RATE // 4)  # drop the first 0.25 s: INMP441 outputs junk while it starts up

    def read(self, n):
        """Return the next n samples at 16 kHz, mono, float32 in [-1, 1]. Blocks until they arrive."""
        nbytes = n * FACTOR * 2 * 4  # 48k frames * 2 channels * 4 bytes
        raw = self.proc.stdout.read(nbytes)
        if len(raw) < nbytes:
            raise IOError("mic stream ended (is jetson-audio.service running?)")
        st = np.frombuffer(raw, dtype="<i4").reshape(-1, 2).astype(np.float32) / 2**31
        mono = st.mean(axis=1)  # average both mics: slightly less noise
        x = np.concatenate([self.hist, mono])
        self.hist = mono[-(len(TAPS) - 1):]
        filtered = np.convolve(x, TAPS, mode="valid")  # same length as mono
        return filtered[::FACTOR].copy()

    def close(self):
        self.proc.terminate()
        self.proc.wait()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def record(seconds):
    """Record `seconds` of 16 kHz mono float32."""
    with Mic() as mic:
        return mic.read(int(seconds * SPEECH_RATE))


def play(audio, rate=SPEECH_RATE, volume=0.5, device=SPK_DEV):
    """Play mono float32 audio (in [-1, 1]) through the speaker. Blocks until done.

    volume < 1 keeps the small speaker out of the crackly zone."""
    audio = np.asarray(audio, np.float32) * volume
    if rate == SPEECH_RATE:  # 16k -> 48k: insert zeros, low-pass, make up the lost gain
        up = np.zeros(len(audio) * FACTOR, np.float32)
        up[::FACTOR] = audio
        audio = np.convolve(up, TAPS * FACTOR, mode="same")
    elif rate != HW_RATE:
        raise ValueError("play() takes 16 kHz or 48 kHz audio")
    pcm = (np.clip(audio, -1, 1) * 32767).astype("<i2")
    stereo = np.repeat(pcm, 2)  # same sound on left and right
    subprocess.run(
        ["aplay", "-q", "-D", device, "-c", "2", "-r", str(HW_RATE), "-f", "S16_LE", "-t", "raw"],
        input=stereo.tobytes(),
        check=True,
    )


def save_wav(path, audio, rate=SPEECH_RATE):
    pcm = (np.clip(audio, -1, 1) * 32767).astype("<i2")
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(pcm.tobytes())


def normalize(audio, target_peak=0.7, max_gain_db=40):
    """Turn the recording up so its loudest point hits target_peak.

    The INMP441 is quiet by design: normal talking comes in around -50 to -60 dBFS,
    so raw recordings are near-silent when played back. Gain is capped (default +40 dB)
    so a silent room isn't blown up into loud hiss."""
    peak = float(np.max(np.abs(audio))) + 1e-12
    gain = min(target_peak / peak, 10 ** (max_gain_db / 20))
    return (audio * gain).astype(np.float32), 20 * np.log10(gain)


def level_db(audio):
    """Loudness in dB relative to full scale (0 = max, about -60 = quiet room)."""
    rms = float(np.sqrt(np.mean(np.square(audio)))) + 1e-12
    return 20 * np.log10(rms)


if __name__ == "__main__":
    print("Recording 3 s... talk now")
    a = record(3)
    out = os.path.expanduser("~/mic16k.wav")
    save_wav(out, a)
    print(f"Got {len(a)} samples at {SPEECH_RATE} Hz -> {out}")
    print(f"Raw level: {level_db(a):.1f} dBFS (quiet room about -70, normal talking about -55 to -40)")
    loud, g = normalize(a)
    save_wav(out, loud)
    print(f"Turned up by {g:.0f} dB for playback -> {level_db(loud):.1f} dBFS")
    print("Playing it back...")
    play(loud, volume=0.8)
    print("Done.")
