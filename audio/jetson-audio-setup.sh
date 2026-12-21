#!/bin/bash
# Routes the Jetson's 40-pin I2S port (I2S2: pins 12/35/38/40) to the INMP441 mics and MAX98357A amp.
# These ALSA settings reset on every boot; jetson-audio.service runs this script at startup.
# Playback: aplay -D hw:APE,0 file.wav   (16-bit stereo plays clean on both channels)
# Capture:  arecord -D hw:APE,1 -c 2 -r 48000 -f S32_LE -d 3 test.wav
set -u

# wait up to 30 s for the APE sound card to appear
for i in $(seq 30); do amixer -c APE info >/dev/null 2>&1 && break; sleep 1; done

set_ctl() { amixer -c APE -q cset name="$1" "$2" || echo "audio-setup: failed to set '$1'" >&2; }

set_ctl "I2S2 Mux" "ADMAIF1"                      # playback: ADMAIF1 (hw:APE,0) -> I2S2 -> amp
set_ctl "ADMAIF2 Mux" "I2S2"                      # capture:  mics -> I2S2 -> ADMAIF2 (hw:APE,1)
set_ctl "I2S2 codec master mode" "cbs-cfs"        # Jetson drives BCLK and LRCLK
set_ctl "I2S2 codec frame mode" "i2s"
set_ctl "I2S2 Sample Rate" 48000
set_ctl "I2S2 Capture Audio Bit Format" "32"      # INMP441 needs 32-bit slots
set_ctl "I2S2 Playback Audio Bit Format" "32"
set_ctl "I2S2 Client Bit Format" "32"
set_ctl "I2S2 Capture Audio Channels" 2
echo "audio-setup: I2S2 routed (speaker hw:APE,0, mics hw:APE,1)"
