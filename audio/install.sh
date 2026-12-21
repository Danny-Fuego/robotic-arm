#!/bin/bash
# One-time install of the audio startup service. Run from the repo:  sudo bash audio/install.sh
set -e
cd "$(dirname "$0")"
install -m 755 jetson-audio-setup.sh /usr/local/bin/jetson-audio-setup.sh
install -m 644 jetson-audio.service /etc/systemd/system/jetson-audio.service
systemctl daemon-reload
systemctl enable --now jetson-audio.service
systemctl --no-pager status jetson-audio.service | head -8
