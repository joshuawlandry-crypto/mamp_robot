#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
sudo apt update
sudo apt install -y python3-venv python3-dev python3-pygame python3-gpiozero i2c-tools libopenblas-dev
python3 -m venv --system-site-packages .venv
.venv/bin/pip install --upgrade pip
.venv/bin/pip install -r requirements.txt
sudo raspi-config nonint do_i2c 0
sudo install -m 0644 mamp-robot.service /etc/systemd/system/mamp-robot.service
sudo systemctl daemon-reload
sudo systemctl enable mamp-robot.service
echo "Setup complete. Reboot after checking config.json and wiring."
